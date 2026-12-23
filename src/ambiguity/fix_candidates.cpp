#include "rtk/ambiguity/fix_candidates.hpp"

#include <algorithm>
#include <cmath>
#include <Eigen/Cholesky>
#include <set>
#include <utility>

namespace rtk::ambiguity {

bool GroupEligibility::single_eligible(const FixOptions& options) const {
  return exclusion_reason.empty() && 1 + targets.size() >= options.min_satellites &&
         targets.size() >= options.min_dd_directions;
}

bool GroupEligibility::can_contribute(const FixOptions& options) const {
  return single_eligible(options) ||
         (exclusion_reason.empty() && options.joint_direction_gate_enabled && !targets.empty());
}

std::vector<int> select_group_columns(const estimation::StateLayout& layout,
                                      const GroupEligibility& group) {
  std::vector<int> columns;
  for (const auto& amb : layout.ambiguities) {
    const bool match = amb.group ? *amb.group == group.key
                                 : amb.signal.constellation() == group.key.constellation;
    if (match && amb.reference == group.reference &&
        std::find(group.targets.begin(), group.targets.end(), amb.target) != group.targets.end()) {
      columns.push_back(layout.ambiguity_column(amb));
    }
  }
  return columns;
}

namespace {
using Groups = std::vector<const GroupEligibility*>;

bool passes_joint_gate(const Groups& groups, const FixOptions& options) {
  if (!options.joint_direction_gate_enabled) return true;
  std::set<core::Constellation> systems;
  std::set<core::SatelliteId> satellites;
  std::set<std::pair<core::SatelliteId, core::SatelliteId>> directions;
  for (const auto* group : groups) {
    systems.insert(group->key.constellation);
    satellites.insert(group->reference);
    for (const auto& target : group->targets) {
      satellites.insert(target);
      directions.emplace(group->reference, target);
    }
  }
  return systems.size() >= 2 && satellites.size() >= options.min_satellites &&
         directions.size() >= options.min_dd_directions;
}

FixCandidate assemble(const char* name, const Groups& groups) {
  FixCandidate candidate;
  candidate.name = name;
  for (const auto* group : groups) {
    candidate.groups.push_back(group->key);
    candidate.references.emplace(group->key, group->reference);
    candidate.targets.emplace(group->key, group->targets);
    candidate.columns.insert(candidate.columns.end(), group->columns.begin(), group->columns.end());
  }
  return candidate;
}
}  // namespace

std::vector<FixCandidate> build_candidates(const std::vector<GroupEligibility>& groups,
                                           const FixOptions& options) {
  Groups contributors;
  Groups singles;
  for (const auto& group : groups) {
    if (group.can_contribute(options)) contributors.push_back(&group);
    if (group.single_eligible(options)) singles.push_back(&group);
  }
  if (!options.allow_single_constellation && contributors.size() != groups.size()) return {};

  std::vector<FixCandidate> result;
  if (contributors.size() > 1 && passes_joint_gate(contributors, options)) {
    result.push_back(assemble("joint", contributors));
  }
  if (options.allow_single_constellation || contributors.size() == 1) {
    std::stable_sort(singles.begin(), singles.end(), [](const auto* a, const auto* b) {
      return a->targets.size() > b->targets.size();
    });
    for (const auto* group : singles) {
      const auto system = group->key.constellation;
      const char* name = system == core::Constellation::BeiDou ? "bds" :
                         system == core::Constellation::Galileo ? "galileo" : "gps";
      result.push_back(assemble(name, {group}));
    }
  }
  return result;
}

std::vector<FixCandidate> build_shadow_candidates(const std::vector<GroupEligibility>& groups,
                                                  const FixOptions& options) {
  std::map<models::DdGroupKey, const GroupEligibility*> unique;
  for (const auto& group : groups) {
    if (group.can_contribute(options)) unique.emplace(group.key, &group);
    else if (!options.allow_single_constellation) return {};
  }
  if (unique.empty() || unique.size() > 3) return {};
  Groups all;
  for (const auto& entry : unique) all.push_back(entry.second);
  std::vector<FixCandidate> result;
  if (all.size() > 1 && passes_joint_gate(all, options)) result.push_back(assemble("full", all));
  if (!options.allow_single_constellation) return result;
  if (all.size() == 3) {
    for (std::size_t i = 0; i < all.size(); ++i) {
      for (std::size_t j = i + 1; j < all.size(); ++j) {
        const Groups pair{all[i], all[j]};
        if (passes_joint_gate(pair, options)) result.push_back(assemble("pair", pair));
      }
    }
  }
  for (const auto* group : all) {
    if (group->single_eligible(options)) result.push_back(assemble("single", {group}));
  }
  return result;
}

namespace {
// The estimates share a prior. Treat their agreement as a veto against
// conflicting fixes, never as independent observations to fuse.
bool startup_consensus(const std::vector<CandidateAssessment>& trials,
                       const std::vector<std::size_t>& pool, const SelectionPolicy& policy) {
  if (!policy.startup_prediction_covariance_m2 || pool.size() < 3) return false;
  const auto& q = *policy.startup_prediction_covariance_m2;
  if (!q.allFinite() || !q.isApprox(q.transpose(), 1e-9)) return false;
  const Eigen::LLT<Eigen::Matrix3d> factor(q);
  if (factor.info() != Eigen::Success) return false;

  std::set<core::Constellation> systems;
  std::map<int, std::int64_t> singles, joint;
  for (auto i : pool) {
    const auto& item = trials[i];
    const core::Ecef delta = *item.position - *policy.prediction;
    // Bound both absolute displacement and distance in the prior ellipsoid.
    if (!(delta.norm() <= 0.50) || !(delta.dot(factor.solve(delta)) <= 9.0)) return false;
    if (item.columns.empty() || item.columns.size() != item.integers.size()) return false;
    const bool single = item.groups.size() == 1;
    if (single) systems.insert(item.groups.front().constellation);
    auto& values = single ? singles : joint;
    for (std::size_t j = 0; j < item.columns.size(); ++j) {
      const auto [it, inserted] = values.emplace(item.columns[j], item.integers[j]);
      if (!inserted && (single || it->second != item.integers[j])) return false;
    }
  }
  return systems.size() >= 2 && singles == joint;
}
}  // namespace

SelectionResult select_candidate(const std::vector<CandidateAssessment>& trials,
                                 const SelectionPolicy& policy) {
  SelectionResult result;
  std::vector<std::size_t> pool;
  for (std::size_t i = 0; i < trials.size(); ++i) {
    const auto& item = trials[i];
    if (item.stage != "accepted" || item.reason != "accepted" || item.groups.empty() ||
        !item.position || !item.position->allFinite() || !item.position_covariance) continue;
    const auto& q = *item.position_covariance;
    if (!q.allFinite() || !std::isfinite(q.trace()) || !q.isApprox(q.transpose(), 1e-9) ||
        q.llt().info() != Eigen::Success) continue;
    pool.push_back(i);
  }
  if (pool.empty()) return result;

  const auto spread = [&]() {
    double maximum = 0.;
    for (auto i : pool) {
      for (auto j : pool) {
        if (j > i) maximum = std::max(maximum, (*trials[i].position - *trials[j].position).norm());
      }
    }
    return maximum;
  };
  result.max_separation_m = spread();
  bool recovered = false;
  if (policy.consistency) {
    if (policy.prediction) {
      if (!policy.prediction->allFinite()) {
        result.reason = "invalid_prediction";
        return result;
      }
      const auto error = [&](std::size_t i) {
        return (*trials[i].position - *policy.prediction).norm();
      };
      double limit = policy.prediction_limit_m;
      if (result.max_separation_m > policy.disagreement_m) {
        double closest = error(pool.front());
        for (auto i : pool) closest = std::min(closest, error(i));
        limit = std::min(limit, closest + policy.prediction_margin_m);
      }
      const auto rejected = [&](auto i) { return error(i) > limit; };
      recovered = policy.startup_prediction_covariance_m2 &&
                  result.max_separation_m <= 0.020 &&
                  std::all_of(pool.begin(), pool.end(), rejected) &&
                  startup_consensus(trials, pool, policy);
      if (!recovered) {
        pool.erase(std::remove_if(pool.begin(), pool.end(), rejected), pool.end());
      }
      if (pool.empty()) {
        result.reason = "prediction_mismatch";
        return result;
      }
    }
    if (spread() > policy.disagreement_m) {
      result.reason = "unresolved_disagreement";
      return result;
    }
  }
  result.index = *std::min_element(pool.begin(), pool.end(), [&](auto i, auto j) {
    const double a = trials[i].position_covariance->trace();
    const double b = trials[j].position_covariance->trace();
    return a == b ? trials[i].groups < trials[j].groups : a < b;
  });
  result.cross_checked = policy.consistency && pool.size() > 1;
  result.reason = !policy.consistency ? "minimum_trace" :
                  result.cross_checked ? "consistent" : "single_unverified";
  if (recovered) result.reason = "startup_consensus";
  return result;
}

}  // namespace rtk::ambiguity
