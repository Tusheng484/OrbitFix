#pragma once

#include <cstdint>
#include <optional>
#include <map>
#include <Eigen/Core>
#include <string>
#include <vector>

#include "rtk/ambiguity/fix_options.hpp"
#include "rtk/estimation/state_layout.hpp"
#include "rtk/models/double_difference.hpp"

namespace rtk::ambiguity {

// One epoch only. Targets are unique satellites, columns retain the original
// layout order (both frequencies). A rejected group cannot contribute jointly.
struct GroupEligibility {
  models::DdGroupKey key;
  core::SatelliteId reference;
  std::vector<core::SatelliteId> targets;
  std::vector<int> columns;
  std::string exclusion_reason;

  bool single_eligible(const FixOptions& options) const;
  bool can_contribute(const FixOptions& options) const;
};

// The group/reference/target tuple identifies a direction. A column indexes the
// complete AmbiguityKey (including both stations' arcs) in this epoch's layout.
struct FixCandidate {
  std::string name;
  std::vector<models::DdGroupKey> groups;
  std::map<models::DdGroupKey, core::SatelliteId> references;
  models::GroupTargetSelections targets;
  std::vector<int> columns;
};

std::vector<int> select_group_columns(const estimation::StateLayout& layout,
                                      const GroupEligibility& group);

// Input is in canonical group order. No selection or search state survives a call.
std::vector<FixCandidate> build_candidates(const std::vector<GroupEligibility>& groups,
                                           const FixOptions& options);

// Only called by the diagnostic pass. Never appended to the production search.
std::vector<FixCandidate> build_shadow_candidates(const std::vector<GroupEligibility>& groups,
                                                  const FixOptions& options);

struct CandidateAssessment {
  std::vector<models::DdGroupKey> groups;
  std::string stage;
  std::string reason;
  std::uint64_t nodes = 0;
  std::uint64_t remaining = 0;
  std::optional<double> ratio;
  std::optional<core::Ecef> position;
  std::optional<Eigen::Matrix3d> position_covariance;
  std::vector<int> columns;
  std::vector<std::int64_t> integers;
};

// Empirical distances in metres. The trials share a float state and are correlated.
struct SelectionPolicy {
  bool consistency = true;
  double disagreement_m = 0.05;
  double prediction_limit_m = 0.10;
  double prediction_margin_m = 0.02;
  std::optional<core::Ecef> prediction;
  std::optional<Eigen::Matrix3d> startup_prediction_covariance_m2;
};

struct SelectionResult {
  std::optional<std::size_t> index;
  std::string reason = "no_accepted_candidate";
  bool cross_checked = false;
  double max_separation_m = 0.;
};

SelectionResult select_candidate(const std::vector<CandidateAssessment>& trials,
                                 const SelectionPolicy& policy);

}  // namespace rtk::ambiguity
