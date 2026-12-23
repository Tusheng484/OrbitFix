"""Plot RTK solutions and export a standalone trajectory viewer."""
import argparse
from collections import Counter
import csv
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
import re
import shutil
import sys
import tempfile

try:
    import numpy as np
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    from matplotlib import font_manager
except ImportError as exc:
    raise SystemExit("Missing visualization dependency: " + str(exc) +
                     "\nInstall using this Python: -m pip install -r tools/visualization/requirements.txt")

from matplotlib.ticker import MaxNLocator, ScalarFormatter

# WGS84 常量
WGS84_A = 6378137.0
WGS84_F = 1.0 / 298.257223563
WGS84_B = WGS84_A * (1.0 - WGS84_F)
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)

def ecef_to_geodetic(x, y, z):
    # 输入 WGS84 ECEF 坐标（m），返回大地纬度/经度（rad）及椭球高（m）。
    # p 为到地球自转轴的距离；极点附近单独处理，避免除以 cos(lat)。
    p = math.hypot(x, y)
    if p < 1e-6:
        lat = math.pi / 2.0 if z > 0 else -math.pi / 2.0
        lon = 0.0
        h = abs(z) - WGS84_B
        return lat, lon, h
    lon = math.atan2(y, x)
    lat = math.atan2(z, p * (1.0 - WGS84_E2))
    for _ in range(10):
        sin_lat = math.sin(lat)
        n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
        h = p / math.cos(lat) - n
        new_lat = math.atan2(z, p * (1.0 - WGS84_E2 * (n / (n + h))))
        if abs(new_lat - lat) < 1e-12:
            lat = new_lat
            break
        lat = new_lat
    return lat, lon, h

def ecef_to_enu_matrix(lat, lon):
    # 纬经度用 rad；矩阵各行依次为局部东、北、天方向在 ECEF 中的分量。
    # 该旋转作用于坐标差向量，不负责平移坐标原点。
    sin_lat = math.sin(lat)
    cos_lat = math.cos(lat)
    sin_lon = math.sin(lon)
    cos_lon = math.cos(lon)
    # [ -sin_lon,           cos_lon,          0       ]
    # [ -sin_lat*cos_lon,  -sin_lat*sin_lon,  cos_lat ]
    # [  cos_lat*cos_lon,   cos_lat*sin_lon,  sin_lat ]
    return [
        [-sin_lon, cos_lon, 0.0],
        [-sin_lat * cos_lon, -sin_lat * sin_lon, cos_lat],
        [cos_lat * cos_lon, cos_lat * sin_lon, sin_lat]
    ]

STATUSES = ("invalid", "spp", "dgnss", "float", "fixed")
COLORS = {"invalid": "#8b95a5", "spp": "#b85c38", "dgnss": "#8268aa",
          "float": "#de9b2c", "fixed": "#168a80"}
NAMES = {"invalid": "无效解", "spp": "单点解", "dgnss": "码差分解", "float": "浮点解", "fixed": "固定解"}
MARKERS = {"spp": "s", "dgnss": "D", "float": "^", "fixed": "."}
METRICS = ("code_rms_m", "phase_rms_m", "ratio", "nis", "nis_threshold",
           "base_dt_s", "wait_s", "rows", "rank", "dof", "ambiguities", "state_dim",
           "spp_pdop", "fixed_residual_weighted_sse", "fixed_residual_rows")
FIGURES = ("scatter_enu", "position_timeseries", "quality_timeseries", "diagnostics", "trajectory")
FORMATS = (".png", ".pdf")


@dataclass
class Epoch:
    time_ns: int
    status: str
    xyz: object
    metrics: dict
    reasons: list
    fix_reason: str
    filter_action: str


def optional_number(value):
    """空字段保留为缺失；非有限数字拒绝，避免把错误数据绘成零值。"""
    if value is None or value == "":
        return None
    number = float(value)
    if not math.isfinite(number):
        raise ValueError("Nonfinite numeric metric")
    return number


def normalize(row, is_csv):
    """把 CSV 扁平列、JSON 嵌套对象转换为统一历元，丢弃巨大的候选诊断载荷。"""
    if is_csv:
        seconds, nanos = row["time_gpst_s"], row.get("time_gpst_ns", 0)
        xyz = [row.get(k) for k in ("x_m", "y_m", "z_m")]
        metrics = {k: optional_number(row.get(k)) for k in METRICS}
        reasons = row.get("reasons", "").split(";")
    else:
        seconds, nanos = row["time"]["seconds"], row["time"].get("nanoseconds", 0)
        xyz = row.get("position_ecef_m")
        metrics = {k: optional_number(row.get("fit", {}).get(k) if k in
                   ("rows", "rank", "dof", "code_rms_m", "phase_rms_m", "spp_pdop")
                   else row.get({"ambiguities": "ambiguity_count", "state_dim": "state_dimension"}.get(k, k)))
                   for k in METRICS}
        reasons = row.get("reasons", [])
    # Parse integers directly: float GPST loses nanoseconds at contemporary epochs.
    if isinstance(seconds, bool) or isinstance(nanos, bool):
        raise ValueError("Boolean epoch time")
    sec, ns = int(seconds), int(nanos)
    if str(sec) != str(seconds) or str(ns) != str(nanos) or not 0 <= ns < 10**9:
        raise ValueError("Epoch time must use integer seconds and nanoseconds in [0, 1e9)")
    status = row["status"].strip().lower()
    if status not in STATUSES:
        raise ValueError("Unknown solution status: " + status)
    if status == "invalid":
        xyz = None  # Never draw a fallback coordinate attached to an invalid solution.
    else:
        if not isinstance(xyz, (list, tuple)) or len(xyz) != 3:
            raise ValueError("Valid solution must contain three ECEF coordinates")
        xyz = tuple(optional_number(v) for v in xyz)
        if None in xyz:
            raise ValueError("Valid solution has missing coordinates")
        if not 6e6 <= math.hypot(*xyz) <= 7e6:
            raise ValueError("Valid position outside terrestrial ECEF range [6000, 7000] km")
    if not isinstance(reasons, list) or not all(isinstance(r, str) for r in reasons):
        raise ValueError("reasons must be a list of strings")
    return Epoch(sec * 10**9 + ns, status, xyz, metrics, [r for r in reasons if r],
                 row.get("fix_reason") or "", row.get("filter_action") or "")


def load_solutions(path):
    """逐条读取，保留全部历元；只精简无关字段，不抽稀统计样本。"""
    path = Path(path)
    epochs = []
    with path.open(encoding="utf-8-sig", newline="") as f:
        if path.suffix.lower() == ".csv":
            reader = csv.DictReader(f)
            required = {"time_gpst_s", "status", "x_m", "y_m", "z_m"}
            if not required.issubset(reader.fieldnames or []):
                raise ValueError("CSV missing required solution columns")
            records = ((i, row) for i, row in enumerate(reader, 2))
            is_csv = True
        elif path.suffix.lower() == ".jsonl":
            records = ((i, json.loads(line)) for i, line in enumerate(f, 1) if line.strip())
            is_csv = False
        else:
            raise ValueError("Input must be CSV or JSONL")
        for line_number, row in records:
            try:
                if not is_csv and row.get("schema") == "rtk.solve.events":
                    if row.get("version") != 1:
                        raise ValueError("Unsupported machine event version")
                    if row.get("type") in ("started", "phase", "transport", "completed", "error"):
                        continue
                    if row.get("type") != "solution":
                        raise ValueError("Unknown machine event type")
                    row = row["solution"]
                epoch = normalize(row, is_csv)
                if epochs and epoch.time_ns <= epochs[-1].time_ns:
                    raise ValueError("Duplicate or decreasing epoch time; input must be strictly increasing")
                epochs.append(epoch)
            except (KeyError, TypeError, ValueError, AttributeError) as exc:
                raise ValueError(f"{path.name}: record {line_number}: {exc}") from exc
    if not epochs:
        raise ValueError("No solution epochs in input")
    return epochs


def elapsed_seconds(epochs):
    """先做整数纳秒差，再转秒，避免当代 GPST 大数吞掉亚秒精度。"""
    return np.array([(e.time_ns - epochs[0].time_ns) / 1e9 for e in epochs])


def values(epochs, field):
    return np.array([e.metrics[field] if e.metrics[field] is not None else np.nan for e in epochs])


def position_stats(enu):
    """RMS 关于指定原点计算，不减去样本均值；缺失组返回 None。"""
    if len(enu) == 0:
        return None
    horizontal = np.linalg.norm(enu[:, :2], axis=1)
    spatial = np.linalg.norm(enu, axis=1)
    return {"samples": len(enu), "mean_enu_m": np.mean(enu, axis=0).tolist(),
            "rms_enu_m": np.sqrt(np.mean(enu**2, axis=0)).tolist(),
            "rms_horizontal_m": float(np.sqrt(np.mean(horizontal**2))),
            "rms_3d_m": float(np.sqrt(np.mean(spatial**2))),
            "p95_horizontal_m": float(np.percentile(horizontal, 95)),
            "p95_3d_m": float(np.percentile(spatial, 95)), "max_3d_m": float(max(spatial))}


def analyze(epochs, reference=None, interval_s=None, summary=None, ratio_threshold=None,
            reference_label="User supplied ECEF reference"):
    """全文件口径统计。外部参考与数据中位原点分开标识，后者不能称为精度。"""
    if summary is not None and (not isinstance(summary, dict) or
                               not isinstance(summary.get("statistics", {}), dict) or
                               not isinstance(summary.get("config_digest", ""), str)):
        raise ValueError("summary.json must be an object with object statistics and string config_digest")
    valid = np.array([e.xyz is not None for e in epochs])
    fixed = np.array([e.status == "fixed" for e in epochs])
    xyz = np.array([e.xyz if e.xyz is not None else (np.nan,) * 3 for e in epochs])
    if not np.any(valid):
        raise ValueError("No valid position samples to visualize")
    external = reference is not None
    if external:
        reference = np.asarray(reference, dtype=float)
        kind = "external_ecef"
    else:
        reference = np.median(xyz[fixed if np.any(fixed) else valid], axis=0)
        kind = "fixed_median" if np.any(fixed) else "valid_median"
        reference_label = "以数据中位坐标为原点；仅表示相对离散度"
    if reference.shape != (3,) or not np.all(np.isfinite(reference)) or not 6e6 <= math.hypot(*reference) <= 7e6:
        raise ValueError("Reference must contain finite Earth-surface ECEF coordinates in metres")
    lat, lon, _ = ecef_to_geodetic(*reference)
    enu = (xyz - reference) @ np.asarray(ecef_to_enu_matrix(lat, lon)).T
    t = elapsed_seconds(epochs)
    dt = np.diff(t)
    if interval_s is not None and (not math.isfinite(interval_s) or interval_s <= 0):
        raise ValueError("Interval must be positive and finite")
    interval = interval_s if interval_s is not None else float(np.median(dt)) if len(dt) else None
    counts = {s: sum(e.status == s for e in epochs) for s in STATUSES}
    nis, threshold = values(epochs, "nis"), values(epochs, "nis_threshold")
    if ratio_threshold is None and summary:
        match = re.search(r"ambiguity=enabled:ratio=([0-9.eE+-]+)", summary.get("config_digest", ""))
        if match:
            ratio_threshold = float(match.group(1))
    if ratio_threshold is not None and (not math.isfinite(ratio_threshold) or ratio_threshold <= 0):
        raise ValueError("Ratio threshold must be positive and finite")
    summary_check = {"available": summary is not None, "matches": None, "differences": {}}
    if summary is not None:
        expected = {"total_epochs": len(epochs), **{s + "_solutions": n for s, n in counts.items()}}
        differences = {k: {"observed": n, "summary": summary.get("statistics", {}).get(k)}
                       for k, n in expected.items() if summary.get("statistics", {}).get(k) != n}
        summary_check.update(matches=not differences, differences=differences)
    report = {
        "schema": "rtk.visualization.v1", "total_epochs": len(epochs), "status_counts": counts,
        "fixed_fraction": counts["fixed"] / len(epochs),
        "first_fixed_after_s": float(t[np.flatnonzero(fixed)[0]]) if np.any(fixed) else None,
        "reference": {"ecef_m": reference.tolist(), "kind": kind,
                      "external_reference": external, "label": reference_label},
        "time": {"scale": "GPST", "first_ns": str(epochs[0].time_ns),
                 "last_ns": str(epochs[-1].time_ns), "duration_s": float(t[-1]),
                 "nominal_interval_s": interval, "interval_source": "user" if interval_s else "median",
                 "gap_rule": "dt > 1.5 * nominal_interval",
                 "gaps": [{"after_epoch": int(i), "duration_s": float(dt[i])}
                          for i in np.flatnonzero(dt > 1.5 * interval)] if interval else []},
        "position_statistics": {"all": position_stats(enu[valid]), "fixed": position_stats(enu[fixed]),
                                "by_status": {s: position_stats(enu[[e.status == s for e in epochs]])
                                              for s in STATUSES if s != "invalid"}},
        "quality": {"available_samples": {k: int(np.isfinite(values(epochs, k)).sum()) for k in METRICS},
                    "nis_compared_samples": int((np.isfinite(nis) & np.isfinite(threshold)).sum()),
                    "nis_exceedances": int(np.sum(nis > threshold)), "ratio_threshold": ratio_threshold,
                    "ratio_below_threshold": int(np.sum(values(epochs, "ratio") < ratio_threshold))
                    if ratio_threshold is not None else None,
                    "reasons": dict(Counter(r for e in epochs for r in e.reasons)),
                    "fix_reasons": dict(Counter(e.fix_reason for e in epochs if e.fix_reason)),
                    "filter_actions": dict(Counter(e.filter_action for e in epochs if e.filter_action))},
        "summary_check": summary_check,
        "limitations": ["Replay of saved outputs; not a live TCP subscriber.",
                        "External coordinates are user references, not independently certified truth.",
                        "Residuals show estimator fit; fixed candidate weighted SSE is separate and dimensionless.",
                        "No CN0/elevation/per-satellite residual chart: these are absent in solution outputs."]}
    return report, enu


def chart_style(font=None):
    """中文期刊通用样式：宋体类中文、白底、细线、嵌入 PDF 字体；不伪造期刊认证。"""
    available = {f.name for f in font_manager.fontManager.ttflist}
    candidates = [font] if font else ["STSong", "SimSun", "Noto Serif SC", "Noto Serif CJK SC", "Source Han Serif SC", "Microsoft YaHei"]
    chinese_font = next((f for f in candidates if f in available), None)
    if not chinese_font:
        raise ValueError("No Chinese font found; install a CJK font and pass its family name with --font")
    fonts = (["Times New Roman"] if "Times New Roman" in available else ["DejaVu Serif"]) + [chinese_font]
    plt.rcParams.update({"font.family": fonts, "font.size": 8, "axes.titlesize": 9,
                         "axes.labelcolor": "#222222", "text.color": "#111111",
                         "axes.edgecolor": "#444444", "axes.linewidth": .6,
                         "axes.spines.top": False, "axes.spines.right": False,
                         "grid.color": "#e2e2e2", "grid.linewidth": .4,
                         "axes.grid": True, "figure.facecolor": "white", "axes.facecolor": "white",
                         "pdf.fonttype": 42,
                         "savefig.facecolor": "white", "axes.unicode_minus": True})
    return chinese_font


def save_figure(fig, output, name, subtitle, dpi):
    """18 cm 双栏宽；PNG 含 DPI 元数据，PDF 保存矢量图元并嵌入 TrueType 字体。"""
    fig.suptitle(subtitle, fontsize=10.5, y=.99)
    fig.text(.015, .012, "时间采用 GPST；统计保留文件内全部历元。", fontsize=7, color="#555555")
    fig.tight_layout(rect=(0, .035, 1, .955), pad=1.0)
    for extension in FORMATS:
        fig.savefig(output / (name + extension), dpi=dpi)
    plt.close(fig)


def scatter(ax, enu, epochs, fixed_only=False):
    for status in STATUSES[1:]:
        mask = np.array([e.status == status for e in epochs])
        if fixed_only and status != "fixed":
            continue
        if np.any(mask):
            ax.scatter(enu[mask, 0], enu[mask, 1], s=9, alpha=.55,
                       marker=MARKERS[status], color=COLORS[status], label=f"{NAMES[status]}（{mask.sum():,}）")
    ax.axhline(0, color="#bac4d1", lw=.7)
    ax.axvline(0, color="#bac4d1", lw=.7)
    ax.set(xlabel="东向偏移 / m", ylabel="北向偏移 / m", aspect="equal", adjustable="datalim")
    for axis in (ax.xaxis, ax.yaxis):
        axis.set_major_locator(MaxNLocator(nbins=5))
        formatter = ScalarFormatter(useOffset=False, useMathText=True)
        formatter.set_powerlimits((-3, 4))
        axis.set_major_formatter(formatter)
    if ax.get_legend_handles_labels()[0]:
        ax.legend(fontsize=7, loc="best", framealpha=.85)


def line_metric(ax, t, y, label, color="#168a80"):
    if np.any(np.isfinite(y)):
        ax.plot(t, y, lw=.8, color=color, label=label, marker="." if len(t) == 1 else None)
        ax.legend(fontsize=8, loc="best")
    else:
        ax.text(.5, .5, "该输出未提供此指标", ha="center", va="center", transform=ax.transAxes)
    ax.set_ylabel(label)


def segment_indices(epochs, report):
    gaps = {g["after_epoch"] + 1 for g in report["time"]["gaps"]}
    return [i for i, e in enumerate(epochs) if e.xyz is None or i in gaps]


def render_figures(epochs, report, enu, output, dpi=600, font=None):
    """五类图分别回答空间离散、位置变化、质量门禁、异常分布和轨迹问题。"""
    chosen_font = chart_style(font)
    report["export"] = {"dpi": dpi, "width_cm": 18, "chinese_font": chosen_font,
                        "formats": list(FORMATS), "pdf_fonttype": 42}
    t = elapsed_seconds(epochs)
    width = 18 / 2.54
    label = "相对给定参考坐标" if report["reference"]["external_reference"] else "相对数据中位坐标"
    fig, axes = plt.subplots(1, 2, figsize=(width, 3.5))
    scatter(axes[0], enu, epochs)
    scatter(axes[1], enu, epochs, True)
    axes[0].set_title("(a) 全部有效解")
    axes[1].set_title("(b) 固定解局部细节")
    if not report["status_counts"]["fixed"]:
        axes[1].text(.5, .5, "无固定解", ha="center", transform=axes[1].transAxes)
    save_figure(fig, output, "scatter_enu", "ENU 平面散点分布（" + label + "）", dpi)

    fig, axes = plt.subplots(4, 1, figsize=(width, 5.8), sharex=True)
    for i, name in enumerate(("东向偏移 / m", "北向偏移 / m", "天向偏移 / m")):
        for status in STATUSES[1:]:
            mask = np.array([e.status == status for e in epochs])
            axes[i].scatter(t[mask], enu[mask, i], color=COLORS[status], marker=MARKERS[status], s=3, label=NAMES[status])
        axes[i].set_ylabel(name)
    axes[0].legend(ncol=4, fontsize=8)
    state = [STATUSES.index(e.status) for e in epochs]
    axes[3].scatter(t, state, c=[COLORS[e.status] for e in epochs], s=5)
    axes[3].set(yticks=range(5), yticklabels=[NAMES[s] for s in STATUSES], xlabel="相对起始历元时间 / s")
    save_figure(fig, output, "position_timeseries", "ENU 位置与解状态时序（" + label + "）", dpi)

    fig, axes = plt.subplots(4, 2, figsize=(width, 7.8), sharex=True)
    specs = [("code_rms_m", "码拟合残差 RMS / m"), ("phase_rms_m", "相位拟合残差 RMS / m"),
             ("ratio", "模糊度比值 Ratio"), ("nis", "新息统计量 NIS"),
             ("base_dt_s", "基站时间差 / s"), ("wait_s", "配对等待时间 / s"),
             ("rows", "估计器观测行数"), ("fixed_residual_weighted_sse", "固定候选加权残差平方和")]
    for ax, (field, title) in zip(axes.flat, specs):
        line_metric(ax, t, values(epochs, field), title)
        ax.set_title(title, loc="left", fontsize=8.5)
        if field == "ratio" and report["quality"]["ratio_threshold"] is not None:
            ax.axhline(report["quality"]["ratio_threshold"], color="#b85c38", ls="--", label="配置门限")
            ax.legend(fontsize=8)
        if field == "nis" and np.any(np.isfinite(values(epochs, "nis_threshold"))):
            ax.plot(t, values(epochs, "nis_threshold"), color="#b85c38", ls="--", lw=.8, label="逐历元门限")
            ax.legend(fontsize=8)
        if field in ("ratio", "nis", "fixed_residual_weighted_sse"):
            ax.set_yscale("symlog", linthresh=1)
            available = values(epochs, field)
            if np.any(np.isfinite(available)) and np.nanmin(available) >= 0:
                ax.set_ylim(bottom=0)
    for ax in axes[-1]:
        ax.set_xlabel("相对起始历元时间 / s")
    save_figure(fig, output, "quality_timeseries", "定位质量指标时序（拟合残差与固定候选残差分列）", dpi)

    fig, axes = plt.subplots(2, 2, figsize=(width, 6.4))
    axes[0, 0].bar([NAMES[s] for s in STATUSES], [report["status_counts"][s] for s in STATUSES],
                   color=[COLORS[s] for s in STATUSES])
    for i, s in enumerate(STATUSES):
        axes[0, 0].text(i, report["status_counts"][s], str(report["status_counts"][s]), ha="center", va="bottom")
    axes[0, 0].set(title=f"(a) 解状态分布（固定率 {100 * report['fixed_fraction']:.3f}%）", ylabel="历元数")
    axes[0, 0].tick_params(axis="x", labelsize=7)
    for status in STATUSES[1:]:
        mask = np.array([e.status == status for e in epochs])
        if np.any(mask):
            distance = np.sort(np.linalg.norm(enu[mask], axis=1))
            axes[0, 1].step(np.r_[0, distance], np.r_[0, np.arange(1, len(distance) + 1) / len(distance)],
                            where="post", label=NAMES[status], color=COLORS[status])
    axes[0, 1].set_xscale("symlog", linthresh=.001)
    axes[0, 1].set(xlabel="三维偏移 / m（对称对数刻度）", ylabel="经验累积比例",
                   title="(b) 各状态三维偏移分布")
    axes[0, 1].legend(fontsize=8)
    flags = {"非固定有效解": [e.status in ("spp", "dgnss", "float") for e in epochs],
             "无效位置": [e.status == "invalid" for e in epochs],
             "NIS 超门限": (values(epochs, "nis") > values(epochs, "nis_threshold")).tolist(),
             "NIS 或门限未提供": (~(np.isfinite(values(epochs, "nis")) & np.isfinite(values(epochs, "nis_threshold")))).tolist(),
             "存在原因码": [bool(e.reasons) for e in epochs],
             "新弧或初始化": ["new_arcs" in e.filter_action or "initialize" in e.filter_action for e in epochs]}
    if report["quality"]["ratio_threshold"] is not None:
        flags["Ratio 低于门限"] = (values(epochs, "ratio") < report["quality"]["ratio_threshold"]).tolist()
        flags["Ratio 未提供"] = (~np.isfinite(values(epochs, "ratio"))).tolist()
    # Maximum per column: isolated events remain visible even on a wide, long run.
    bins = np.array_split(np.arange(len(epochs)), min(240, len(epochs)))
    matrix = np.array([[int(any(flag[i] for i in indices)) for indices in bins] for flag in flags.values()])
    axes[1, 0].imshow(matrix, aspect="auto", interpolation="nearest", vmin=0, vmax=1,
                      cmap=ListedColormap(["#eef2f7", "#b85c38"]))
    axes[1, 0].grid(False)
    axes[1, 0].tick_params(axis="y", labelsize=7)
    axes[1, 0].set(yticks=range(len(flags)), yticklabels=list(flags), xlabel="历元分箱（橙色表示箱内有标记）",
                   title="(c) 诊断事件与指标缺失")
    common = report["quality"]["fix_reasons"]
    if common:
        items = sorted(common.items(), key=lambda x: x[1])[-8:]
        translations = {"accepted": "通过固定门禁", "insufficient_continuous_lock": "连续锁定时长不足",
                        "ineligible_filter_action": "当前滤波动作不满足固定条件"}
        axes[1, 1].barh(range(len(items)), [v for _, v in items], color="#577ca7")
        axes[1, 1].set(yticks=range(len(items)), yticklabels=[str(i + 1) for i in range(len(items))])
        key = "\n".join(f"{i+1}：{translations.get(k, k)}（{v}）" for i, (k, v) in enumerate(items))
        axes[1, 1].text(.02, .97, key, va="top", fontsize=6.5, transform=axes[1, 1].transAxes,
                        bbox={"facecolor": "white", "edgecolor": "none", "alpha": .9})
        axes[1, 1].set_ylim(-.7, len(items) + 1.2)
    else:
        axes[1, 1].text(.5, .5, "未记录固定原因", ha="center", transform=axes[1, 1].transAxes)
    axes[1, 1].set(title="(d) 模糊度固定决策原因", xlabel="历元数", ylabel="原因序号")
    save_figure(fig, output, "diagnostics", "解状态、偏移分布与质量诊断汇总", dpi)

    fig, ax = plt.subplots(figsize=(width, 5.3))
    # Insert separators BEFORE a gap sample so both endpoints are preserved.
    breaks = set(segment_indices(epochs, report))
    path = []
    for i, point in enumerate(enu):
        if i in breaks:
            path.append([np.nan, np.nan])
        path.append(point[:2])
    path = np.asarray(path)
    ax.plot(path[:, 0], path[:, 1], lw=.7, color="#b7c2d2", zorder=0)
    scatter(ax, enu, epochs)
    valid_indices = [i for i, e in enumerate(epochs) if e.xyz is not None]
    for i, marker, name in ((valid_indices[0], "^", "起点"), (valid_indices[-1], "s", "终点")):
        ax.scatter(*enu[i, :2], marker=marker, s=70, facecolors="none", edgecolors="#23334a", zorder=3)
        ax.annotate(name, enu[i, :2], xytext=(7, 7), textcoords="offset points", fontsize=9)
    ax.set_title("按文件时间顺序连接，无效解与时间缺口处断线")
    save_figure(fig, output, "trajectory", "ENU 平面轨迹（" + label + "）", dpi)


def render_replay(epochs, report, enu, output):
    """完整点序列内嵌 HTML；可双击打开，无 CDN、地图服务或上传请求。"""
    t = elapsed_seconds(epochs)
    data = {"reference": report["reference"], "colors": COLORS, "breaks": segment_indices(epochs, report),
            "points": [{"t": float(t[i]), "gpst": f"{e.time_ns // 10**9}.{e.time_ns % 10**9:09d}",
                        "status": e.status, "enu": enu[i].tolist() if e.xyz is not None else None,
                        "ratio": e.metrics["ratio"], "nis": e.metrics["nis"],
                        "fix_reason": e.fix_reason} for i, e in enumerate(epochs)]}
    # Script data must never close its own script tag, even with user-controlled labels.
    payload = json.dumps(data, ensure_ascii=True, allow_nan=False).replace("<", "\\u003c")
    template = Path(__file__).with_name("rtk_trajectory_template.html").read_text(encoding="utf-8")
    (output / "trajectory.html").write_text(template.replace("__RTK_DATA__", payload), encoding="utf-8")


def file_evidence(path):
    """分块计算输入摘要，报告记录来源与哈希；不会把原始 GNSS 数据写入代码。"""
    digest = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(1024 * 1024), b""):
            digest.update(block)
    return {"path": str(path.resolve()), "size_bytes": path.stat().st_size, "sha256": digest.hexdigest()}


def publish_artifacts(stage, targets):
    """替换前备份旧目录项；文件占用等错误时恢复整批旧文件，不改写硬链接内容。"""
    output = targets[0].parent.resolve()
    backup = Path(tempfile.mkdtemp(prefix=".rtk-vis-backup-", dir=output)).resolve()
    # 递归清理仅限本次 tempfile 产生的目录；若回滚失败则保留备份供恢复。
    if backup.parent != output or not backup.name.startswith(".rtk-vis-backup-"):
        raise ValueError("Unexpected backup directory")
    changed = []
    try:
        for target in targets:
            existed = target.exists() or target.is_symlink()
            if existed:
                target.replace(backup / target.name)
            changed.append((target, existed))
            (stage / target.name).replace(target)
    except OSError as error:
        recovery_errors = []
        for target, existed in reversed(changed):
            try:
                if existed:
                    (backup / target.name).replace(target)
                elif target.exists():
                    target.unlink()
            except OSError as recovery_error:
                recovery_errors.append(str(recovery_error))
        if recovery_errors:
            raise OSError(f"Publication failed; rollback incomplete. Recovery files retained at {backup}: " +
                          "; ".join(recovery_errors)) from error
        shutil.rmtree(backup)
        raise
    shutil.rmtree(backup)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path, help="Solution CSV/JSONL, event JSONL, or directory containing solution.csv/jsonl")
    parser.add_argument("--output-dir", type=Path, help="Default: project outputs / visualization / input directory name")
    parser.add_argument("--reference-ecef", type=float, nargs=3, metavar=("X", "Y", "Z"))
    parser.add_argument("--reference-label", default="用户提供的 ECEF 参考坐标")
    parser.add_argument("--interval-s", type=float, help="Expected epoch interval; default median observed spacing")
    parser.add_argument("--ratio-threshold", type=float, help="Default from adjacent summary config digest, else no ratio gate")
    parser.add_argument("--dpi", type=int, default=600, help="Raster resolution >= 300 dpi; default 600")
    parser.add_argument("--font", help="Installed Chinese font family; default auto-detect Song/Serif CJK")
    parser.add_argument("--overwrite", action="store_true", help="Replace only the known visualization filenames")
    args = parser.parse_args(argv)
    try:
        if not 300 <= args.dpi <= 1200:
            raise ValueError("DPI must be between 300 and 1200")
        source = args.input.resolve()
        if source.is_dir():
            choices = [source / name for name in ("solution.csv", "solution.jsonl") if (source / name).is_file()]
            if len(choices) != 1:
                raise ValueError("Directory must contain exactly one solution.csv or solution.jsonl; otherwise specify a file")
            source = choices[0]
        output = (args.output_dir or Path(__file__).resolve().parents[2] / "outputs" / "visualization" / source.parent.name).resolve()
        targets = [output / (n + ext) for n in FIGURES for ext in FORMATS]
        targets += [output / "trajectory.html", output / "report.json"]
        summary_path = source.parent / "summary.json"
        if source in targets or summary_path in targets:
            raise ValueError("Output cannot replace source files")
        if any(p.is_symlink() or (p.exists() and not p.is_file()) for p in targets):
            raise ValueError("Refusing symlink or non-file output target")
        if any(p.exists() for p in targets) and not args.overwrite:
            raise ValueError("Visualization output already exists; choose another directory or explicitly use --overwrite")
        before = source.stat()
        evidence = file_evidence(source)
        epochs = load_solutions(source)
        summary = json.loads(summary_path.read_text(encoding="utf-8-sig")) if summary_path.exists() else None
        report, enu = analyze(epochs, args.reference_ecef, args.interval_s, summary,
                              args.ratio_threshold, args.reference_label)
        after = source.stat()
        if (before.st_size, before.st_mtime_ns) != (after.st_size, after.st_mtime_ns):
            raise ValueError("Input changed while reading; use a completed output snapshot")
        report["source"] = evidence
        report["summary_source"] = file_evidence(summary_path) if summary_path.exists() else None
        report["runtime"] = {"python": sys.version.split()[0], "numpy": np.__version__, "matplotlib": matplotlib.__version__}
        report["artifacts"] = [p.name for p in targets]
        output.mkdir(parents=True, exist_ok=True)
        # 先在输出目录内暂存完整图件，全部生成成功后才替换固定文件名。
        # replace 替换目录项而非写入旧文件内容，避免跟随已有硬链接改写源文件。
        with tempfile.TemporaryDirectory(prefix=".rtk-vis-", dir=output) as stage_name:
            stage = Path(stage_name)
            render_figures(epochs, report, enu, stage, args.dpi, args.font)
            render_replay(epochs, report, enu, stage)
            (stage / "report.json").write_text(json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")
            publish_artifacts(stage, targets)
        print(json.dumps({"output_dir": str(output), "epochs": len(epochs), "status_counts": report["status_counts"],
                          "summary_check": report["summary_check"]}, ensure_ascii=True))
        return 0
    except (OSError, ValueError, TypeError, KeyError, OverflowError) as exc:
        print("Visualization failed: " + str(exc), file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
