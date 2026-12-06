"""Joint and pooled machine metrics for Stage 1 command-side torque histories."""
import argparse
import json
from pathlib import Path
import re

import numpy as np

from ._table import read_columns
from .rainflow import rainflow

EXPONENTS = {"3": 3.0, "10/3": 10 / 3}
PHYSICAL_SCOPE = (
    "同几何、同载荷路径、同材料假设下的相对关节力矩载荷谱指标。"
    "输入为关节侧输出指令力矩；结果不代表绝对应力（MPa）或绝对循环寿命。"
)


def _analysis_columns(header):
    axes = sorted(int(match[1]) for name in header
                  if (match := re.fullmatch(r"tau_safe_(0|[1-9][0-9]*)_Nm", name)))
    if not 1 <= len(axes) <= 32 or axes != list(range(len(axes))):
        raise ValueError("expected 1..32 consecutive tau_safe axes starting at zero")
    return (["t_now_s", "dt_s", "drive_enable"] +
            [f"tau_safe_{i}_Nm" for i in axes] + [f"dtau_dt_{i}_Nm_s" for i in axes])


def _segments(indices, t, dt):
    """Slices into compressed active arrays. Never join across disable or dropped frames."""
    if not len(indices):
        return []
    adjacent = np.diff(indices) == 1
    elapsed = np.diff(t)
    if np.any(adjacent & (elapsed <= 0)):
        raise ValueError("enabled timestamps must increase")
    continuous = np.isclose(elapsed, dt[1:], rtol=1e-6, atol=1e-12)
    edges = np.flatnonzero(~(adjacent & continuous)) + 1
    return [slice(int(a), int(b)) for a, b in zip(np.r_[0, edges], np.r_[edges, len(t)])]


def _metrics(torque, rate, dt, saturated, sums):
    # Arrays are (enabled frames, axes). Machine saturation uses a time union.
    if len(dt):
        abs_rate = np.abs(rate)
        stats = {
            "peak_abs_tau_Nm": float(np.max(np.abs(torque))),
            "rms_tau_Nm": float(np.sqrt(np.average(np.mean(torque**2, axis=1), weights=dt))),
            "max_abs_dtau_Nm_s": float(abs_rate.max()),
            "p99_abs_dtau_Nm_s": float(np.percentile(abs_rate, 99)),
        }
    else:
        stats = dict.fromkeys(("peak_abs_tau_Nm", "rms_tau_Nm",
                               "max_abs_dtau_Nm_s", "p99_abs_dtau_Nm_s"))
    stats["saturation_ms"] = float(1000 * dt[np.any(saturated, axis=1)].sum())
    stats["damage_sum"] = {p: float(value) for p, value in zip(EXPONENTS, sums)}
    return stats


def _analyze(path, limits, names):
    data = read_columns(path, _analysis_columns)
    n = (len(data) - 3) // 2
    if n != len(limits):
        raise ValueError(f"{path}: {n} axes, expected {len(limits)} torque limits")
    enabled = data["drive_enable"]
    indices = np.flatnonzero(enabled)
    t = data["t_now_s"][enabled]
    dt = data["dt_s"][enabled]
    torque = np.column_stack([data[f"tau_safe_{i}_Nm"][enabled] for i in range(n)])
    rate = np.column_stack([data[f"dtau_dt_{i}_Nm_s"][enabled] for i in range(n)])
    if not all(np.isfinite(v).all() for v in (t, dt, torque, rate)) or np.any(dt <= 0):
        raise ValueError("enabled frames require finite channels and positive dt")
    runs = _segments(indices, t, dt)
    saturated = np.abs(torque) >= (1 - 1e-12) * limits
    sums = np.zeros((n, len(EXPONENTS)))
    cycle_counts = np.zeros(n)
    joints = []
    for i in range(n):
        for run in runs:
            for cycle in rainflow(torque[run, i]):
                cycle_counts[i] += cycle.count
                for j, power in enumerate(EXPONENTS.values()):
                    sums[i, j] += cycle.count * cycle.amplitude**power
        col = slice(i, i + 1)
        joint = _metrics(torque[:, col], rate[:, col], dt, saturated[:, col], sums[i])
        joints.append(dict(joint, axis=i, name=names[i], cycle_count=float(cycle_counts[i])))
    machine = _metrics(torque, rate, dt, saturated, sums.sum(axis=0))
    machine["cycle_count"] = float(cycle_counts.sum())
    return {"source": str(path), "frames": len(enabled), "enabled_frames": len(indices),
            "enabled_segments": len(runs), "enabled_seconds": float(dt.sum()),
            "joints": joints, "machine": machine}


def compare(case_path, baseline_path, tau_max):
    """tau_max is a Stage 1 GuardrailConfig or one positive limit per active joint."""
    if hasattr(tau_max, "dof"):
        config = tau_max
        config.validate()
        names = config.joint_names
        limits = np.asarray(config.tau_max[:config.dof], dtype=float)
    else:
        limits = np.asarray(tau_max, dtype=float)
        names = [f"joint_{i}" for i in range(limits.size)]
    if (limits.ndim != 1 or not 1 <= limits.size <= 32 or
            not np.isfinite(limits).all() or np.any(limits <= 0)):
        raise ValueError("expected 1..32 finite positive torque limits")
    case = _analyze(case_path, limits, names)
    base = _analyze(baseline_path, limits, names)
    for result, reference in zip(case["joints"] + [case["machine"]],
                                 base["joints"] + [base["machine"]]):
        result["D_rel"] = {}
        for key in EXPONENTS:
            denominator = reference["damage_sum"][key]
            result["D_rel"][key] = (result["damage_sum"][key] / denominator
                                     if denominator and case["enabled_frames"] else None)
    return {
        "metadata": {
            "physical_scope": PHYSICAL_SCOPE, "exponents": EXPONENTS,
            "formula": "sum(n*(range/2)^p)_case / sum(n*(range/2)^p)_baseline",
            "tau_max_Nm": limits.tolist(), "joint_order": list(names),
            "history": "open segments split at disabled frames and sampling gaps",
            "rms": "dt-weighted mean square over enabled frames; equal joint weights",
            "saturation": "abs(tau_safe) >= (1-1e-12)*tau_max; machine = any joint",
            "shock": "absolute recorded dtau_dt; sample P99, linear interpolation, pooled axes",
            "machine_damage": "ratio of summed joint damage proxies, common axis order assumed",
            "zero_baseline_or_empty_case": "undefined D_rel is JSON null",
        },
        "case": case, "baseline": base,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("case")
    parser.add_argument("baseline")
    parser.add_argument("--tau-max", type=float, nargs="+", required=True, metavar="Nm")
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    result = compare(args.case, args.baseline, args.tau_max)
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + "\n",
                           encoding="utf-8")


if __name__ == "__main__":
    main()
