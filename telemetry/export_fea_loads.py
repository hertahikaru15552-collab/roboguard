"""Export SI boundary load histories for one-way tabular FEA input."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import re
from tempfile import TemporaryDirectory

import numpy as np

from ._table import read_columns

WRENCH = ("Fx", "Fy", "Fz", "Mx", "My", "Mz")


def export_loads(source, directory, *, kind, frame, reference_point, start=None, end=None):
    """Select a closed interval without interpolation. Moments are about reference_point."""
    if kind not in ("joint_command", "joint_reaction", "joint_applied", "wrench"):
        raise ValueError("unknown load kind")
    if not frame.strip() or not reference_point.strip():
        raise ValueError("describe the coordinate frame and load reference point")
    if any(x is not None and not np.isfinite(x) for x in (start, end)):
        raise ValueError("window bounds must be finite")
    if start is not None and end is not None and start > end:
        raise ValueError("start exceeds end")

    def select(header):
        time_name = "t" if "t" in header else "t_now_s"
        if kind == "wrench":
            return [time_name, *WRENCH]
        prefix = {"joint_command":"tau_safe", "joint_applied":"tau_applied", "joint_reaction":"tau_reaction"}[kind]
        indices = sorted(int(m[1]) for name in header
                         if (m := re.fullmatch(prefix + r"_(0|[1-9][0-9]*)_Nm", name)))
        if not indices or indices != list(range(len(indices))):
            raise ValueError(f"expected consecutive {prefix} columns")
        return [time_name] + [f"{prefix}_{i}_Nm" for i in indices]

    columns = read_columns(source, select)
    time_name, *channels = columns.keys()
    t = columns.pop(time_name)
    if not np.isfinite(t).all() or np.any(np.diff(t) <= 0):
        raise ValueError("FEA history requires finite, strictly increasing timestamps")
    chosen = np.ones(len(t), dtype=bool)
    if start is not None:
        chosen &= t >= start
    if end is not None:
        chosen &= t <= end
    t = t[chosen]
    if not t.size:
        raise ValueError("window contains no samples")
    loads = np.column_stack([columns[name][chosen] for name in channels])
    if not np.isfinite(loads).all():
        raise ValueError("selected load history contains nonfinite values")

    def peak(values):
        index = int(np.argmax(np.abs(values)))
        return {"time_s": float(t[index]), "value": float(values[index]),
                "absolute_value": float(abs(values[index]))}

    units = dict.fromkeys(channels, "N·m")
    peaks = {name: peak(loads[:, i]) for i, name in enumerate(channels)}
    if kind == "wrench":
        units.update(dict.fromkeys(WRENCH[:3], "N"))
        peaks["force_norm_N"] = peak(np.linalg.norm(loads[:, :3], axis=1))
        peaks["moment_norm_Nm"] = peak(np.linalg.norm(loads[:, 3:], axis=1))
    spacing = np.diff(t)
    uniform = bool(spacing.size and np.allclose(spacing, spacing.mean(), rtol=1e-6, atol=1e-12))
    effective = float(1 / spacing.mean()) if spacing.size else None
    metadata = {
        "source": str(source), "load_kind": kind, "coordinate_frame": frame,
        "reference_point": reference_point, "channel_units": {"t": "s", **units},
        "requested_window_s": [start, end], "sampled_window_s": [float(t[0]), float(t[-1])],
        "samples": int(t.size), "sampling_rate_Hz": effective if uniform else None,
        "effective_sampling_rate_Hz": effective, "uniform_sampling": uniform,
        "peak_by_absolute_value": peaks, "time_basis": "original timestamps, no resampling",
    }
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    if Path(source).resolve() in {(directory/"loads.csv").resolve(), (directory/"metadata.json").resolve()}:
        raise ValueError("output would replace the source history")
    with TemporaryDirectory(dir=directory) as scratch:
        staged = Path(scratch)
        with (staged/"loads.csv").open("w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(["t", *channels])
            writer.writerows(zip(t, *loads.T))
        with (staged/"loads.csv").open("rb") as stream:
            digest = hashlib.sha256()
            for chunk in iter(lambda: stream.read(1 << 20), b""):
                digest.update(chunk)
        metadata["loads_csv_sha256"] = digest.hexdigest()
        (staged/"metadata.json").write_text(json.dumps(metadata, indent=2, ensure_ascii=False,
                                                      allow_nan=False) + "\n", encoding="utf-8")
        (staged/"loads.csv").replace(directory/"loads.csv")
        (staged/"metadata.json").replace(directory/"metadata.json")
    return metadata


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source")
    parser.add_argument("directory")
    parser.add_argument("--kind", choices=("joint_command", "joint_reaction", "joint_applied", "wrench"), required=True)
    parser.add_argument("--frame", required=True)
    parser.add_argument("--reference-point", required=True)
    parser.add_argument("--start", type=float)
    parser.add_argument("--end", type=float)
    args = parser.parse_args()
    export_loads(**vars(args))


if __name__ == "__main__":
    main()
