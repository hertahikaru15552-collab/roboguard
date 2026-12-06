"""Replay every saved native trial and compare deterministic channels and the FEA window."""
import argparse
import csv
from concurrent.futures import ProcessPoolExecutor
from filecmp import cmp
import hashlib
import json
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

import numpy as np

from chaos.runner import DEFAULT_BINARY, DEFAULT_OUTPUT


def check_trial(args):
    folder, binary = args
    with TemporaryDirectory() as scratch:
        replay = Path(scratch)
        subprocess.run([binary, folder / "trial.json", replay], cwd=replay, check=True)
        if not cmp(folder / "run.json", replay / "run.json", shallow=False):
            raise ValueError(f"{folder.name}: native summary differs")
        with (folder / "telemetry.csv").open() as f, (replay / "telemetry.csv").open() as g:
            left, right = csv.reader(f), csv.reader(g)
            header = next(left)
            if header != next(right):
                raise ValueError(f"{folder.name}: telemetry header differs")
            clock = header.index("solve_us")
            frames = 0
            for frames, (a, b) in enumerate(zip(left, right, strict=True), 1):
                del a[clock], b[clock]
                if a != b:
                    raise ValueError(f"{folder.name}: telemetry differs at row {frames}")
        has_wrench = (folder / "wrench.csv").is_file()
        if has_wrench and not cmp(folder / "wrench.csv", replay / "wrench.csv", shallow=False):
            raise ValueError(f"{folder.name}: wrench differs")
        return frames, has_wrench


def check_fea(output, rows):
    root = output / "fea_worst"
    meta = json.loads((root / "metadata.json").read_text())
    schema = ["t", "Fx", "Fy", "Fz", "Mx", "My", "Mz"]
    loads = root / "loads.csv"
    with loads.open() as f:
        if next(csv.reader(f)) != schema:
            raise ValueError("FEA channel names/order differ")
    digest = hashlib.sha256(loads.read_bytes()).hexdigest()
    if digest != meta["loads_csv_sha256"]:
        raise ValueError("FEA checksum mismatch")
    # Compute the winning peak independently from every wrench history, including approach.
    peaks = []
    for row in rows:
        if row["task"] != "tilted_wipe":
            continue
        source = output / "runs" / row["trial"] / "wrench.csv"
        w = np.loadtxt(source, delimiter=",", skiprows=1)
        dt = np.diff(w[:, 0], prepend=-.001)
        jumps = np.linalg.norm(np.diff(w[:, 1:4], axis=0, prepend=np.zeros((1, 3))), axis=1) / dt
        k = jumps.argmax()
        peaks.append((jumps[k], row["trial"], w[k, 0]))
    peak, trial, time_s = max(peaks, key=lambda p: p[0])
    if trial != meta["trial"] or not np.isclose(peak, meta["peak_contact_dF_N_s"], rtol=1e-10):
        raise ValueError("worst contact shock mismatch")
    np.testing.assert_equal(time_s, meta["contact_shock_time_s"])
    w = np.loadtxt(output / "runs" / trial / "wrench.csv", delimiter=",", skiprows=1)
    lo, hi = meta["sampled_window_s"]
    expected = w[(w[:, 0] >= lo) & (w[:, 0] <= hi)]
    np.testing.assert_array_equal(np.loadtxt(loads, delimiter=",", skiprows=1), expected)
    if len(expected) != meta["samples"]:
        raise ValueError("FEA sample count differs")
    return len(expected), digest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--binary", type=Path, default=DEFAULT_BINARY)
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args()
    root = args.output.resolve()
    rows = json.loads((root / "summary.json").read_text())["results"]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        counts = list(pool.map(check_trial, [(root / "runs" / r["trial"], args.binary.resolve()) for r in rows]))
    print(f"native_replays={len(rows)} identical_state_and_command_frames={sum(n for n, _ in counts)} "
          f"identical_wrench_files={sum(w for _, w in counts)} excluded_column=solve_us")
    samples, digest = check_fea(root, rows)
    print(f"FEA exact source rows={samples} all 6 channels and timestamps verified sha256={digest}")


if __name__ == "__main__":
    main()
