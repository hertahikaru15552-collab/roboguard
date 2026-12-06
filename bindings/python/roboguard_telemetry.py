"""Off-thread exporters for snapshots returned by GuardrailPipeline.drain_telemetry()."""
import csv
from pathlib import Path


def export_telemetry(path, frames, dof):
    """Write a CSV or a structured little-endian NumPy .npy array in FIFO order."""
    import numpy as np

    if not 1 <= dof <= 32:
        raise ValueError("expected 1..32 active axes")
    frames = tuple(frames)
    if any(frame.dof != dof for frame in frames):
        raise ValueError("frame joint count differs from export schema")
    path = Path(path)
    if path.suffix not in (".csv", ".npy"):
        raise ValueError("expected .csv or .npy")
    scalar_types = [
        ("t_now_s", "<f8"), ("dt_s", "<f8"), ("state", "u1"),
        ("fault_flags", "<u4"), ("latched_flags", "<u4"),
        ("command_valid", "?"), ("drive_enable", "?"), ("accepted_seq", "<u8"),
        ("sequence_gap", "<u8"), ("missing_sequences", "<u8"), ("ticks_without_accept", "<u8"),
        ("plan_age_s", "<f8"), ("solve_us", "<f8"), ("coupling_slack", "<f8"),
    ]
    axis_fields = [
        ("q", "rad"), ("dq", "rad_s"), ("tau_raw", "Nm"), ("tau_safe", "Nm"),
        ("dtau_dt", "Nm_s"), ("position_slack", "Nm"), ("speed_slack", "Nm"),
        ("power_slack", "W"),
    ]
    columns = [f"{name}_{i}_{unit}" for name, unit in axis_fields for i in range(dof)]
    schema = np.dtype(scalar_types + [(name, "<f8") for name in columns])

    def records():
        for frame in frames:
            o = frame.output
            row = [frame.t_now, frame.dt, int(o.state), o.fault_flags, o.latched_flags,
                   o.command_valid, o.drive_enable, o.accepted_seq, o.sequence_gap,
                   o.missing_sequences, o.ticks_without_accept, o.plan_age, o.solve_us,
                   o.coupling_slack]
            for name, _unit in axis_fields:
                values = getattr(frame if name in ("q", "dq") else o, name)
                row.extend(values[:dof])
            yield tuple(row)

    if path.suffix == ".npy":
        np.save(path, np.fromiter(records(), dtype=schema), allow_pickle=False)
    else:
        with path.open("w", encoding="utf-8", newline="") as output:
            writer = csv.writer(output)
            writer.writerow(schema.names)
            writer.writerows(records())
