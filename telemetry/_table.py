"""Read requested columns from Stage 1 CSV or flat structured NPY files."""
import csv
from pathlib import Path

import numpy as np


def _boolean(values):
    if values.dtype.kind == "b":
        return values
    if values.dtype.kind in "iuf":
        if not np.all((values == 0) | (values == 1)):
            raise ValueError("invalid drive_enable value")
        return values.astype(bool)
    text = np.char.lower(values.astype(str))
    if not np.all(np.isin(text, ["true", "false", "1", "0"])):
        raise ValueError("invalid drive_enable value")
    return np.isin(text, ["true", "1"])


def read_columns(path, select):
    """select(header) returns ordered field names. Unused fields are never cast."""
    path = Path(path)

    def selected(header):
        if not header or len(set(header)) != len(header):
            raise ValueError("expected a table with unique column names")
        names = list(select(header))
        missing = set(names).difference(header)
        if missing:
            raise ValueError(f"missing columns: {sorted(missing)}")
        return names

    if path.suffix.lower() == ".npy":
        data = np.load(path, mmap_mode="r", allow_pickle=False)
        if data.ndim != 1 or not data.dtype.names:
            raise ValueError("expected a one-dimensional structured NPY")
        columns = {name: data[name] for name in selected(data.dtype.names)}
    elif path.suffix.lower() == ".csv":
        with path.open(encoding="utf-8-sig", newline="") as stream:
            rows = csv.reader(stream)
            header = next(rows, [])
            names = selected(header)
            indices = [header.index(name) for name in names]
            columns = {name: [] for name in names}
            for row in rows:
                if len(row) != len(header):
                    raise ValueError(f"incomplete CSV record at line {rows.line_num}")
                for name, index in zip(names, indices):
                    columns[name].append(row[index])
    else:
        raise ValueError("expected a CSV or NPY input")
    result = {}
    for name, values in columns.items():
        values = np.asarray(values)
        if values.ndim != 1 or values.dtype.kind in "cV":
            raise ValueError(f"expected a real scalar channel: {name}")
        result[name] = _boolean(values) if name == "drive_enable" else values.astype(float, copy=False)
    return result
