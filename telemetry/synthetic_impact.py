"""Reproduce the Stage 2 load-spectrum experiment with the built Stage 1 extension."""
import argparse
import json
from pathlib import Path

import numpy as np
import roboguard_py as rg

from .fatigue_metrics import compare, EXPONENTS
from .export_fea_loads import export_loads

DT = 0.001
AXES = 2


def requests(t):
    low = np.column_stack((3.5*np.sin(2*np.pi*2*t), 2.5*np.sin(2*np.pi*3*t)))
    # 100 Hz vibration burst plus a rectangular load step and a shorter notch.
    burst = (t >= .35) & (t < 1.65)
    vibration = 8 * np.sin(2*np.pi*100*t) * burst
    step = 12*((t >= .75) & (t < 1.25)) - 8*((t >= 1.05) & (t < 1.063))
    impact = vibration + step
    return low, low + np.column_stack((impact, -.7*impact))


def bypass(path, t, command):
    """Raw actuator passthrough measured on the same enable schedule, zero initial torque."""
    schema = [("t_now_s", "<f8"), ("dt_s", "<f8"), ("drive_enable", "?")]
    for i in range(AXES):
        schema += [(f"tau_safe_{i}_Nm", "<f8"), (f"dtau_dt_{i}_Nm_s", "<f8")]
    data = np.zeros(len(t), dtype=schema)
    data["t_now_s"] = t
    data["dt_s"] = DT
    data["drive_enable"][1:] = True
    for i in range(AXES):
        tau = data[f"tau_safe_{i}_Nm"]
        tau[1:] = command[1:, i]
        data[f"dtau_dt_{i}_Nm_s"][1:] = np.diff(tau) / DT
    np.save(path, data, allow_pickle=False)


def guarded(directory, config, t, command):
    pipeline = rg.GuardrailPipeline(config)
    sample = rg.GuardrailInput()
    sample.dt = DT
    sample.has_command = True
    frames = []
    for k, now in enumerate(t):
        sample.t_now = sample.t_issue = now
        sample.seq_id = k
        sample.enable = k > 0
        sample.tau_cmd[:AXES] = command[k]
        out = pipeline.step(sample)
        if out.drive_enable != sample.enable or out.fault_flags:
            raise RuntimeError(f"unexpected state/flags on sample {k}: {out.state}, {out.fault_flags}")
        if (k+1) % 128 == 0:
            frames.extend(pipeline.drain_telemetry())
    frames.extend(pipeline.drain_telemetry())
    if pipeline.dropped or len(frames) != len(t):
        raise RuntimeError("incomplete telemetry")
    for suffix in (".npy", ".csv"):
        rg.export_telemetry(directory/("guarded"+suffix), frames, AXES)


def run(directory):
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    config = rg.GuardrailConfig(AXES)
    config.dtau_max[:AXES] = [300.0, 240.0]
    t = np.arange(2001)*DT
    low, command = requests(t)
    bypass(directory/"low_frequency.npy", t, low)
    bypass(directory/"raw.npy", t, command)
    guarded(directory, config, t, command)

    raw_vs_low = compare(directory/"raw.npy", directory/"low_frequency.npy", config)
    guard_vs_low = compare(directory/"guarded.npy", directory/"low_frequency.npy", config)
    guard_vs_raw = compare(directory/"guarded.csv", directory/"raw.npy", config)
    result = {"experiment": {"dt_s": DT, "duration_s": float(t[-1]), "dof": AXES,
                             "dtau_max_Nm_s": config.dtau_max[:AXES].tolist(),
                             "data": "synthetic joint commands; q=dq=0; first frame disabled",
                             "extension": str(rg.__file__)},
              "raw_vs_low": raw_vs_low, "guard_vs_low": guard_vs_low, "guard_vs_raw": guard_vs_raw}
    (directory/"comparison.json").write_text(json.dumps(result, ensure_ascii=False, indent=2,
                                                        allow_nan=False) + "\n", encoding="utf-8")
    export_loads(directory/"guarded.npy", directory/"fea_joint", kind="joint_command",
                 frame="synthetic model joint axes, positive along increasing q",
                 reference_point="joint 0 and joint 1 generalized coordinates", start=.74, end=.80)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    result = run(parser.parse_args().directory)
    raw = result["raw_vs_low"]["case"]["machine"]
    guard = result["guard_vs_low"]["case"]["machine"]
    relative = result["guard_vs_raw"]["case"]["machine"]["D_rel"]
    print(f"enabled_frames={result['guard_vs_raw']['case']['enabled_frames']} dof={AXES} dt_s={DT}")
    print("metric                       Raw      RoboGuard    reduction")
    for key in ("max_abs_dtau_Nm_s", "p99_abs_dtau_Nm_s"):
        print(f"{key:<22} {raw[key]:10.3f} {guard[key]:12.3f} {100*(1-guard[key]/raw[key]):10.3f}%")
    for p in EXPONENTS:
        print(f"D_rel(p={p},base=low) {raw['D_rel'][p]:12.6f} {guard['D_rel'][p]:12.6f}"
              f" {100*(1-relative[p]):10.3f}%")


if __name__ == "__main__":
    main()
