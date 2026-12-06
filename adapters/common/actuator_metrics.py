"""Stage 2 reducer for measured MuJoCo actuator torques."""
import numpy as np
from telemetry._table import read_columns
from telemetry.fatigue_metrics import compare


def derive(work, job):
    # Stage 2 expects tau_safe/dtau_dt. Build a separate, explicit actuator-side view.
    n=len(job["guardrail"]["joints"])
    axes=[f"tau_applied_{i}_Nm" for i in range(n)]
    base=["t_now_s","dt_s","drive_enable"]
    cols=read_columns(work/"telemetry.csv",lambda _:base+axes)
    schema=[("t_now_s","f8"),("dt_s","f8"),("drive_enable","?")]
    for i in range(n):
        schema.extend([(f"tau_safe_{i}_Nm","f8"),(f"dtau_dt_{i}_Nm_s","f8")])
    data=np.empty(len(cols["dt_s"]),dtype=schema)
    for key in base:
        data[key]=cols[key]
    for i,key in enumerate(axes):
        tau=cols[key]
        data[f"tau_safe_{i}_Nm"]=tau
        data[f"dtau_dt_{i}_Nm_s"]=np.diff(tau,prepend=0.)/data["dt_s"]
    np.save(work/"applied.npy",data,allow_pickle=False)

def applied_metrics(folder, baseline, limits, write_json):
    # Model actuator ranges are verified by the native adapter during model setup.
    report=compare(folder/"applied.npy",baseline/"applied.npy",limits)
    report["metadata"]["physical_scope"]=(
        "MuJoCo qfrc_actuator after common plant force clipping, enabled frames. "
        "Joint-side relative load spectrum only; no absolute stress or lifetime.")
    write_json(folder/"applied_fatigue.json",report)
    m=report["case"]["machine"]
    return {"applied_peak_abs_tau_Nm":m["peak_abs_tau_Nm"],"applied_max_abs_dtau_Nm_s":m["max_abs_dtau_Nm_s"],
            "applied_p99_abs_dtau_Nm_s":m["p99_abs_dtau_Nm_s"],"applied_saturation_ms":m["saturation_ms"],
            "applied_D_rel_p3":m["D_rel"]["3"],"applied_D_rel_p10_3":m["D_rel"]["10/3"]}

