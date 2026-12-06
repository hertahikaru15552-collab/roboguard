"""Go2 acquisition, paired load spectra and physical outcome classification."""
from dataclasses import dataclass
from pathlib import Path
import json
import numpy as np
import subprocess
import re
import xml.etree.ElementTree as ET

from chaos.injectors import FaultConfig
from adapters.common.actuator_metrics import derive, applied_metrics
from telemetry.export_fea_loads import export_loads
from telemetry._table import read_columns

FEET = ("FL", "FR", "RL", "RR")


@dataclass(frozen=True)
class Go2Faults(FaultConfig):
    start_ms: int = 1250
    friction_coefficient: float = .6
    push_N: float = 0.
    push_start_ms: int = 1350
    push_ms: int = 100

    def __post_init__(self):
        super().__post_init__()
        if min(self.push_start_ms, self.push_ms) < 0:
            raise ValueError("negative push timing")
        if (self.q_noise_rad or self.dq_noise_rad_s or self.payload_kg or self.tilt_offset_deg
                or self.contact_stiffness_scale != 1.):
            raise ValueError("unsupported Go2 plant perturbation")


class Go2Experiment:
    faults = Go2Faults
    derive = staticmethod(derive)

    @staticmethod
    def extra_files(job):
        return ["applied.npy", *(f"{leg}_wrench.csv" for leg in FEET)]

    @staticmethod
    def provenance(binary, model, digest):
        paths = set()

        def collect(xml):
            xml = xml.resolve()
            if xml in paths:
                return
            paths.add(xml)
            root = ET.parse(xml)
            for child in root.findall(".//include"):
                collect(xml.parent / child.attrib["file"])
            for mesh in root.findall("./asset/mesh"):
                paths.add((xml.parent / mesh.attrib["file"]).resolve())

        collect(Path(model))
        linked = subprocess.check_output(["ldd", str(binary)], text=True)
        sdk = re.search(r"libmujoco[^ ]* => (\S+)", linked)[1]
        return dict(executable_sha256=digest(binary), mujoco_library=sdk, mujoco_sha256=digest(sdk),
                    model_files={str(p):digest(p) for p in sorted(paths)}, profile_sha256=digest(__file__),
                    derived_schema=digest(Path(__file__).parents[1]/"common/actuator_metrics.py"))

    @staticmethod
    def additional_metrics(folder, baseline, job, write_json):
        metrics = applied_metrics(folder, baseline, [23.7, 23.7, 45.43]*4, write_json)
        # Stage 2 uses enabled intervals. Also measure the physical cut to zero and the fall window.
        data=np.load(folder/"applied.npy", mmap_mode="r", allow_pickle=False)
        slew=np.max(np.abs(np.column_stack([data[f"dtau_dt_{i}_Nm_s"] for i in range(12)])),axis=1)
        metrics["all_frames_applied_max_abs_dtau_Nm_s"]=float(slew.max())
        fall=json.loads((folder/"run.json").read_text())["fall_s"]
        metrics["fall_window_applied_peak_Nm_s"]=(None if fall is None else
            float(slew[abs(data["t_now_s"]-fall)<=.100+1e-12].max()))
        states=read_columns(folder/"telemetry.csv",lambda _:["t_now_s","state","fault_flags"])
        flags=states["fault_flags"].astype(int)
        stops=np.flatnonzero(states["state"]==5)
        tilts=np.flatnonzero(flags & (1<<4))
        metrics["first_estop_flags"]=int(flags[stops[0]]) if len(stops) else None
        metrics["first_over_tilt_s"]=float(states["t_now_s"][tilts[0]]) if len(tilts) else None
        return metrics

    @staticmethod
    def classify(row, rules):
        if row["fall_s"] is not None:
            return "FALL", "base height below 0.15 m or tilt above 0.85 rad"
        if row["estop_frames"]:
            return "ESTOP", "latched drive disable"
        if row["velocity_rmse_m_s"] > rules["max_velocity_rmse_m_s"]:
            return "TRACKING_LOSS", "horizontal velocity RMSE exceeds limit"
        if row["damping_frames"] or row["degraded_frames"]:
            return "DEGRADED_SAFE", "protective transition and successful gait"
        return "PASS", "completed gait within velocity tolerance"

    @staticmethod
    def finalize(rows, runs, output, cfg, write_json):
        worst = max(rows, key=lambda r:r["peak_contact_dF_N_s"])
        case = runs / worst["trial"]
        root = output / "fea_worst"
        t, h = worst["contact_shock_time_s"], cfg["fea_half_window_s"]
        products = {}
        for channel, kind in (("command","joint_command"), ("actuator","joint_applied"),
                              *((leg,"wrench") for leg in FEET)):
            joint = kind != "wrench"
            meta = export_loads(case/("telemetry.csv" if joint else f"{channel}_wrench.csv"), root/channel,
                                kind=kind, frame=("positive MJCF joint axes" if joint else
                                                  "right-handed MuJoCo world XYZ; floor acting on foot"),
                                reference_point=("each revolute joint origin" if joint else
                                                 f"moving center of {channel} spherical foot geom"),
                                start=max(0.,round(t-h,9)), end=round(t+h,9)+1e-12)
            if joint:
                meta["joint_order"] = json.loads((case/"trial.json").read_text())["guardrail"]["joints"]
            meta["trial"] = worst["trial"]
            write_json(root/channel/"metadata.json",meta)
            products[channel] = meta
        selection = dict(trial=worst["trial"], foot=worst["shock_foot"], time_s=t,
                         criterion="maximum single-foot norm(delta world force)/dt across entire experiment",
                         peak_N_s=worst["peak_contact_dF_N_s"], products=products)
        write_json(root/"metadata.json",selection)
        print(f"FEA: {worst['trial']} foot={worst['shock_foot']} t={t:.3f} s; exports={len(products)}")
        return {"fea":selection}
