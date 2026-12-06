"""UR5e-specific acquisition and reduction hooks for the generic JSON trial scheduler."""
from pathlib import Path
import re
import subprocess
import xml.etree.ElementTree as ET

from adapters.common.actuator_metrics import derive, applied_metrics

from chaos.classifier import classify
from telemetry.export_fea_loads import export_loads


class Ur5eExperiment:
    classify = staticmethod(classify)

    @staticmethod
    def provenance(binary, model, digest):
        xml = Path(model)
        tree = ET.parse(xml)
        folder = tree.find("compiler").get("meshdir","")
        meshes = {element.attrib["file"] for element in tree.findall("./asset/mesh")}
        paths = [xml] + sorted(xml.parent/folder/name for name in meshes)
        linked = subprocess.check_output(["ldd",str(binary)],text=True)
        sdk = re.search(r"libmujoco[^ ]* => (\S+)",linked)
        if not sdk:
            raise RuntimeError("native executable lacks a resolved MuJoCo SDK")
        return {"executable_sha256":digest(binary), "mujoco_library":sdk[1],
                "mujoco_sha256":digest(sdk[1]), "model_files":{str(p):digest(p) for p in paths},
                "profile_sha256":digest(__file__), "derived_schema":digest(Path(__file__).parents[1]/"common/actuator_metrics.py")}

    @staticmethod
    def extra_files(job):
        return ["applied.npy"] + (["wrench.csv"] if job["task"]=="tilted_wipe" else [])

    derive = staticmethod(derive)

    @staticmethod
    def additional_metrics(folder, baseline, job, write_json):
        return applied_metrics(folder, baseline, [150,150,150,28,28,28], write_json)

    @staticmethod
    def finalize(rows,runs,output,cfg,write_json):
        wipes=[r for r in rows if r["task"]=="tilted_wipe"]
        if not wipes:
            return {}
        worst=max(wipes,key=lambda r:r["peak_contact_dF_N_s"])
        t,h=worst["contact_shock_time_s"],cfg["fea_half_window_s"]
        meta=export_loads(runs/worst["trial"]/"wrench.csv",output/"fea_worst",kind="wrench",
                          frame="right-handed MuJoCo world XYZ; table force acting on UR5e probe",
                          reference_point="moving attachment_site (probe sphere center); moments about this point",
                          start=max(0,t-h),end=min((worst["steps"]-1)*.001,t+h))
        meta.update(trial=worst["trial"],selection="largest norm of consecutive probe force differences / dt",
                    peak_contact_dF_N_s=worst["peak_contact_dF_N_s"],contact_shock_time_s=t)
        write_json(output/"fea_worst/metadata.json",meta)
        print(f"FEA: {worst['trial']} t={t:.3f}s peak_dF={worst['peak_contact_dF_N_s']:.3f} N/s;"
              f" samples={meta['samples']} sha256={meta['loads_csv_sha256']}")
        return {"fea":meta}
