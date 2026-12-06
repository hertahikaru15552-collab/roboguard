import csv
import json
import os
from pathlib import Path
import subprocess

import pytest
import yaml

from adapters.go2_ros2.experiment import Go2Experiment, Go2Faults
from chaos.runner import ROOT, jobs_for


def test_go2_faults_and_paired_design():
    _, jobs = jobs_for(ROOT/"configs/chaos_matrix/go2_sweep.yaml", Go2Experiment)
    for i in range(0,len(jobs),3):
        group=jobs[i:i+3]
        assert {j["mode"] for j in group} == {"raw","clamp_only","roboguard"}
        assert len({j["seed"] for j in group})==1
        assert all(j["faults"]==group[0]["faults"] for j in group)
    assert len(jobs)>=81
    for values in ({"push_N":float("nan")},{"push_ms":-1},{"q_noise_rad":1.}):
        with pytest.raises(ValueError):
            Go2Faults(**values)


def test_same_python_core_both_yaml_configs():
    import roboguard_py as rg
    for model,n in (("ur5e",6),("go2",12)):
        vals=yaml.safe_load((ROOT/f"configs/{model}_guardrail.yaml").read_text())
        c=rg.GuardrailConfig(n)
        for name,value in vals.items():
            if name=="joints":
                c.joint_names=value
                continue
            if isinstance(value,list):
                getattr(c,name)[:n]=value
            else:
                setattr(c,name,value)
        c.validate()
        core=rg.GuardrailPipeline(c)
        frame=rg.GuardrailInput()
        frame.q[:n]=[(lo+hi)/2 for lo,hi in zip(vals["q_min"],vals["q_max"])]
        frame.has_tilt=frame.has_command=frame.enable=True
        frame.dt=.001
        for k in range(2):
            frame.t_now=frame.t_issue=k*.001
            frame.seq_id=k
            out=core.step(frame)
        assert out.drive_enable
        frame.seq_id=2
        frame.t_now=frame.t_issue=.002
        frame.tilt=.70
        assert core.step(frame).drive_enable == (model=="ur5e")


def test_nominal_gait_and_protective_timeout(tmp_path):
    _, jobs=jobs_for(ROOT/"configs/chaos_matrix/go2_sweep.yaml", Go2Experiment)
    exe=os.environ.get("GO2_TRIAL",ROOT/"build-Release/go2_trial")
    for case, mode in (("nominal","raw"),("delay_20","roboguard")):
        job=next(j for j in jobs if j["condition"]==case and j["mode"]==mode)
        config=tmp_path/f"{case}.json"
        config.write_text(json.dumps(job))
        dst=tmp_path/case
        subprocess.run([exe,config,dst],check=True)
        summary=json.loads((dst/"run.json").read_text())
        if case=="nominal":
            assert summary["fall_s"] is None
            assert .27 < summary["mean_vx_m_s"] < .33
            assert summary["velocity_rmse_m_s"] < .06
            assert min(summary["diagonal_FL_RR_frames"],summary["diagonal_FR_RL_frames"])>500
            with (dst/"FL_wrench.csv").open() as f:
                loads=list(csv.DictReader(f))
            assert min(float(r["Fz"]) for r in loads)>=-1e-8
            assert max(float(r["Fz"]) for r in loads)>30
        else:
            assert summary["first_damping_s"] < summary["fall_s"]
            assert summary["age_hard_frames"] > 0
            assert summary["first_estop_s"] < summary["fall_s"]
