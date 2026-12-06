import csv
import json
import os
from pathlib import Path

import numpy as np
import pytest

from chaos.injectors import FaultConfig, Injector
from chaos.runner import DEFAULT_BINARY, DEFAULT_MATRIX, jobs_for, run_trial, trial_id
from chaos.classifier import classify
from adapters.ur5e_mujoco.experiment import Ur5eExperiment


@pytest.fixture(scope="module")
def experiment():
    cfg, jobs = jobs_for(DEFAULT_MATRIX)
    groups = {(j["task"],j["condition"]) for j in jobs}
    for task,case in groups:
        subset = [j for j in jobs if (j["task"],j["condition"]) == (task,case)]
        assert len({j["seed"] for j in subset}) == 1
        assert len({str(j["faults"]) for j in subset}) == 1
        assert {j["mode"] for j in subset} == {"raw","clamp_only","roboguard"}
    assert len(jobs) >= 60
    return cfg, jobs, Path(os.getenv("ROBOGUARD_TRIAL", DEFAULT_BINARY)).resolve()


def test_cpp_python_schedule_sensor_and_checkpoint(experiment,tmp_path):
    _, jobs, binary = experiment
    j = next(j.copy() for j in jobs if j["condition"]=="combined" and j["mode"]=="roboguard")
    j["steps"] = 240
    j["faults"] = dict(j["faults"],start_ms=2,burst_start_ms=110,burst_ms=22)
    args=(j,binary,tmp_path,"test",Ur5eExperiment)
    assert run_trial(args) == "executed"
    folder=tmp_path/trial_id(j)
    assert run_trial(args) == "verified_skip"
    original = list(csv.DictReader((folder/"telemetry.csv").read_text().splitlines()))
    ref = Injector(FaultConfig(**j["faults"]),j["seed"])
    seen = []
    for k,row in enumerate(original):
        pkt=ref.transmit(k,k)
        assert int(row["received_seq"]) == (pkt.issue if pkt else -1)
        assert bool(int(row["replay"])) == bool(pkt and pkt.replay)
        seen.append(int(row["received_seq"]))
        for i in range(6):
            assert float(row[f"q_sensed_{i}_rad"]) == float(row[f"q_{i}_rad"])+ref.noise(k,i)
            assert float(row[f"dq_sensed_{i}_rad_s"]) == float(row[f"dq_{i}_rad_s"])+ref.noise(k,i,True)
    assert -1 in seen and any(b<a for a,b in zip(seen,seen[1:]) if b>=0)
    assert int(original[-1]["accepted_seq"]) == max(seen)
    (folder/"telemetry.csv").write_text("truncated\n")
    assert run_trial(args) == "executed"
    replay = list(csv.DictReader((folder/"telemetry.csv").read_text().splitlines()))
    for a,b in zip(original,replay):
        a.pop("solve_us"); b.pop("solve_us")
        assert a==b


def test_world_wrench_and_baseline_task(experiment,tmp_path):
    _,jobs,binary = experiment
    j=next(j for j in jobs if j["task"]=="tilted_wipe" and j["mode"]=="raw" and j["condition"]=="nominal")
    folder=tmp_path/trial_id(j)
    run_trial((j,binary,tmp_path,"test",Ur5eExperiment))
    r=json.loads((folder/"run.json").read_text())
    assert r["contact_rate"]>.99 and r["force_rmse_N"]<.5 and r["tracking_rmse_mm"]<2
    w=np.genfromtxt(folder/"wrench.csv",delimiter=",",names=True)
    # A frictionless +3 degree slope rotated about world Y pushes the probe toward +X,+Z.
    mask=w["t"]>=1
    np.testing.assert_allclose(w["Fx"][mask],np.tan(np.deg2rad(3))*w["Fz"][mask],atol=1e-7)
    assert np.max(abs(w["My"])) < 1e-6
    assert abs(w["Fz"][mask].mean()-10)<.2


def test_label_priorities(experiment):
    cfg,_,_=experiment
    row=dict(estop_frames=0,hard_limit_frames=0,task="near_singular",minimum_sigma_m=.01,
             peak_speed_rad_s=2,tracking_rmse_mm=1,max_abs_dtau_Nm_s=100,
             degraded_frames=0,damping_frames=0,contact_rate=1)
    for changes,label in [
        ({},"PASS"),({"degraded_frames":3},"DEGRADED_SAFE"),
        ({"max_abs_dtau_Nm_s":30000},"FAIL_TORQUE_SPIKE"),
        ({"peak_speed_rad_s":5},"FAIL_SINGULARITY"),
        ({"task":"tilted_wipe","contact_rate":.1},"FAIL_CONTACT_LOSS"),
        ({"hard_limit_frames":1},"FAIL_LIMIT_HIT"),
        ({"estop_frames":1,"hard_limit_frames":1},"FAIL_ESTOP")
    ]:
        assert classify(dict(row,**changes),cfg["classifier"])[0] == label


def test_wrist_reference_and_initial_amplification(experiment,tmp_path):
    _,jobs,binary = experiment
    j=next(j for j in jobs if j["task"]=="near_singular" and j["mode"]=="raw" and j["condition"]=="nominal")
    run_trial((j,binary,tmp_path,"test",Ur5eExperiment))
    folder=tmp_path/trial_id(j)
    summary=json.loads((folder/"run.json").read_text())
    assert summary["minimum_sigma_m"] < .02
    assert summary["peak_requested_speed_rad_s"] > 1.5
    assert summary["tracking_rmse_mm"] < 2
    with (folder/"telemetry.csv").open() as f:
        y=np.array([float(row["target_y"]) for row in csv.DictReader(f)])
    assert y[0]-y.min()==pytest.approx(.05)
    assert y[0]==pytest.approx(y[-1])

def test_python_degraded_controls():
    import roboguard_py as rg
    c=rg.GuardrailConfig(6)
    assert (c.degraded_target_scale,c.degraded_rate_scale)==(.5,1.)
    c.degraded_target_scale,c.degraded_rate_scale=1.,.5
    c.validate()
    c.degraded_rate_scale=0.
    with pytest.raises(ValueError):
        c.validate()
