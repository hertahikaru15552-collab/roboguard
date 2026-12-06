import json

import numpy as np
import pytest

from telemetry.fatigue_metrics import compare
from telemetry.synthetic_impact import run


def test_stage1_end_to_end(tmp_path):
    result = run(tmp_path)
    assert result == json.loads((tmp_path/"comparison.json").read_text())
    comparison = result["guard_vs_raw"]
    out, raw = comparison["case"], comparison["baseline"]
    assert out["enabled_frames"] == raw["enabled_frames"] == 2000
    assert out["enabled_seconds"] == pytest.approx(2)
    # Prove identical requests/clock/enable schedule and actual changes to output.
    g, r = [np.load(tmp_path/name) for name in ("guarded.npy","raw.npy")]
    for key in ("drive_enable","t_now_s","dt_s"):
        np.testing.assert_array_equal(g[key],r[key])
    for i, rate_limit in enumerate((300,240)):
        measured = out["joints"][i]
        baseline = raw["joints"][i]
        np.testing.assert_array_equal(g[f"tau_raw_{i}_Nm"],r[f"tau_safe_{i}_Nm"])
        assert not np.array_equal(g[f"tau_safe_{i}_Nm"],r[f"tau_safe_{i}_Nm"])
        assert measured["max_abs_dtau_Nm_s"] == pytest.approx(rate_limit)
        assert measured["p99_abs_dtau_Nm_s"] < .1 * baseline["p99_abs_dtau_Nm_s"]
        assert measured["max_abs_dtau_Nm_s"] < .1 * baseline["max_abs_dtau_Nm_s"]
        for key in ("3","10/3"):
            assert result["raw_vs_low"]["case"]["joints"][i]["D_rel"][key] > 1
            assert 0 < measured["D_rel"][key] < .1
    for key in ("3","10/3"):
        assert 0 < out["machine"]["D_rel"][key] < .1
    alternate = compare(tmp_path/"guarded.npy",tmp_path/"raw.npy",[40,40])
    assert alternate["case"]["joints"] == out["joints"]
    assert alternate["case"]["machine"] == out["machine"]
    fea = json.loads((tmp_path/"fea_joint"/"metadata.json").read_text())
    assert fea["load_kind"] == "joint_command" and fea["samples"] == 61
    assert fea["sampling_rate_Hz"] == pytest.approx(1000)
