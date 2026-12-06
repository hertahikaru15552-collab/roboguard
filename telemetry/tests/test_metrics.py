import csv
import json

import numpy as np
import pytest

from telemetry.fatigue_metrics import compare, EXPONENTS

HEADER = ["t_now_s", "dt_s", "drive_enable", "tau_safe_0_Nm", "tau_safe_1_Nm",
          "dtau_dt_0_Nm_s", "dtau_dt_1_Nm_s"]


def write_csv(file, rows):
    with file.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(HEADER)
        writer.writerows(rows)
    return file


def test_hand_calculation_nonuniform_clock_and_drive_interruption(tmp_path):
    rows = [
        (0,.1,False,900,900,900,900), (.1,.1,True,0,3,0,30),
        (.3,.2,True,4,-3,20,-30), (.4,.1,False,900,900,900,900),
        (.5,.1,True,-4,0,-40,0), (.7,.2,True,-4,3,0,15),
    ]
    case = write_csv(tmp_path/"case.csv", rows)
    base = write_csv(tmp_path/"base.csv", [(*row[:3], *(x/2 for x in row[3:])) for row in rows])
    out = compare(case, base, [4,3])["case"]
    a,b = out["joints"]
    m = out["machine"]
    assert out["enabled_frames"] == 4 and out["enabled_segments"] == 2
    assert out["enabled_seconds"] == pytest.approx(.6)
    assert (a["peak_abs_tau_Nm"], b["peak_abs_tau_Nm"]) == (4,3)
    assert a["rms_tau_Nm"] == pytest.approx(np.sqrt(8/.6))
    assert m["rms_tau_Nm"] == pytest.approx(np.sqrt(12.5/1.2))
    assert [a["saturation_ms"],b["saturation_ms"],m["saturation_ms"]] == pytest.approx([500,500,600])
    assert m["max_abs_dtau_Nm_s"] == 40
    # Linear percentile of sorted [0,0,0,15,20,30,30,40], index 6.93.
    assert m["p99_abs_dtau_Nm_s"] == pytest.approx(39.3)
    for key, p in EXPONENTS.items():
        assert a["damage_sum"][key] == pytest.approx(.5*2**p)
        assert b["damage_sum"][key] == pytest.approx(.5*(3**p+1.5**p))
        assert m["damage_sum"][key] == pytest.approx(a["damage_sum"][key]+b["damage_sum"][key])
        assert m["D_rel"][key] == pytest.approx(2**p)


def test_gap_breaks_rainflow_and_zero_denominator_is_null(tmp_path):
    file = write_csv(tmp_path/"gap.csv", [(0,.001,1,2,3,0,0),(.02,.001,1,-2,-3,0,0)])
    result = compare(file,file,[10,10])
    assert result["case"]["enabled_segments"] == 2
    assert result["case"]["machine"]["cycle_count"] == 0
    assert result["case"]["machine"]["D_rel"] == {"3":None, "10/3":None}
    json.dumps(result, allow_nan=False)


def test_machine_ratio_uses_sums_not_mean_of_ratios(tmp_path):
    base = write_csv(tmp_path/"base.csv", [(0,1,1,0,0,0,0),(1,1,1,2,4,2,4)])
    case = write_csv(tmp_path/"case.csv", [(0,1,1,0,0,0,0),(1,1,1,4,4,4,4)])
    result = compare(case, base, [10,10])["case"]
    assert result["joints"][0]["D_rel"]["3"] == 8
    assert result["joints"][1]["D_rel"]["3"] == 1
    assert result["machine"]["D_rel"]["3"] == pytest.approx(16/9)


def test_empty_enabled_history_and_disabled_invalid_samples(tmp_path):
    file = write_csv(tmp_path/"off.csv", [(float("nan"),0,False,"nan",3,0,"inf")])
    out = compare(file,file,[4,4])["case"]
    assert out["machine"]["rms_tau_Nm"] is None
    assert out["machine"]["saturation_ms"] == 0
    assert out["enabled_seconds"] == 0
    assert out["machine"]["D_rel"]["3"] is None


@pytest.mark.parametrize("row,limits,error", [
    ((0,1,"invalid",0,0,0,0),[4,4],"drive_enable"),
    ((0,0,True,0,0,0,0),[4,4],"positive dt"),
    ((0,1,True,"nan",0,0,0),[4,4],"finite"),
    ((0,1,True,0,0,0,0),[4],"axes"),
    ((0,1,True,0,0,0,0),[4,0],"limits"),
])
def test_bad_data(tmp_path,row,limits,error):
    f = write_csv(tmp_path/"bad.csv",[row])
    with pytest.raises(ValueError, match=error):
        compare(f,f,limits)
