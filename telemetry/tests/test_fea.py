import csv
import hashlib
import json
from pathlib import Path

import numpy as np
import pytest

from telemetry.export_fea_loads import export_loads


def test_signed_wrench_window_metadata_and_units(tmp_path):
    source = Path(__file__).parent/"fixtures"/"wrench.csv"
    folder = tmp_path/"out"
    meta = export_loads(source, folder, kind="wrench", frame="flange axes RHS",
                        reference_point="flange origin", start=.1, end=.3)
    with (folder/"loads.csv").open() as stream:
        rows = list(csv.reader(stream))
    assert rows[0] == ["t","Fx","Fy","Fz","Mx","My","Mz"]
    assert list(map(float,rows[1])) == [.1,-3,4,0,0,0,-2]
    assert len(rows) == 4
    assert json.loads((folder/"metadata.json").read_text()) == meta
    assert meta["loads_csv_sha256"] == hashlib.sha256((folder/"loads.csv").read_bytes()).hexdigest()
    assert meta["coordinate_frame"] == "flange axes RHS"
    assert meta["reference_point"] == "flange origin"
    assert meta["sampling_rate_Hz"] == pytest.approx(10)
    assert meta["sampled_window_s"] == [.1,.3]
    assert meta["channel_units"] == dict(t="s", Fx="N", Fy="N", Fz="N", Mx="N·m", My="N·m", Mz="N·m")
    peaks = meta["peak_by_absolute_value"]
    assert peaks["Fx"] == dict(time_s=.1,value=-3,absolute_value=3)
    assert peaks["force_norm_N"]["value"] == 5
    assert peaks["moment_norm_Nm"]["time_s"] == .2


def test_irregular_reaction_input_and_singleton_window(tmp_path):
    x = np.array([(1,2),(1.2,-5),(1.3,1)],dtype=[("t_now_s","f8"),("tau_reaction_0_Nm","f8")])
    file = tmp_path/"reaction.npy"
    np.save(file,x)
    opts = dict(kind="joint_reaction", frame="model joint axes", reference_point="joint 0")
    m = export_loads(file,tmp_path/"irregular",**opts)
    assert m["sampling_rate_Hz"] is None
    assert m["effective_sampling_rate_Hz"] == pytest.approx(2/.3)
    assert m["peak_by_absolute_value"]["tau_reaction_0_Nm"]["value"] == -5
    m = export_loads(file,tmp_path/"single",start=1.2,end=1.2,**opts)
    assert m["samples"] == 1 and m["effective_sampling_rate_Hz"] is None
    with pytest.raises(ValueError,match="no samples"):
        export_loads(file,tmp_path/"empty",start=2,**opts)
    with pytest.raises(ValueError,match="missing columns"):
        export_loads(file,tmp_path/"bad",kind="wrench",frame="instrument",reference_point="tip")


def test_bad_time_and_reference_point(tmp_path):
    source = tmp_path/"cmd.csv"
    source.write_text("t_now_s,tau_safe_0_Nm\n1,4\n1,5\n")
    opts = dict(kind="joint_command", frame="joint axis")
    with pytest.raises(ValueError,match="reference point"):
        export_loads(source,tmp_path/"bad",reference_point="",**opts)
    with pytest.raises(ValueError,match="increasing"):
        export_loads(source,tmp_path/"bad",reference_point="joint origin",**opts)
