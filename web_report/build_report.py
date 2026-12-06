"""Compile the measured RoboGuard artifacts into a relocatable, offline dashboard."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import re
import shutil
import sys
from tempfile import TemporaryDirectory

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from telemetry.rainflow import rainflow
from telemetry.fatigue_metrics import _segments

ART = ROOT / "artifacts"
STAGES = {"UR5e": ART / "stage3_ur5e", "Go2": ART / "stage4_go2"}
MODES = ("raw", "clamp_only", "roboguard")
CASES = (
    ("UR5e", "tilted_wipe", "combined"), ("UR5e", "tilted_wipe", "replay"),
    ("UR5e", "near_singular", "delay_60"), ("Go2", "trot", "burst_replay"),
    ("Go2", "trot", "delay_20"), ("Go2", "trot", "push_60_250ms"),
)
OPTIONAL_EVENTS = {"fall_s","early_termination_s","first_damping_s","first_estop_s",
                   "first_estop_flags","first_over_tilt_s","fall_window_applied_peak_Nm_s"}


def require(ok, message):
    if not ok:
        raise ValueError(message)


def finite_json(path):
    def invalid(value):
        raise ValueError(f"{path}: non-finite JSON literal {value}")
    return json.loads(path.read_text(), parse_constant=invalid)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


class Sources:
    def __init__(self):
        self.hashes = {}

    def use(self, path):
        relative = path.relative_to(ROOT).as_posix()
        if relative not in self.hashes:
            self.hashes[relative] = digest(path)
        return path

    def read(self, path):
        return finite_json(self.use(path))


def evidence(sources):
    base = ART / "stage_1"
    bench = {}
    for name in ("default", "total-absolute-power"):
        with sources.use(base / f"bench-{name}.csv").open() as stream:
            bench[name] = [{k: int(v) if k in ("dof","steps") else float(v) for k,v in row.items()}
                           for row in csv.DictReader(stream)]
    tests = {}
    for mode in ("Debug","Release"):
        log = sources.use(base / f"tests-{mode}.txt").read_text()
        count = re.search(r"steps=(\d+) dof=(\d+) new_calls=(\d+) malloc_family_calls=(\d+) eigen_malloc_allowed=(\d+)", log)
        acc = re.search(r"global_max_abs_error_Nm=(\S+) tolerance_Nm=(\S+)",log)
        sample = re.search(r"seed=(\d+) frames=(\d+)",log)
        require(count and acc and sample and "100% tests passed" in log, f"incomplete {mode} evidence")
        tests[mode] = dict(zip(("steps","dof","new","malloc","eigen"),map(int,count.groups())))
        tests[mode].update(error=float(acc[1]), tolerance=float(acc[2]), frames=int(sample[2]))
    ros = []
    for line in sources.use(STAGES["Go2"]/"ros-compare.txt").read_text().splitlines():
        name,*fields = line.split()
        row = {k:float(v) for k,v in (x.split("=") for x in fields)}
        row["transport"],row["case"] = name.split("/")
        if row["transport"] == "async":
            folder = STAGES["Go2"]/"ros"/row["transport"]/row["case"]
            topics = sources.use(folder/"bag-info.txt").read_text()
            recorded = {topic:int(count) for topic,count in re.findall(
                r"Topic: (/roboguard/[\w/]+).*?Count: (\d+)", topics)}
            require(recorded["/roboguard/state_legged"] == row["frames"]
                    and recorded["/roboguard/telemetry"] >= row["frames"], "rosbag count mismatch")
            row["bag_counts"] = recorded
        ros.append(row)
    synth = sources.read(ART/"stage_2/comparison.json")
    fixture = sources.use(ROOT/"telemetry/tests/test_rainflow.py").read_text()
    import ast
    history = ast.literal_eval(re.search(r"^HISTORY = (\[.*\])$",fixture,re.M)[1])
    cycles = list(rainflow(history))
    results = {mode:synth[key]["case"]["machine"] for mode,key in (("raw","raw_vs_low"),("roboguard","guard_vs_low"))}
    synthetic = {mode:{k:m[k] for k in ("max_abs_dtau_Nm_s","p99_abs_dtau_Nm_s","D_rel")} for mode,m in results.items()}
    testlog = sources.use(ART/"stage_2/pytest.txt").read_text()
    return dict(bench=bench, tests=tests, ros=ros, synthetic=synthetic,
                rainflow=dict(history=history, cycles=[(c.amplitude,c.mean,c.count) for c in cycles],
                              tests=int(re.search(r"(\d+) passed",testlog)[1])))


def read_matrix(sources, root):
    data = sources.read(root/"summary.json")
    rows = data["results"]
    with sources.use(root/"summary.csv").open() as f:
        flat = list(csv.DictReader(f))
    require(len(rows)==len(flat), "CSV/JSON size mismatch")
    groups = {}
    required = ("enabled_s","steps","label","reason","applied_max_abs_dtau_Nm_s","applied_p99_abs_dtau_Nm_s",
                "applied_D_rel_p3","applied_D_rel_p10_3","applied_saturation_ms")
    for row, other in zip(rows,flat):
        key = (row["task"],row["condition"])
        modes = groups.setdefault(key,{})
        require(row["mode"] not in modes and row["mode"] in MODES, f"duplicate/invalid mode {key}")
        modes[row["mode"]] = row["seed"]
        for field in required+("trial",):
            require(row[field] is not None and str(row[field])==other[field], f"CSV/JSON discrepancy: {field}")
        for k,v in list(row.items()):
            if v is None:
                require(k in OPTIONAL_EVENTS, f"{row['trial']}: unexpected null {k}")
                del row[k]  # An absent optional event has no occurrence time.
    for key,modes in groups.items():
        require(set(modes)==set(MODES) and len(set(modes.values()))==1, f"unpaired trial: {key}")
    return rows


def envelope(signal, buckets=140):
    """Chronological original sample indices and both extrema of each time bucket."""
    require(np.isfinite(signal).all() and signal.size>0, "invalid waveform")
    idx = {0,len(signal)-1}
    for chunk in np.array_split(np.arange(len(signal)),min(buckets,len(signal))):
        v = signal[chunk]
        idx.update((int(chunk[v.argmin()]),int(chunk[v.argmax()])))
    return [[i,float(signal[i])] for i in sorted(idx)]


def trace_case(sources, model, task, condition):
    modes, cycles = {}, {}
    common_time = None
    for mode in MODES:
        folder = STAGES[model]/"runs"/f"{task}--{condition}--{mode}"
        job = sources.read(folder/"trial.json")
        joints = job["guardrail"]["joints"]
        n = len(joints)
        path = sources.use(folder/"telemetry.csv")
        a = np.genfromtxt(path,delimiter=",",names=True,encoding="utf-8")
        t, dt = a["t_now_s"], a["dt_s"]
        require(len(a)==job["steps"] and np.all(dt>0) and np.allclose(np.diff(t),dt[1:],rtol=0,atol=1e-12),
                f"{folder}: incomplete time base")
        if common_time is None:
            common_time = t
        require(np.array_equal(common_time,t), "three modes must share timestamps")
        idx = np.flatnonzero(a["drive_enable"])
        segments = _segments(idx,t[idx],dt[idx])
        fatigue = sources.read(folder/"applied_fatigue.json")["case"]["joints"]
        result = {"torque":[],"slew":[],"age":envelope(a["plan_age_s"]*1000)}
        cycles[mode] = []
        for i in range(n):
            torque = a[f"tau_applied_{i}_Nm"]
            result["torque"].append(envelope(torque))
            result["slew"].append(envelope(np.diff(torque,prepend=0.)/dt))
            if mode!="clamp_only":
                active = torque[idx]
                events = [(c.amplitude,c.count) for segment in segments for c in rainflow(active[segment])]
                require(sum(w for _,w in events)==fatigue[i]["cycle_count"],f"rainflow counts: {folder} axis {i}")
                cycles[mode].append(events)
        if task=="tilted_wipe":
            w = np.genfromtxt(sources.use(folder/"wrench.csv"),delimiter=",",names=True)
            require(np.array_equal(t,w["t"]),"wrench time mismatch")
            result["force"] = envelope(w["Fz"])
        elif model=="Go2":
            result["tilt"] = envelope(np.rad2deg(a["tilt_rad"]))
        else:
            result["sigma"] = envelope(a["sigma_min_m"])
        modes[mode] = result
        if mode=="roboguard":
            state = a["state"].astype(int)
            starts = np.r_[0,np.flatnonzero(np.diff(state))+1]
            bands = [[float(t[i]),float(t[j]) if j<len(t) else float(t[-1]+dt[-1]),int(state[i])]
                     for i,j in zip(starts,np.r_[starts[1:],len(t)])]
    spectra = []
    for i in range(n):
        events = {m:cycles[m][i] for m in ("raw","roboguard")}
        peak = max((v for group in events.values() for v,_ in group),default=0.)
        edges = np.linspace(0,peak if peak>0 else 1.,13)
        counts = {}
        for m,group in events.items():
            counts[m] = np.histogram([a for a,_ in group],edges,weights=[w for _,w in group])[0].tolist()
        spectra.append(dict(edges=edges.tolist(),counts=counts))
    return dict(model=model,task=task,condition=condition,joints=joints,time=common_time.tolist(),
                dt=float(dt[0]),modes=modes,bands=bands,spectra=spectra)


def fea_loads(sources, dest):
    result = []
    for model,root in STAGES.items():
        folder = root/"fea_worst"
        for tag in (["probe"] if model=="UR5e" else ["FL","FR","RL","RR","actuator","command"]):
            path = folder if tag=="probe" else folder/tag
            meta = sources.read(path/"metadata.json")
            csvfile = sources.use(path/"loads.csv")
            require(digest(csvfile)==meta["loads_csv_sha256"],f"FEA hash mismatch {csvfile}")
            out = dest/"loads"/f"{model}-{tag}"
            out.mkdir(parents=True)
            shutil.copyfile(csvfile,out/"loads.csv")
            public = {k:v for k,v in meta.items() if k!="source"}
            source = Path(meta["source"])
            public["source"] = "artifacts/"+source.as_posix().split("/artifacts/")[-1] if "/artifacts/" in source.as_posix() else source.name
            (out/"metadata.json").write_text(json.dumps(public,ensure_ascii=False,indent=2,allow_nan=False)+"\n")
            result.append(dict(model=model,tag=tag,url=out.relative_to(dest).as_posix(),**public))
    return result


def build(dest):
    sources = Sources()
    data = evidence(sources)
    data["matrix"] = {model:read_matrix(sources,p) for model,p in STAGES.items()}
    data["cases"] = [trace_case(sources,*case) for case in CASES]
    data["fea"] = fea_loads(sources,dest)
    data["sources"] = sources.hashes
    raw = json.dumps(data,allow_nan=False,ensure_ascii=False,separators=(",",":"))
    require(not re.search(r'(?<=[,:\[])null(?=[,}\]])',raw), "unexpected report null")
    (dest/"data.json").write_text(raw,encoding="utf-8")
    # A local classic script avoids file:// Fetch and ES-module origin restrictions.
    (dest/"snapshot.js").write_text("window.RG_DATA="+raw+";\n",encoding="utf-8")
    for file in (ROOT/"web_report/template").iterdir():
        if not file.name.startswith(".") and file.is_file():
            shutil.copyfile(file,dest/file.name)
    print(f"report: {sum(map(len,data['matrix'].values()))} trials, {len(CASES)} waveforms, "
          f"{len(data['fea'])} FEA exports, {len(sources.hashes)} source hashes")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,default=ROOT/"web_report/dist")
    dest = parser.parse_args().output.resolve()
    dest.parent.mkdir(parents=True,exist_ok=True)
    with TemporaryDirectory(dir=dest.parent) as scratch:
        stage = Path(scratch)/"site"
        stage.mkdir()
        build(stage)
        # Keep unrelated files at an explicitly selected destination untouched.
        shutil.copytree(stage,dest,dirs_exist_ok=True)


if __name__=="__main__":
    main()
