"""Run JSON-configured native trials, then reduce validated results against each task's Raw baseline."""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import csv
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
from tempfile import TemporaryDirectory

import yaml

from adapters.ur5e_mujoco.experiment import Ur5eExperiment
from .injectors import FaultConfig
from telemetry.fatigue_metrics import compare

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_MATRIX = ROOT/"configs/chaos_matrix/ur5e_sweep.yaml"
DEFAULT_BINARY = ROOT/"build-Release/adapters/ur5e_mujoco/ur5e_trial"
DEFAULT_OUTPUT = ROOT/"artifacts/stage3_ur5e"


def digest(path):
    h = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(2**20), b""):
            h.update(chunk)
    return h.hexdigest()


def encode(obj):
    return json.dumps(obj, sort_keys=True, ensure_ascii=False, allow_nan=False, indent=2)+"\n"


def write_json(path, obj):
    temp = path.with_name(path.name+".tmp")
    temp.write_text(encode(obj), encoding="utf-8")
    temp.replace(path)


def jobs_for(matrix_path, profile=Ur5eExperiment):
    cfg = yaml.safe_load(matrix_path.read_text())
    guard = yaml.safe_load((matrix_path.parent/cfg["guardrail"]).read_text())
    jobs = []
    for task, steps in cfg["tasks"].items():
        cases = dict(cfg["common"])
        specific = cfg["specific"].get(task,{})
        if cases.keys() & specific.keys():
            raise ValueError("duplicate common and task-specific condition")
        cases.update(specific)
        if cases.get("nominal") != {} or "raw" not in cfg["modes"]:
            raise ValueError("a zero-fault nominal Raw baseline is required for each task")
        for condition, params in cases.items():
            # Seed excludes mode so the three controllers see identical event draws.
            key = f"{cfg['seed']}/{task}/{condition}".encode()
            seed = int.from_bytes(hashlib.sha256(key).digest()[:4],"little")
            faults = getattr(profile,"faults",FaultConfig)(**params).normalized()
            for mode in cfg["modes"]:
                if not all(re.fullmatch(r"[a-zA-Z0-9_-]+",x) for x in (task,condition,mode)):
                    raise ValueError("unsafe trial identifier")
                jobs.append(dict(task=task, condition=condition, mode=mode, seed=seed, steps=steps,
                                 faults=faults, guardrail=guard, model_xml=cfg["model_xml"]))
    if len({trial_id(j) for j in jobs}) != len(jobs):
        raise ValueError("duplicate trial ids")
    return cfg, jobs


def trial_id(job):
    return f"{job['task']}--{job['condition']}--{job['mode']}"


def run_trial(args):
    job, binary, runs, build_key, profile = args
    folder = runs/trial_id(job)
    folder.mkdir(parents=True,exist_ok=True)
    files = ["trial.json","run.json","telemetry.csv",*profile.extra_files(job)]
    key = hashlib.sha256((build_key+encode(job)).encode()).hexdigest()
    manifest = folder/"complete.json"
    if manifest.is_file():
        try:
            m = json.loads(manifest.read_text())
            if (m["key"] == key and set(m["sha256"]) == set(files) and
                    all(digest(folder/name) == m["sha256"][name] for name in files)):
                return "verified_skip"
        except (OSError, KeyError, TypeError, ValueError):
            pass
    # Only the manifest commits a trial. Interrupted replacement is detected by its hashes.
    with TemporaryDirectory(dir=folder) as scratch:
        work = Path(scratch)
        write_json(work/"trial.json",job)
        subprocess.run([binary,work/"trial.json",work],check=True,cwd=work)
        summary = json.loads((work/"run.json").read_text())
        if any(summary[k] != job[k] for k in ("task","mode","seed","steps")):
            raise ValueError(f"mismatched trial: {folder}")
        for name in files:
            if name.endswith(".csv"):
                with (work/name).open("rb") as stream:
                    if sum(1 for _ in stream) != job["steps"]+1:
                        raise ValueError(f"truncated CSV: {folder/name}")
        profile.derive(work,job)
        hashes = {name:digest(work/name) for name in files}
        for name in files:
            (work/name).replace(folder/name)
        write_json(manifest,dict(key=key,sha256=hashes))
    return "executed"


def reduce_trial(args):
    job, runs, rules, profile = args
    folder = runs/trial_id(job)
    baseline = runs/(job["task"]+"--nominal--raw")/"telemetry.csv"
    report = compare(folder/"telemetry.csv", baseline, job["guardrail"]["tau_max"])
    machine = report["case"]["machine"]
    write_json(folder/"fatigue.json",report)
    row = dict(json.loads((folder/"run.json").read_text()),condition=job["condition"],trial=folder.name)
    for field in ("peak_abs_tau_Nm","rms_tau_Nm","max_abs_dtau_Nm_s","p99_abs_dtau_Nm_s","saturation_ms"):
        row[field] = machine[field]
    row.update(enabled_s=report["case"]["enabled_seconds"], D_rel_p3=machine["D_rel"]["3"],
               D_rel_p10_3=machine["D_rel"]["10/3"])
    row.update(profile.additional_metrics(folder,baseline.parent,job,write_json))
    row["label"],row["reason"] = profile.classify(row,rules)
    write_json(folder/"result.json",row)
    return row


def run(matrix_path, binary, output, workers, profile=Ur5eExperiment):
    cfg,jobs = jobs_for(matrix_path, profile)
    binary,output = binary.resolve(),output.resolve()
    runs = output/"runs"
    runs.mkdir(parents=True,exist_ok=True)
    with (output/".runner.lock").open("a") as lock:
        fcntl.flock(lock,fcntl.LOCK_EX)
        prov = profile.provenance(binary,cfg["model_xml"],digest)
        key = hashlib.sha256(encode(prov).encode()).hexdigest()
        with ProcessPoolExecutor(max_workers=workers) as pool:
            counts = Counter(pool.map(run_trial,[(j,binary,runs,key,profile) for j in jobs]))
            print(f"native trials: executed={counts['executed']} verified_skip={counts['verified_skip']}",flush=True)
            rows = list(pool.map(reduce_trial,[(j,runs,cfg["classifier"],profile) for j in jobs]))
        headers = list(dict.fromkeys(k for row in rows for k in row))
        temp = output/"summary.csv.tmp"
        with temp.open("w",newline="") as f:
            writer = csv.DictWriter(f,fieldnames=headers)
            writer.writeheader()
            writer.writerows(rows)
        temp.replace(output/"summary.csv")
        products = profile.finalize(rows,runs,output,cfg,write_json)
        write_json(output/"summary.json",dict(provenance=prov, matrix_sha256=digest(matrix_path),
                   classifier=cfg["classifier"],baseline="nominal raw, per task",results=rows,**products))
        print(f"runs={len(rows)} labels={dict(Counter(r['label'] for r in rows))}")
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile",choices=("ur5e","go2"),default="ur5e")
    parser.add_argument("--matrix",type=Path)
    parser.add_argument("--binary",type=Path)
    parser.add_argument("--output",type=Path)
    parser.add_argument("--workers",type=int,default=min(4,os.cpu_count() or 1))
    args = parser.parse_args()
    if args.profile == "go2":
        from adapters.go2_ros2.experiment import Go2Experiment
        run(args.matrix or ROOT/"configs/chaos_matrix/go2_sweep.yaml",
            args.binary or ROOT/"build-Release/go2_trial", args.output or ROOT/"artifacts/stage4_go2",
            args.workers,Go2Experiment)
    else:
        run(args.matrix or DEFAULT_MATRIX,args.binary or DEFAULT_BINARY,args.output or DEFAULT_OUTPUT,args.workers)


if __name__ == "__main__":
    main()
