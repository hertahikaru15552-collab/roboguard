"""Audit the offline bundle against the original matrix, waveform and FEA files."""
import argparse
from html.parser import HTMLParser
import json
import math
from pathlib import Path
import re
from urllib.parse import urlsplit

import numpy as np

from build_report import ROOT, CASES, MODES, STAGES, digest, require


def strict_json(path):
    obj = json.loads(path.read_text(encoding="utf-8"))

    def visit(x):
        if isinstance(x, dict):
            for v in x.values():
                visit(v)
        elif isinstance(x, list):
            for v in x:
                visit(v)
        elif x is None or isinstance(x, float) and not math.isfinite(x):
            raise ValueError(f"invalid value in {path}")
    visit(obj)
    return obj


class Assets(HTMLParser):
    def __init__(self, dist):
        super().__init__()
        self.dist = dist

    def handle_starttag(self, tag, attrs):
        for key, url in attrs:
            if key not in ("src", "href"):
                continue
            target = urlsplit(url)
            require(not (target.scheme or target.netloc or url.startswith("/")), f"non-relative URL {url}")
            if target.path:
                path = (self.dist/target.path).resolve()
                require(path.is_relative_to(self.dist) and path.is_file(), f"missing asset {url}")


def check_points(pairs, samples, name):
    ids = np.array([i for i, _ in pairs])
    vals = np.array([v for _, v in pairs])
    require(ids[0] == 0 and ids[-1] == len(samples)-1 and np.all(np.diff(ids)>0), name)
    require(np.array_equal(vals, samples[ids]), f"{name}: modified samples")
    require(vals.max() == samples.max() and vals.min() == samples.min(), f"{name}: peak lost")


def check_case(case):
    t = np.asarray(case["time"])
    model,task,condition = (case[k] for k in ("model","task","condition"))
    for mode in MODES:
        path = STAGES[model]/"runs"/f"{task}--{condition}--{mode}"
        channels = case["modes"][mode]
        table = np.genfromtxt(path/"telemetry.csv",delimiter=",",names=True)
        require(np.array_equal(table["t_now_s"], t), f"{path}: timestamps")
        check_points(channels["age"], table["plan_age_s"]*1000, "age")
        for i in range(len(case["joints"])):
            torque = table[f"tau_applied_{i}_Nm"]
            check_points(channels["torque"][i], torque, "torque")
            check_points(channels["slew"][i], np.diff(torque,prepend=0)/table["dt_s"], "slew")
        if "force" in channels:
            wrench = np.genfromtxt(path/"wrench.csv",delimiter=",",names=True)
            check_points(channels["force"], wrench["Fz"], "force")
        if "tilt" in channels:
            check_points(channels["tilt"], np.rad2deg(table["tilt_rad"]), "tilt")
        if "sigma" in channels:
            check_points(channels["sigma"], table["sigma_min_m"], "sigma")
        if mode == "roboguard":
            left = t[0]
            for a, b, state in case["bands"]:
                span = (t>=a) & (t<b)
                require(left == a and span.any() and np.all(table["state"][span]==state), "FSM interval")
                left = b
            require(left == t[-1]+table["dt_s"][-1], "FSM coverage")
        if mode != "clamp_only":
            joints = json.loads((path/"applied_fatigue.json").read_text())["case"]["joints"]
            for bins, result in zip(case["spectra"],joints,strict=True):
                require(sum(bins["counts"][mode]) == result["cycle_count"], "weighted rainflow count")


def check(dist):
    data = strict_json(dist/"data.json")
    raw = (dist/"data.json").read_bytes()
    require((dist/"snapshot.js").read_bytes() == b"window.RG_DATA="+raw+b";\n", "snapshot drift")
    assets = Assets(dist)
    assets.feed((dist/"index.html").read_text())
    for path in dist.iterdir():
        if path.suffix not in (".html", ".js", ".css", ".svg") or path.name=="snapshot.js":
            continue
        code = path.read_text().replace("http://www.w3.org/2000/svg","")
        require(not re.search(r"""(?:https?:)?//[A-Za-z0-9]""", code), f"external reference: {path.name}")
        if path.suffix==".css":
            require("@import" not in code, f"external stylesheet: {path.name}")
            for url in re.findall(r"url\(([^)]+)\)",code):
                resource = (dist/url.strip("'\"")).resolve()
                require(resource.is_relative_to(dist) and resource.is_file(), f"missing CSS asset {url}")
    for name, sha in data["sources"].items():
        require(digest(ROOT/name)==sha, f"source hash mismatch: {name}")
    for model, rows in data["matrix"].items():
        original = json.loads((STAGES[model]/"summary.json").read_text())["results"]
        require(rows==[{k:v for k,v in r.items() if v is not None} for r in original], f"{model} matrix")
    require([(c["model"],c["task"],c["condition"]) for c in data["cases"]]==list(CASES), "case selection")
    for case in data["cases"]:
        check_case(case)
    for fea in data["fea"]:
        folder = dist/fea["url"]
        meta = strict_json(folder/"metadata.json")
        require(meta.keys() == fea.keys()-{"url","model","tag"}
                and all(fea[k]==v for k,v in meta.items()), "metadata mismatch")
        require(digest(folder/"loads.csv")==meta["loads_csv_sha256"], f"FEA digest: {folder}")
    trials = sum(len(r) for r in data["matrix"].values())
    print(f"integrity: {trials} complete rows, {len(data['cases'])*len(MODES)} traces with original peaks/FSM, "
          f"{len(data['fea'])} FEA checksums; finite JSON, identical offline snapshot, local assets OK")


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dist",type=Path,default=ROOT/"web_report/dist")
    check(parser.parse_args().dist.resolve())
