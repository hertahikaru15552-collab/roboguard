"""Independent native replays, source-window checks and comparison of observed ROS input/output."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import csv
import hashlib
import json
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

import numpy as np

from adapters.go2_ros2.experiment import FEET
from chaos.runner import ROOT


def check_go2(args):
    folder,binary=args
    # Compare the entire native telemetry as strings. Physical histories never use a wall clock.
    with TemporaryDirectory() as tmp:
        work=Path(tmp)
        subprocess.run([binary,folder/"trial.json",work],check=True)
        if (folder/"run.json").read_bytes()!=(work/"run.json").read_bytes():
            raise ValueError(f"{folder}: native aggregate mismatch")
        with (folder/"telemetry.csv").open() as a,(work/"telemetry.csv").open() as b:
            x,y=csv.reader(a),csv.reader(b)
            header=next(x)
            if next(y)!=header:
                raise ValueError("telemetry schema differs")
            c=header.index("solve_us")
            frames=0
            for frames,(u,v) in enumerate(zip(x,y,strict=True),1):
                del u[c],v[c]
                if u!=v:
                    raise ValueError(f"mismatch at {folder.name} frame {frames}")
        peaks=[]
        for foot in FEET:
            filename=f"{foot}_wrench.csv"
            if (folder/filename).read_bytes()!=(work/filename).read_bytes():
                raise ValueError(f"{folder.name} foot {foot} differs")
            data=np.loadtxt(work/filename,delimiter=",",skiprows=1)
            rates=np.linalg.norm(np.diff(data[:,1:4],axis=0,prepend=np.zeros((1,3))),axis=1)/.001
            k=int(rates.argmax())
            peaks.append((rates[k], folder.name, foot, data[k,0]))
        return frames,max(peaks)


def verify_matrix(root,binary,workers):
    summary=json.loads((root/"summary.json").read_text())
    rows=summary["results"]
    with ProcessPoolExecutor(max_workers=workers) as pool:
        result=list(pool.map(check_go2,[(root/"runs"/r["trial"],binary) for r in rows]))
    peak,case,foot,t=max(x[1] for x in result)
    meta=summary["fea"]
    assert (case,foot,t)==(meta["trial"],meta["foot"],meta["time_s"])
    np.testing.assert_allclose(peak,meta["peak_N_s"],rtol=1e-13)
    print(f"native_replays={len(rows)} identical_frames={sum(n for n,_ in result)} "
          f"identical_foot_wrenches={4*len(rows)} excluded=solve_us")
    for name,product in meta["products"].items():
        dest=root/"fea_worst"/name/"loads.csv"
        digest=hashlib.sha256(dest.read_bytes()).hexdigest()
        assert digest==product["loads_csv_sha256"]
        with Path(product["source"]).open() as a,dest.open() as b:
            source=csv.DictReader(a)
            exported=csv.DictReader(b)
            lo,hi=product["sampled_window_s"]
            key="t" if "t" in source.fieldnames else "t_now_s"
            selected=[r for r in source if lo<=float(r[key])<=hi]
            assert len(selected)==product["samples"]
            for u,v in zip(selected,exported,strict=True):
                for col,value in v.items():
                    assert float(value)==float(u[key if col=="t" else col])
        print(f"FEA {name} samples={len(selected)} sha256={digest}")


def verify_ros(root):
    import roboguard_py as rg
    for folder in sorted((root/"ros").glob("*/*/dds_samples.csv")):
        folder=folder.parent
        condition=folder.name
        native=root/"runs"/f"trot--{condition}--roboguard"
        job=json.loads((native/"trial.json").read_text())
        c=rg.GuardrailConfig(12)
        for key,value in job["guardrail"].items():
            if key=="joints":
                c.joint_names=value
                continue
            if isinstance(value,list):
                getattr(c,key)[:12]=value
            else:
                setattr(c,key,value)
        pipe=rg.GuardrailPipeline(c)
        error=0.
        nominal_tau_error=0.
        physical_matches=0
        states_equal=0
        delivery_diffs=0
        age_error=0.
        latencies=[]
        with (folder/"dds_samples.csv").open() as wire,(folder/"telemetry.csv").open() as plant, (native/"telemetry.csv").open() as off:
            for k,(w,s,n) in enumerate(zip(csv.DictReader(wire),csv.DictReader(plant),csv.DictReader(off),strict=True)):
                frame=rg.GuardrailInput()
                frame.t_now=float(s["t_now_s"])
                frame.dt=float(s["dt_s"])
                frame.enable=k>0
                frame.tilt=float(s["tilt_rad"])
                frame.has_tilt=True
                frame.q[:12]=[float(s[f"q_{i}_rad"]) for i in range(12)]
                frame.dq[:12]=[float(s[f"dq_{i}_rad_s"]) for i in range(12)]
                frame.has_command=bool(int(w["rx_plan"]))
                frame.seq_id=int(w["rx_seq"])
                frame.t_issue=float(w["rx_stamp"])
                frame.tau_cmd[:12]=[float(w[f"rx_tau_{i}_Nm"]) for i in range(12)]
                out=pipe.step(frame)
                pipe.drain_telemetry()
                assert (int(out.state),out.fault_flags,out.latched_flags,out.accepted_seq,int(out.drive_enable))==tuple(
                    int(w[name]) for name in ("fsm_state","fault_flags","latched_flags","accepted_seq","drive_enable"))
                assert k==int(w["state_sequence"]) and frame.t_now==float(w["stamp"])
                age_error=max(age_error,abs(out.plan_age*1000.-float(w["plan_age_ms"])))
                error=max(error,float(np.max(abs(np.asarray(out.tau_safe[:12])-[float(w[f"tau_{i}_Nm"]) for i in range(12)]))))
                states_equal+=int(s["state"]==n["state"])
                physical_matches+=int(all(s[key]==n[key] for key in s if key not in ("plan_age_s","solve_us")))
                nominal_tau_error=max(nominal_tau_error,max(abs(float(w[f"tau_{i}_Nm"])-float(n[f"tau_safe_{i}_Nm"])) for i in range(12)))
                received=int(w["rx_seq"]) if frame.has_command else -1
                delivery_diffs+=int(received!=int(n["received_seq"]))
                latencies.append(int(w["recv_steady_ns"]))
        assert len(latencies)==job["steps"] and error<1e-10 and age_error<1e-9
        stats=json.loads((folder/"run.json").read_text())
        normal=json.loads((native/"run.json").read_text())
        if delivery_diffs==0:
            assert nominal_tau_error==0. and physical_matches==len(latencies)
        if folder.parent.name=="ordered":
            assert stats==normal and delivery_diffs==0
        assert (stats["fall_s"] is None)==(normal["fall_s"] is None)
        assert bool(stats["damping_frames"])==bool(normal["damping_frames"])
        assert bool(stats["degraded_frames"])==bool(normal["degraded_frames"])
        print(f"{folder.parent.name}/{condition} frames={len(latencies)} offline_fsm_match={states_equal} "
              f"physical_matches={physical_matches} deterministic_tau_delta={nominal_tau_error:g} "
              f"delivery_diffs={delivery_diffs} observed_input_max_tau_error={error:g} age_error_ms={age_error:g} "
              f"vx_rmse={stats['velocity_rmse_m_s']:.4f} "
              f"receiver_P99_ms={np.percentile(np.diff(latencies),99)/1e6:.3f}")


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ros",action="store_true")
    parser.add_argument("--output",type=Path,default=ROOT/"artifacts/stage4_go2")
    parser.add_argument("--binary",type=Path,default=ROOT/"build-Release/go2_trial")
    parser.add_argument("--workers",type=int,default=5)
    args=parser.parse_args()
    if args.ros:
        if len(list((args.output/"ros").glob("*/*/dds_samples.csv")))!=6:
            raise ValueError("expected six independent ROS integrations")
        verify_ros(args.output)
    else:
        verify_matrix(args.output.resolve(),args.binary.resolve(),args.workers)


if __name__=="__main__":
    main()
