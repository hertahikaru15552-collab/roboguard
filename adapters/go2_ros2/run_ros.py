"""Launch six isolated Humble SIL closures. Source ROS and the colcon install before running."""
from pathlib import Path
import os
import signal
import subprocess
from tempfile import mkdtemp
import time

from chaos.runner import ROOT


def launch(cmd, log, env):
    with log.open("w") as f:
        return subprocess.Popen(cmd, stdout=f, stderr=subprocess.STDOUT, env=env, start_new_session=True)


def stop(process):
    if process is None or process.poll() is not None:
        return
    os.killpg(process.pid,signal.SIGINT)
    try:
        process.wait(timeout=8)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid,signal.SIGTERM)
        process.wait(timeout=5)


def main():
    out=ROOT/"artifacts/stage4_go2"
    prefix=Path(subprocess.check_output(["ros2","pkg","prefix","roboguard_go2_node"],text=True).strip())
    bins=prefix/"lib/roboguard_go2_node"
    topics=["/roboguard/"+s for s in ("state_legged","raw_control_legged","control_signal_legged","telemetry")]
    for i,style in enumerate(("ordered","async")):
        for j,case in enumerate(("nominal","delay_8","burst_replay")):
            folder=out/"ros"/style/case
            folder.mkdir(parents=True,exist_ok=True)
            env=dict(os.environ,ROS_DOMAIN_ID=str(61+3*i+j),ROS_LOCALHOST_ONLY="1",ROS_LOG_DIR=str(folder/"roslog"))
            bag=None
            trial=out/"runs"/f"trot--{case}--roboguard"/"trial.json"
            guard=launch([bins/"guard_node","--ros-args","-p",f"sil_ack:={'true' if i==0 else 'false'}"],
                         folder/"node.log",env)
            try:
                if style=="async":
                    dest=Path(mkdtemp(prefix="record-",dir=folder))/"topics"
                    bag=launch(["ros2","bag","record","--include-unpublished-topics","-p","20","-o",dest,*topics],
                               folder/"record.log",env)
                graph=subprocess.check_output(["ros2","topic","list","--no-daemon","--spin-time","1.2","-t"],
                                              env=env,text=True,timeout=15)
                (folder/"topics.txt").write_text(graph)
                if not all(t+" [" in graph for t in topics):
                    raise RuntimeError(f"incomplete graph in {folder}")
                args=[bins/"sil_plant",trial,folder]
                if style=="async":
                    args.append("--async")
                with (folder/"plant.log").open("w") as log:
                    subprocess.run(args,env=env,stdout=log,stderr=subprocess.STDOUT,timeout=90,check=True)
            finally:
                stop(guard)
                stop(bag)
            if style=="async":
                info=subprocess.check_output(["ros2","bag","info",dest],env=env,text=True)
                (folder/"bag-info.txt").write_text(info)
                (folder/"bag_path.txt").write_text(str(dest)+"\n")
            print(f"ROS Humble {style}/{case} completed",flush=True)


if __name__=="__main__":
    main()
