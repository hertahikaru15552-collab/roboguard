"""Check recorded CDR messages against the SIL subscriber logs; source the Humble overlay first."""
import csv
from pathlib import Path
import sqlite3

from rclpy.serialization import deserialize_message
from roboguard_go2_node.msg import RobotState, RawPlan, ProtectedCommand, Telemetry

from chaos.runner import ROOT


def messages(db, topic, msgtype):
    query = ("SELECT m.data FROM messages m JOIN topics t ON t.id=m.topic_id "
             "WHERE t.name=? ORDER BY m.id")
    decoded=(deserialize_message(payload, msgtype) for payload, in db.execute(query, ("/roboguard/"+topic,)))
    # DDS bag receive times may jump with the WSL wall clock. Join on the protocol sequence.
    if msgtype is RawPlan:
        return sorted(decoded,key=lambda m:m.delivery_id)
    if msgtype is RobotState:
        return sorted(decoded,key=lambda m:m.sequence)
    return sorted(decoded,key=lambda m:(m.state_sequence,m.stamp))


def verify(folder):
    dest=Path((folder/"bag_path.txt").read_text().strip())
    with (folder/"dds_samples.csv").open() as f:
        received=list(csv.DictReader(f))
    with (folder/"telemetry.csv").open() as f:
        plant=list(csv.DictReader(f))
    with sqlite3.connect(f"file:{next(dest.glob('*.db3'))}?mode=ro",uri=True) as db:
        for m,row in zip(messages(db,"state_legged",RobotState),plant,strict=True):
            assert m.sequence==round(float(row["t_now_s"])*1000)
            assert m.stamp==float(row["t_now_s"]) and m.tilt_rad==float(row["tilt_rad"])
            assert list(m.q)==[float(row[f"q_{i}_rad"]) for i in range(12)]
            assert list(m.dq)==[float(row[f"dq_{i}_rad_s"]) for i in range(12)]
        sent=[w for w in received if w["plan_sent"]=="1"]
        for m,w in zip(messages(db,"raw_control_legged",RawPlan),sent,strict=True):
            assert m.delivery_id==int(w["state_sequence"])
            assert m.sequence==int(w["issued_seq"]) and m.stamp==float(w["plan_stamp"])
        controls=list(messages(db,"control_signal_legged",ProtectedCommand))
        telemetry=list(messages(db,"telemetry",Telemetry))
        for ctl,t,w in zip(controls[:len(received)],telemetry[:len(received)],received,strict=True):
            assert ctl.state_sequence==t.state_sequence==int(w["state_sequence"])
            assert ctl.stamp==t.stamp==float(w["stamp"])
            assert list(ctl.tau)==[float(w[f"tau_{i}_Nm"]) for i in range(12)]
            assert t.fsm_state==int(w["fsm_state"]) and t.fault_flags==int(w["fault_flags"])
            assert t.latched_flags==int(w["latched_flags"]) and t.accepted_seq==int(w["accepted_seq"])
            assert t.plan_age_ms==float(w["plan_age_ms"]) and t.solve_us==float(w["solve_us"])
            assert t.drive_enable==ctl.drive_enable==bool(int(w["drive_enable"]))
        trailing=telemetry[len(received):]
        assert len(controls)==len(telemetry)
        for ctl,t in zip(controls[len(received):],trailing,strict=True):
            assert t.fsm_state==5 and t.fault_flags & (1<<13) and not ctl.drive_enable
            assert not any(ctl.tau)
    print(f"{folder.name} states={len(plant)} raw_plans={len(sent)} verified_controls={len(received)} "
          f"verified_telemetry={len(received)} post_trial_feedback_timeout={len(trailing)}")


if __name__=="__main__":
    for case in ("nominal","delay_8","burst_replay"):
        verify(ROOT/"artifacts/stage4_go2/ros/async"/case)
