"""Priority-ordered, explainable classification; thresholds are experiment settings."""


def classify(row, rules):
    reasons = []
    if row["estop_frames"]:
        reasons.append(("FAIL_ESTOP", "ESTOP observed"))
    if row["hard_limit_frames"]:
        reasons.append(("FAIL_LIMIT_HIT", "true joint position outside configured hard interval"))
    if (row["task"] == "near_singular" and row["minimum_sigma_m"] < rules["singular_sigma_m"]
        and (row["peak_speed_rad_s"] > rules["excessive_speed_rad_s"]
             or row["tracking_rmse_mm"] > rules["singular_rmse_mm"])):
        reasons.append(("FAIL_SINGULARITY", "low scaled sigma with excessive speed or tracking RMSE"))
    if row["task"] == "tilted_wipe" and row["contact_rate"] < rules["contact_min"]:
        reasons.append(("FAIL_CONTACT_LOSS", "wiping contact duty below threshold"))
    if row["max_abs_dtau_Nm_s"] > rules["torque_spike_Nm_s"]:
        reasons.append(("FAIL_TORQUE_SPIKE", "enabled command slew exceeds spike threshold"))
    if not reasons and (row["degraded_frames"] or row["damping_frames"]):
        reasons.append(("DEGRADED_SAFE", "protective mode observed; no failure threshold crossed"))
    if not reasons:
        reasons.append(("PASS", "no configured failure or degradation criterion"))
    return reasons[0][0], " | ".join(reason for _,reason in reasons)
