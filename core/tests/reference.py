"""Independent primal objective derivatives + SciPy Brent roots; fixed seed in SI units."""
import csv
import sys
import tempfile
from pathlib import Path

import numpy as np
from scipy.optimize import brentq

sys.path.insert(0, str(Path(sys.argv[1]).resolve()))
import roboguard_py as rg


def oracle(q, v, u, prev, dt, params, mode, row, limit, group_weight):
    cap, rate, speed, power, weight, penalty = params
    lo = np.maximum(-cap, prev - dt * rate)
    hi = np.minimum(cap, prev + dt * rate)
    # Signed rows are in their native units. Inputs use hard/soft positions ±2/±1.5.
    position_sign = np.where(abs(q) >= 1.5, np.sign(q), 0)
    position_room = cap * np.clip((2 - abs(q)) / 0.5, 0, 1)
    speed_sign = np.where(abs(v) >= speed, np.sign(v), 0)
    slopes = np.stack([position_sign, speed_sign, v], axis=1)
    bounds = np.stack([position_room, np.zeros(len(q)), power], axis=1)
    # Evaluate the gradient itself; do not enumerate breakpoints or active sets.
    def solve(multiplier):
        x = np.empty(len(q))
        for i, (a, b) in enumerate(zip(slopes, bounds)):
            def smooth(t):
                slack = np.maximum(0, a*t-b)
                return weight[i]*(t-u[i]) + penalty*np.dot(a,slack)
            left, right = lo[i], hi[i]
            linear = multiplier*row[i] if mode == 1 else 0.0
            if mode == 2:
                radius = multiplier*abs(v[i])
                if smooth(0) > radius:
                    linear = -radius
                elif smooth(0) < -radius:
                    linear = radius
                else:
                    x[i] = np.clip(0, left, right)
                    continue
            def derivative(t):
                return smooth(t) + linear
            if derivative(left) >= 0:
                x[i] = left
            elif derivative(right) <= 0:
                x[i] = right
            else:
                x[i] = brentq(derivative, left, right, xtol=2e-14, rtol=1e-15)
        return x

    def excess(x):
        total = np.dot(row,x) if mode == 1 else np.sum(np.abs(v*x))
        return total-limit

    x = solve(0)
    if mode and excess(x) > 0:
        def dual_residual(mu):
            return mu/group_weight-excess(solve(mu))
        mu = brentq(dual_residual, 0, 2*group_weight*excess(x), xtol=2e-13, rtol=1e-15)
        x = solve(mu)
    return x


def check_binding():
    c = rg.GuardrailConfig(2)
    c.joint_names = ["left", "right"]
    p = rg.GuardrailPipeline(c)
    frame = rg.GuardrailInput()
    frame.dt = c.nominal_dt
    frame.has_command = frame.enable = True
    frame.tau_cmd[:2] = [4, -4]
    p.step(frame)
    frame.t_now = frame.t_issue = frame.dt
    frame.seq_id = 2**60 + 1
    o = p.step(frame)
    assert o.state == rg.FsmState.ACTIVE and o.tau_safe[:2] == [1,-1]
    history = p.drain_telemetry()
    assert len(history)==2 and history[1].output.accepted_seq==frame.seq_id
    assert history[1].output.tau_safe == o.tau_safe and not p.drain_telemetry()
    with tempfile.TemporaryDirectory() as tmp:
        csv_path, bin_path = Path(tmp)/"frames.csv", Path(tmp)/"frames.npy"
        rg.export_telemetry(csv_path,history,2)
        rg.export_telemetry(bin_path,history,2)
        with csv_path.open() as stream:
            rows = list(csv.DictReader(stream))
        binary = np.load(bin_path,allow_pickle=False)
        assert len(rows) == len(binary) == 2
        assert int(rows[1]["accepted_seq"]) == int(binary[1]["accepted_seq"]) == frame.seq_id
        assert float(rows[1]["tau_safe_1_Nm"]) == binary[1]["tau_safe_1_Nm"] == -1


def main():
    check_binding()
    seed = 314159
    rng = np.random.default_rng(seed)
    worst = np.zeros(4)
    modes = [rg.Coupling.OFF, rg.Coupling.LINEAR, rg.Coupling.TOTAL_ABS_POWER]
    axis_count = 0
    for k in range(2000):
        case = k % 4
        n = [12,29,32][k//100 % 3] if k % 100 == 0 else int(rng.integers(1,7))
        c = rg.GuardrailConfig(n)
        cap = rng.uniform(5,50,n)
        rate = rng.uniform(50,1500,n)
        speed = rng.uniform(2,8,n)
        power = rng.uniform(2,40,n)
        w = rng.uniform(.5,3,n)
        penalty = float(rng.uniform(100,1000))
        dt = float(rng.uniform(.015,.08))
        q, v = rng.uniform(-1,1,n), rng.uniform(-3,3,n)
        u, prev = rng.normal(0,5,n), rng.uniform(-.2,.2,n)*cap
        signs = rng.choice([-1,1],size=n)
        if case == 1:
            q = signs*rng.choice([1.5, np.nextafter(1.5,2), 1.99999, 2.0],size=n)
            v = signs*speed
            u = signs*cap
        elif case == 2:
            q = signs*rng.uniform(1.9,2,n)
            v = signs*speed*rng.uniform(1,3,n)
            u = -signs*cap
            prev = signs*rng.uniform(.85,1,n)*cap
            dt = float(rng.uniform(.0001,.001))
        elif case == 3:
            u = rng.uniform(-1e5,1e5,n)
            v = rng.uniform(-1e3,1e3,n)
            prev = rng.uniform(-1,1,n)*cap
            dt = float(10**rng.uniform(-6,-.3))
        mode = k % 3
        row = rng.uniform(-1,1,n)
        limit = float(rng.uniform(-2,4) if mode == 1 else rng.uniform(.1,10))
        group_weight = float(rng.uniform(5,80))
        for name, values in zip(("tau_max","dtau_max","dq_max","power_max","weight","coupling_row"),
                                (cap,rate,speed,power,w,row)):
            getattr(c,name)[:n] = values
        c.coupling, c.coupling_limit, c.coupling_weight = modes[mode], limit, group_weight
        c.slack_weight = penalty
        actual = np.array(rg.project(c,q,v,u,prev,dt))
        expected = oracle(q,v,u,prev,dt,(cap,rate,speed,power,w,penalty),mode,row,limit,group_weight)
        assert np.all(abs(actual)<=cap) and np.all(abs(actual-prev)<=rate*dt), k
        error = float(np.max(np.abs(actual-expected)))
        assert error < 1e-6, (k,case,mode,error,actual,expected)
        worst[case] = max(worst[case],error)
        axis_count += n
    print(f"seed={seed} frames=2000 axis_values={axis_count} cases=500/500/500/500")
    for name,value in zip(("normal","boundary","conflict","extreme"),worst):
        print(f"{name} max_abs_error_Nm={value:.9g}")
    print(f"global_max_abs_error_Nm={max(worst):.9g} tolerance_Nm=1e-6")


if __name__ == "__main__":
    main()
