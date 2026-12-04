"""Walk and get up v4 on the real robot: numpy only (plus onnxruntime for policy.onnx).

A residual policy on the frozen Session 1 walker. Every tick the walker (walker.json, a small MLP) computes its own walk from its
own 96 inputs; the policy (policy.onnx, 271 inputs: the walker's 96, a memory of 150, its own last 21 outputs, 4 get-up inputs)
adds 12 joint corrections, the gait clock's speed and 4 footstep offsets. When the robot is down (tilted past enter_tilt_deg) the
walker's targets give way to a scripted get-up (4 poses, mirrored by the way it leans, in cycles), the policy's corrections reach
much further, and the command is zero, until it has stood level for exit_hold_s; then it walks on.

    targets = controller.step(gravity, gyro, acc_g, joint_angles, joint_speeds, command)

    python getup_controller.py --check    replays getup_golden.json (the down / up moments as the simulator saw them)
"""

import json
import math
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
from duck_controller import Reference  # noqa: E402


class Walker:
    def __init__(self, w: dict):
        if w["activation"] != "elu":
            raise ValueError(f"walker activation {w['activation']}")
        self.mean, self.den = np.array(w["mean"], np.float32), np.array(w["den"], np.float32)
        self.layers = [(np.array(l["w"], np.float32).T.copy(), np.array(l["b"], np.float32)) for l in w["layers"]]

    def __call__(self, obs):
        x = (np.asarray(obs, np.float32) - self.mean) / self.den
        for k, (w, b) in enumerate(self.layers):
            x = x @ w + b
            if k < len(self.layers) - 1:
                x = np.where(x > 0, x, np.expm1(x)).astype(np.float32)
        return x.astype(float)


def quat_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])


def quat_mat(q):
    w, x, y, z = q / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def leg_fk(leg, q):
    pos, quat = np.zeros(3), np.array([1.0, 0, 0, 0])
    joints = []
    for b in leg["chain"]:
        pos = pos + quat_mat(quat) @ np.array(b["pos"])
        quat = quat_mul(quat, np.array(b["quat"]))
        for jt in b["joints"]:
            R = quat_mat(quat)
            anchor = R @ np.array(jt["pos"]) + pos
            axis = R @ np.array(jt["axis"])
            joints.append((jt["index"], anchor, axis))
            a = q[jt["index"]] - jt["qpos0"]
            s = math.sin(a / 2)
            quat = quat_mul(quat, np.array([math.cos(a / 2), jt["axis"][0] * s, jt["axis"][1] * s, jt["axis"][2] * s]))
            pos = anchor - quat_mat(quat) @ np.array(jt["pos"])
    return pos + quat_mat(quat) @ np.array(leg["sole_pos"]), joints


class Controller:
    def __init__(self, folder=HERE, policy=None):
        folder = pathlib.Path(folder)
        self.cfg = c = json.loads((folder / "duck_config.json").read_text())
        self.g = g = json.loads((folder / "getup_config.json").read_text())
        self.ref = Reference(json.loads((folder / "reference.json").read_text()))
        self.walker = Walker(json.loads((folder / "walker.json").read_text()))
        self.J = len(c["joints"])
        self.stand, self.lo, self.hi = (np.array(c[k], float) for k in ("stand_rad", "min_rad", "max_rad"))
        self.dt = 1.0 / float(c["control_hz"])
        self.run = c.get("run")  # walk to run (duck_controller.py): speed ramps, ease-off, the target command as an input (None: a plain walk)
        self.top = np.maximum(self.ref.top_plus, self.ref.top_minus)
        mem = c.get("memory") or {}
        self.mem_frames, self.mem_every = int(mem.get("frames", 0)), int(mem.get("every", 1))
        rs = g["residual"]
        self.res_scale, self.res_alpha = np.array(rs["scale"], float), float(rs["alpha"])
        self.A = len(self.res_scale)
        self.F = len(g["legs"])
        gu = g["getup"]
        self.poses = np.array(gu["poses_rad"], float)
        self.perm, self.sign = np.array(gu["mirror_perm"], int), np.array(gu["mirror_sign"], float)
        if policy is None:
            import onnxruntime as ort

            sess = ort.InferenceSession(str(folder / "policy.onnx"))
            name = sess.get_inputs()[0].name
            policy = lambda obs: sess.run(None, {name: np.asarray(obs, np.float32)[None]})[0][0]
        self.policy = policy
        self.reset()

    def reset(self, start_down=None):
        J = self.J
        self.phase = 0.0
        self.w_action, self.w_prev, self.w_prev2 = np.zeros(J), np.zeros(J), np.zeros(J)
        self.action = np.zeros(self.A)  # the policy's last outputs
        self.filt = np.zeros(J)  # the walker's filtered corrections
        self.res_filt = np.zeros(self.A)
        self.res_rate = 1.0
        self.raw, self.command, self.cmd_smooth, self.asked = np.zeros(3), np.zeros(3), np.zeros(3), np.zeros(3)
        self.mem = None
        self.hold_err = 0.0
        self.ease, self.ease_hold = 1.0, 0.0
        self.down, self.cyc_t, self.cyc_dir, self.q_fall = False, 0.0, 1.0, np.zeros(J)
        self.level_s = self.down_s = 0.0
        if start_down is not None:  # (a recording that starts lying down: the cycle's way is chosen on its first update)
            self.down, self.cyc_dir, self.q_fall = True, 0.0, np.array(start_down, float)

    # ---------------------------------------------------------------- down / up, and the get-up cycle
    def getup_update(self, gravity, q, override=None):
        """Before the observation. The robot's own way: tilt from the IMU only. ``override`` (replay): the simulator's state."""
        gu, dt = self.g["getup"], self.dt
        gv = np.asarray(gravity, float)
        tilt = math.degrees(math.acos(min(max(-gv[2] / max(np.linalg.norm(gv), 1e-9), -1.0), 1.0)))
        lean = 1.0 if gv[1] >= 0.0 else -1.0
        if override is not None:
            new = override["down"] and not self.down
            lean = override["cyc_dir"]
            q = override["q_fall"]
        else:
            new = (tilt > gu["enter_tilt_deg"]) and not self.down
        if new:
            self.q_fall = np.array(q, float)
        self.down = self.down or new
        again = self.down and (self.cyc_t + dt >= gu["total_s"])
        first = new or (self.down and self.cyc_dir == 0.0) or again
        self.cyc_t = self.cyc_t + dt if (self.down and not first) else 0.0
        if first:
            self.cyc_dir = lean
        if again:
            self.q_fall = np.array(q, float)
        self.down_s = self.down_s + dt if self.down else 0.0
        if override is not None:
            up = self.down and not override["down"]
        else:
            self.level_s = self.level_s + dt if (self.down and tilt < gu["exit_tilt_deg"]) else 0.0
            up = self.down and self.level_s >= gu.get("phone_exit_hold_s", gu["exit_hold_s"])
        if up:
            self.down = False
            self.level_s = self.down_s = 0.0

    def getup_origin(self, up_origin):
        gu = self.g["getup"]
        if self.cyc_t < gu["settle_s"]:
            pose = self.q_fall
        else:
            k = int(math.floor((self.cyc_t - gu["settle_s"]) / gu["step_s"]))
            if k < len(self.poses):
                p = self.poses[k]
                pose = self.sign * p[self.perm] if self.cyc_dir < 0 else p
            else:
                pose = up_origin
        return np.clip(pose, self.lo, self.hi)

    # ---------------------------------------------------------------- the observation
    def observation(self, gravity, gyro, acc_g, q, qd):
        q = np.asarray(q, float)
        ref_q = np.clip(self.ref.joints(self.phase, self.raw), self.lo, self.hi)
        base = np.concatenate([gravity, gyro, acc_g, q - self.stand, np.asarray(qd, float) * 0.1, self.w_action, self.command, np.zeros(3),
                               [math.sin(2 * math.pi * self.phase), math.cos(2 * math.pi * self.phase)], self.cmd_smooth, self.w_prev, self.w_prev2,
                               ref_q - self.stand, self.ref.contacts(self.phase, self.raw).astype(float)])
        tgt = np.clip(self.asked / np.maximum(self.top, 1e-9), -1.5, 1.5) if (self.run and self.run.get("target_obs")) else np.zeros(0)
        self.w_next = self.walker(np.concatenate([base, tgt]))  # (a walk-to-run walker also reads where the speed is heading)
        now = np.concatenate([np.asarray(gravity, float), np.asarray(gyro, float) * 0.25, (q - ref_q) * 2.0, np.clip(self.action[: self.J], -3.0, 3.0) / 3.0])
        if self.mem is None:
            self.mem = np.tile(now, (self.mem_frames * self.mem_every, 1))
        memory = self.mem[self.mem_every - 1::self.mem_every][:self.mem_frames].ravel()
        self.mem = np.concatenate([now[None], self.mem[:-1]])
        d = 1.0 if self.down else 0.0
        ph = 2 * math.pi * self.cyc_t / self.g["getup"]["total_s"]
        return np.concatenate([base, memory, self.action, [d, d * math.sin(ph), d * math.cos(ph), d * self.cyc_dir], tgt])

    # ---------------------------------------------------------------- footsteps
    def swing_weights(self):
        u = (self.phase - self.ref.offsets) % 1.0
        d = self.ref.duty
        sm = lambda x: x * x * (3.0 - 2.0 * x)  # noqa: E731
        swing = u >= d
        prog = np.clip((u - d) / max(1.0 - d, 1e-6) / self.g["residual"]["swing_in"], 0.0, 1.0)
        stance = np.clip(u / max(d, 1e-6), 0.0, 1.0)
        w = np.where(swing, sm(prog), 1.0 - sm(stance))
        x = min(max(float(np.max(np.abs(self.ref.unit(self.raw)))) / self.ref.ramp, 0.0), 1.0)
        moving = x * x * (3 - 2 * x) >= 0.05
        return w * moving

    def footstep_moves(self, q, off):
        off3 = np.concatenate([off * self.swing_weights()[:, None], np.zeros((self.F, 1))], axis=1)
        dq = np.zeros(self.J)
        if np.abs(off3).max() <= 1e-9:
            return dq
        goal = None
        for _ in range(self.g["residual"]["foot_iters"]):
            fk = [leg_fk(leg, q + dq) for leg in self.g["legs"]]
            now = np.array([p for p, _ in fk])
            if goal is None:
                goal = now + off3
            for f, (leg, (p, joints)) in enumerate(zip(self.g["legs"], fk)):
                if np.abs(off3[f]).max() < 1e-9:
                    continue
                A = np.stack([np.cross(ax, p - an) for (_, an, ax) in joints], 1)
                js = [j for (j, _, _) in joints]
                dq[js] += A.T @ np.linalg.solve(A @ A.T + 1e-6 * np.eye(3), goal[f] - p)
        return dq

    # ---------------------------------------------------------------- one tick
    def step(self, gravity, gyro, acc_g, q, qd, command, override=None, down_after=None, update=True):
        c, J = self.cfg, self.J
        if update:
            self.getup_update(gravity, q, override)
        obs = self.observation(gravity, gyro, acc_g, q, qd)
        a = np.asarray(self.policy(obs), float)
        rate = self.ref.rate_at(self.raw)
        up_origin = np.clip(self.ref.joints(self.phase + c["lead_s"] * rate, self.raw), self.lo, self.hi)
        down = self.down
        # the walker's own targets (its filtered corrections; while down at the get-up's reach, around the get-up pose)
        scale = np.full(J, self.g["getup"]["scale"]) if down else np.array(c["action_scale"], float)
        origin = self.getup_origin(up_origin) if down else up_origin
        self.filt = self.filt + self.g["walker_filter_alpha"] * (scale * np.clip(self.w_next, -5.0, 5.0) - self.filt)
        wt = np.clip(origin + self.filt, self.lo, self.hi)
        # the policy's corrections
        a_r = np.clip(a, -5.0, 5.0)
        al = self.res_alpha
        self.res_filt = self.res_filt + al * (self.res_scale * a_r - self.res_filt)
        r = self.res_filt.copy()
        if down:
            gs = self.g["getup"]["scale"]
            wt = self.getup_origin(up_origin)
            self.res_filt[:J] = self.res_filt[:J] + al * (gs * a_r[:J] - self.res_filt[:J])
            r[:J] = self.res_filt[:J]
            r[J:] = 0.0
        self.res_rate = min(max(1.0 + r[J], 0.0), self.g["residual"]["phase_max"])
        fm = self.g["residual"]["foot_max_m"]
        off = np.clip(r[J + 1:].reshape(self.F, 2), -fm, fm)
        dq = self.footstep_moves(wt, off)
        target = np.clip(wt + r[:J] + dq, self.lo, self.hi)
        self.w_prev2, self.w_prev, self.w_action = self.w_prev, self.w_action, self.w_next
        self.action = a
        if np.any(self.raw != 0.0) or not c.get("stand_freeze", True):
            self.phase = (self.phase + rate * self.dt * self.res_rate) % 1.0
        down_now = self.down if down_after is None else down_after
        cmd = np.zeros(3) if down_now else np.asarray(command, float)  # down: it gets up first, command zero
        asked = np.clip(cmd, -self.ref.top_minus, self.ref.top_plus)
        asked = np.where(np.abs(asked) < np.array(c["dead_zone"]), 0.0, asked)
        self.asked = asked
        self.command = self.ref.reachable(asked)
        want = asked.copy()
        if c.get("heading_hold_gain", 0) > 0:
            walking = asked[2] == 0.0 and bool(np.any(asked[:2] != 0.0))
            yaw_rate = -float(np.dot(np.asarray(gyro, float), np.asarray(gravity, float)))
            self.hold_err = self.hold_err + yaw_rate * self.dt if walking else 0.0
            if walking:
                want[2] = float(np.clip(-c["heading_hold_gain"] * self.hold_err, -c["heading_hold_max"], c["heading_hold_max"]))
        run = self.run or {}
        ez = run.get("ease")
        if ez:  # walk to run: ease off while its own IMU says it's tipping, then back (as duck_controller.py)
            gn = np.asarray(gravity, float)
            gn = gn / max(float(np.linalg.norm(gn)), 1e-9)
            tilt = math.acos(min(max(-float(gn[2]), -1.0), 1.0))
            tipping = tilt > math.radians(ez["tilt_deg"]) or float(np.linalg.norm(np.asarray(gyro, float)[:2])) > ez["rate_rad_s"]
            self.ease_hold = ez["hold_s"] if tipping else max(self.ease_hold - self.dt, 0.0)
            share = ez["min"] if self.ease_hold > 0 else 1.0
            k = (1 - ez["min"]) * self.dt / max(ez["down_s"] if share < self.ease else ez["up_s"], 1e-3)
            self.ease = self.ease + min(max(share - self.ease, -k), k)
            want[:2] = want[:2] * self.ease
        ramp = np.array([v if v is not None else np.inf for v in c["command_ramp"]])
        acc = run.get("accel_m_s2")
        if acc:  # walk to run: the forward speed speeds up / brakes at most this (m/s^2)
            v = self.raw[0]
            frac = min(max(abs(v) / max(float(self.top[0]), 1e-9), 0.0), 1.0)
            up, dn = acc["up"], acc["down"]
            accel = up[0] + (up[1] - up[0]) * frac if (abs(want[0]) > abs(v) and want[0] * v >= 0) else dn[0] + (dn[1] - dn[0]) * frac
            ramp[0] = accel * self.dt
        self.raw = self.raw + np.clip(want - self.raw, -ramp, ramp)
        self.raw[np.abs(self.raw) < 1e-9] = 0.0
        self.cmd_smooth = self.cmd_smooth + c["command_alpha"] * (self.command - self.cmd_smooth)
        self.last_obs = obs
        self.last_wt = wt
        return target


def check(folder=HERE, policy=None, verbose=False) -> dict:
    folder = pathlib.Path(folder)
    g = json.loads((folder / "getup_golden.json").read_text())
    rec = {}
    if policy is None:  # the recorded actions in place of the network (closed loop), the network itself checked below
        class Rec:
            def __init__(self):
                self.a, self.k = [], 0

            def __call__(self, obs):
                self.k += 1
                return self.a[self.k - 1]
        policy = Rec()
        for sc in g["scenarios"]:
            policy.a += [np.array(s["action"]) for s in sc["steps"]]
    ctl = Controller(folder, policy)
    errs = {"observation": 0.0, "action": 0.0, "target_rad": 0.0, "walker_rad": 0.0}
    for sc in g["scenarios"]:
        st0 = sc["steps"][0]["getup"]
        ctl.reset(start_down=st0["q_fall"] if st0["down"] else None)
        for n, s in enumerate(sc["steps"]):
            # (a scenario's first tick runs on its start state: the simulator's first update comes after it)
            tg = ctl.step(s["gravity"], s["gyro"], s["acc_g"], s["joint_angles"], s["joint_speeds"], s["command_after"],
                          override=s["getup"], down_after=s["down_after"], update=n > 0)
            e_o = float(np.abs(ctl.last_obs - np.array(s["observation"])).max())
            e_t = float(np.abs(tg - np.array(s["targets"])).max())
            errs["observation"] = max(errs["observation"], e_o)
            errs["target_rad"] = max(errs["target_rad"], e_t)
            if not ctl.down:  # (down, the walker's targets give way to the get-up pose)
                errs["walker_rad"] = max(errs["walker_rad"], float(np.abs(ctl.last_wt - np.array(s["walker_targets"])).max()))
            if verbose and (e_o > 1e-4 or e_t > 1e-3):
                i = int(np.argmax(np.abs(ctl.last_obs - np.array(s["observation"]))))
                print(f"{sc['name']} tick {n}: obs {e_o:.2e} at {i} (mine {ctl.last_obs[i]:.5f} rec {s['observation'][i]:.5f}), targets {e_t:.2e}, down {ctl.down} rec {s['getup']['down']}")
                verbose = False
    return {"steps": sum(len(sc["steps"]) for sc in g["scenarios"]), **{k + "_max_diff": v for k, v in errs.items()},
            "ok": errs["observation"] < 1e-4 and errs["target_rad"] < 1e-3}


if __name__ == "__main__":
    if "--check" in sys.argv:
        r = check(verbose=True)
        print(json.dumps(r), "ok" if r["ok"] else "MISMATCH")
