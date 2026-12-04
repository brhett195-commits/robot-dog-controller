"""The duck-recipe walker's control loop for the real robot: numpy only (plus whatever runs policy.onnx, e.g. onnxruntime).

Files beside this one: policy.onnx, reference.json (the reference-motion library's curve numbers), duck_config.json (joint
order, limits, timing, filter), duck_golden.json (steps recorded in the simulator: ``python duck_controller.py --check`` replays
them and must print "ok").

Every control tick (``control_hz``, 50 a second):

    targets = controller.step(gravity, gyro, acc_g, joint_angles, joint_speeds, command)

* ``gravity``: the direction of gravity in the IMU's own axes, a unit vector (resting level: 0, 0, -1), from the IMU's
  orientation filter; ``gyro``: rad/s in the IMU's axes; ``acc_g``: the accelerometer in g, the IMU's axes.
* ``joint_angles`` (rad), ``joint_speeds`` (rad/s): what the servos report, in ``joints`` order (the policy was trained with
  these about 20 ms old, so read the bus once per tick and use what you get).
* ``command``: forward m/s, sideways m/s (+ left), turn rad/s (+ left). Beyond the top speeds it's held at them.

  Walk-to-run packages (duck_config.json "run" not null): give the speed you want (e.g. the top forward speed for "run");
  the controller ramps toward it itself (speeds up and brakes no faster than ``run.accel_m_s2``, gentler at speed), eases
  off to half while the IMU says it's tipping, and the gait's step rate follows the speed (reference.json "rates").

It returns the 12 servo targets (rad, ``joints`` order; convert with your servo setup: centre, direction, 4096 steps a turn).
Send them every tick. The servos' own speed and acceleration limits must be off (0): the policy was trained on their full response.
"""

import json
import math
import pathlib

import numpy as np

HERE = pathlib.Path(__file__).parent


class Reference:
    """The reference-motion library: joint angles and feet down for any command and gait phase."""

    def __init__(self, ref: dict):
        self.K = int(ref["harmonics"])
        self.grid = [int(n) for n in ref["grid"]]
        self.coef_q = np.array(ref["coef_q"], float)  # (motions, joints, 2K + 1)
        self.twist = np.array(ref["twist"], float)
        self.top_plus, self.top_minus = np.array(ref["top_plus"], float), np.array(ref["top_minus"], float)
        self.offsets, self.duty, self.rate, self.ramp = np.array(ref["offsets"], float), float(ref["duty"]), float(ref["frequency_hz"]), float(ref["step_ramp"])
        self.coef_lift = None if ref.get("coef_lift") is None else np.array(ref["coef_lift"], float)  # how high each foot is off the ground
        self.down_m = float(ref.get("down_m", 0.004))
        # walk to run: each motion's own step rate (cycles a second), blended at the command like everything else; None = all at ``rate``
        self.rates = None if ref.get("rates") is None else np.array(ref["rates"], float)

    def unit(self, cmd):
        cmd = np.asarray(cmd, float)
        return np.clip(np.where(cmd >= 0, cmd / self.top_plus, cmd / self.top_minus), -1.0, 1.0)

    def _blend(self, table, cmd):
        nx, ny, nw = self.grid
        n = np.array([nx, ny, nw])
        x = (self.unit(cmd) + 1) / 2 * (n - 1)
        i0 = np.clip(np.floor(x), 0, np.maximum(n - 2, 0)).astype(int)
        f = x - i0
        out = 0.0
        for dx in (0, 1):
            for dy in (0, 1):
                for dw in (0, 1):
                    w = (f[0] if dx else 1 - f[0]) * (f[1] if dy else 1 - f[1]) * (f[2] if dw else 1 - f[2])
                    out = out + w * table[(min(i0[0] + dx, nx - 1) * ny + min(i0[1] + dy, ny - 1)) * nw + min(i0[2] + dw, nw - 1)]
        return out

    def rate_at(self, cmd):
        """The gait's step rate (cycles a second) for a command: walk-to-run steps faster at speed."""
        return self.rate if self.rates is None else float(self._blend(self.rates, cmd))

    def basis(self, phase):
        k = np.arange(1, self.K + 1)
        p = 2 * math.pi * phase * k
        return np.concatenate([[1.0], np.stack([np.cos(p), np.sin(p)], 1).ravel()])

    def joints(self, phase, cmd):
        return self._blend(self.coef_q, cmd) @ self.basis(phase % 1.0)

    def contacts(self, phase, cmd):
        a = min(max(float(np.max(np.abs(self.unit(cmd)))) / self.ramp, 0.0), 1.0)
        a = a * a * (3 - 2 * a)
        if self.coef_lift is not None:  # the feet lifted less than a few millimetres are "down"
            return ((self._blend(self.coef_lift, cmd) @ self.basis(phase % 1.0)) < self.down_m) | (a < 0.05)
        return (((phase - self.offsets) % 1.0) < self.duty) | (a < 0.05)

    def reachable(self, cmd):
        """What the body really does for a command (a mix of commands is slower than asked)."""
        return self._blend(self.twist, cmd)


class Controller:
    def __init__(self, folder=HERE, policy=None):
        folder = pathlib.Path(folder)
        self.cfg = c = json.loads((folder / "duck_config.json").read_text())
        self.ref = Reference(json.loads((folder / "reference.json").read_text()))
        self.J = len(c["joints"])
        self.stand, self.lo, self.hi = (np.array(c[k], float) for k in ("stand_rad", "min_rad", "max_rad"))
        self.dt = 1.0 / float(c["control_hz"])
        self.run = c.get("run")  # walk to run: speed ramps, ease-off, the target command as an input (None: a walk)
        self.top = np.maximum(self.ref.top_plus, self.ref.top_minus)
        if policy is None:
            import onnxruntime as ort

            sess = ort.InferenceSession(str(folder / "policy.onnx"))
            name = sess.get_inputs()[0].name
            policy = lambda obs: sess.run(None, {name: obs[None].astype(np.float32)})[0][0]
        self.policy = policy
        self.reset()

    def reset(self):
        z = np.zeros(self.J)
        self.phase, self.action, self.prev, self.prev2, self.filt = 0.0, z, z, z, z
        self.raw = np.zeros(3)  # the command the reference follows: what was asked (+ the heading hold), changing smoothly
        self.command = np.zeros(3)
        self.cmd_smooth = np.zeros(3)
        mem = self.cfg.get("memory") or {}  # the short memory: what it sensed and did a few steps ago
        self.mem_frames, self.mem_every = int(mem.get("frames", 0)), int(mem.get("every", 1))
        self.mem = None  # (frames x every, 6 + 2 J), newest first; filled with the first reading
        self.hold_err = 0.0  # heading hold: the angle turned by mistake while walking with no turn asked (rad)
        self.asked = np.zeros(3)  # walk to run: the command as asked (held to the top speeds, dead zone), where the speed is heading
        self.ease, self.ease_hold = 1.0, 0.0  # walk to run: the share of the asked speed allowed now, and how long it stays eased (s)

    def observation(self, gravity, gyro, acc_g, q, qd):
        c = self.cfg
        ref_q = np.clip(self.ref.joints(self.phase, self.raw), self.lo, self.hi)
        obs = np.concatenate([gravity, gyro, acc_g, np.asarray(q, float) - self.stand, np.asarray(qd, float) * c["joint_speed_scale"], self.action, self.command, np.zeros(3),
                              [math.sin(2 * math.pi * self.phase), math.cos(2 * math.pi * self.phase)], self.cmd_smooth, self.prev, self.prev2, ref_q - self.stand,
                              self.ref.contacts(self.phase, self.raw).astype(float)])
        if self.mem_frames:
            obs = np.concatenate([obs, self._memory(gravity, gyro, q, ref_q)])
        if self.run and self.run.get("target_obs"):  # walk to run, last of all: where the speed is heading (the asked command), shares of the top speeds
            obs = np.concatenate([obs, np.clip(self.asked / np.maximum(self.top, 1e-9), -1.5, 1.5)])
        return obs

    def _memory(self, gravity, gyro, q, ref_q):
        # the memory: gravity, gyro, each joint's distance from the reference, the action, as they were ``every``, 2 x ``every``, ... ticks ago
        now = np.concatenate([np.asarray(gravity, float), np.asarray(gyro, float) * 0.25, (np.asarray(q, float) - ref_q) * 2.0, np.clip(self.action, -3.0, 3.0) / 3.0])
        if self.mem is None:
            self.mem = np.tile(now, (self.mem_frames * self.mem_every, 1))
        out = self.mem[self.mem_every - 1::self.mem_every][:self.mem_frames].ravel()
        self.mem = np.concatenate([now[None], self.mem[:-1]])
        return out

    def step(self, gravity, gyro, acc_g, q, qd, command):
        c = self.cfg
        obs = self.observation(gravity, gyro, acc_g, q, qd)
        a = np.asarray(self.policy(obs), float)
        self.filt = self.filt + c["filter_alpha"] * (np.array(c["action_scale"]) * np.clip(a, -5.0, 5.0) - self.filt)  # the corrections (a size per joint), low-passed
        rate = self.ref.rate_at(self.raw)  # (walk to run: the step rate at this speed)
        origin = np.clip(self.ref.joints(self.phase + c["lead_s"] * rate, self.raw), self.lo, self.hi)  # the reference, read ahead by the servo lag
        target = np.clip(origin + self.filt, self.lo, self.hi)
        self.prev2, self.prev, self.action = self.prev, self.action, a
        if np.any(self.raw != 0.0) or not c.get("stand_freeze", True):  # standing still, the gait's clock stops
            self.phase = (self.phase + rate * self.dt) % 1.0
        asked = np.clip(np.asarray(command, float), -self.ref.top_minus, self.ref.top_plus)  # never more than the top speeds
        asked = np.where(np.abs(asked) < np.array(c["dead_zone"]), 0.0, asked)  # a small dead zone
        self.asked = asked
        self.command = self.ref.reachable(asked)
        want = asked.copy()
        if c["heading_hold_gain"] > 0:  # walking with no turn asked: the gyro's turning about "up" is added up and turned back against
            walking = asked[2] == 0.0 and bool(np.any(asked[:2] != 0.0))
            yaw_rate = -float(np.dot(np.asarray(gyro, float), np.asarray(gravity, float)))
            self.hold_err = self.hold_err + yaw_rate * self.dt if walking else 0.0
            if walking:
                want[2] = float(np.clip(-c["heading_hold_gain"] * self.hold_err, -c["heading_hold_max"], c["heading_hold_max"]))
        run = self.run or {}
        ez = run.get("ease")
        if ez:  # walk to run: ease off while its own IMU says it's tipping (tilted past tilt_deg, or roll / pitch rate past rate_rad_s), then back
            g = np.asarray(gravity, float)
            g = g / max(float(np.linalg.norm(g)), 1e-9)
            tilt = math.acos(min(max(-float(g[2]), -1.0), 1.0))
            tipping = tilt > math.radians(ez["tilt_deg"]) or float(np.linalg.norm(np.asarray(gyro, float)[:2])) > ez["rate_rad_s"]
            self.ease_hold = ez["hold_s"] if tipping else max(self.ease_hold - self.dt, 0.0)
            share = ez["min"] if self.ease_hold > 0 else 1.0
            k = (1 - ez["min"]) * self.dt / max(ez["down_s"] if share < self.ease else ez["up_s"], 1e-3)
            self.ease = self.ease + min(max(share - self.ease, -k), k)
            want[:2] = want[:2] * self.ease
        ramp = np.array([v if v is not None else np.inf for v in c["command_ramp"]])
        acc = run.get("accel_m_s2")
        if acc:  # walk to run: the forward speed speeds up / brakes at most this (m/s^2), from [standing] to [the top speed]: gentler as it goes faster
            v = self.raw[0]
            frac = min(max(abs(v) / max(float(self.top[0]), 1e-9), 0.0), 1.0)
            up, down = acc["up"], acc["down"]
            accel = up[0] + (up[1] - up[0]) * frac if (abs(want[0]) > abs(v) and want[0] * v >= 0) else down[0] + (down[1] - down[0]) * frac
            ramp[0] = accel * self.dt
        self.raw = self.raw + np.clip(want - self.raw, -ramp, ramp)  # the reference's command changes smoothly: never a jump from mid-step to the stand pose
        self.raw[np.abs(self.raw) < 1e-9] = 0.0
        self.cmd_smooth = self.cmd_smooth + c["command_alpha"] * (self.command - self.cmd_smooth)
        self.last_obs = obs
        return target


def check(folder=HERE, policy=None) -> dict:
    """Replay the simulator's recording: the same inputs must give the same observations and servo targets."""
    g = json.loads((pathlib.Path(folder) / "duck_golden.json").read_text())
    ctl = Controller(folder, policy)
    obs_err = tgt_err = 0.0
    for s in g["steps"]:
        tg = ctl.step(s["gravity"], s["gyro"], s["acc_g"], s["joint_angles"], s["joint_speeds"], s["command_after"])
        obs_err = max(obs_err, float(np.abs(ctl.last_obs - np.array(s["observation"])).max()))
        tgt_err = max(tgt_err, float(np.abs(tg - np.array(s["targets"])).max()))
    return {"steps": len(g["steps"]), "observation_max_diff": obs_err, "target_max_diff_rad": tgt_err, "ok": obs_err < 1e-4 and tgt_err < 1e-3}


if __name__ == "__main__":
    import sys

    if "--check" in sys.argv:
        r = check()
        print(json.dumps(r), "ok" if r["ok"] else "MISMATCH")
