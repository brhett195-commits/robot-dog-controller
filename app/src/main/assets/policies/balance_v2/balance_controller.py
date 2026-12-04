"""The balance policy's control loop for the real robot (walk + run + balance in one recurrent policy): numpy only, plus
onnxruntime for policy.onnx.

It is the walk-to-run loop of duck_controller.py (imported from beside this file, unchanged) with three additions:

1. **Memory.** policy.onnx is recurrent: inputs ``obs`` [1, n_in] and ``h`` [layers, 1, size], outputs ``actions`` [1, J]
   and ``h_out`` (same shape as ``h``). Feed ``h_out`` back as the next tick's ``h``. Start from zeros (``reset()``), and
   zero it again whenever the robot starts over: Start, after a fall, after it was picked up and put down, after a get-up
   (``reset_memory()``). The observation normalizer (and its +-10 clamp) is inside the model: feed raw numbers.
2. **Servo load inputs.** Every tick, each servo's Present Load register (ST3215 / Feetech STS: address 60 = 0x3C, two bytes,
   little endian, 0..1000 in 0.1 % of full duty, bit 10 = direction) as read over the bus this tick, and whether that read
   worked. Input per joint = ``load_sign[j] * signed / 1000`` (signed = the magnitude, negative when bit 10 is set;
   ``load_sign`` = the same direction that turns the servo's position into the joint angle), then one "missing" flag per
   joint: 1 when this tick's read of that servo failed (no reply, timeout, bad checksum) and the input then keeps the last
   good value; 0 when the read worked. Both blocks sit after the duck inputs and before the run target.
3. **Its layout is checked.** robot_config.json "balance" "layout" lists the observation's parts; the loop refuses a layout
   it doesn't build.

Every control tick (``control_hz``, 50 a second):

    targets = controller.step(gravity, gyro, acc_g, joint_angles, joint_speeds, command, load_raw, load_ok)

* the first six as in duck_controller.py (IMU in its own axes, joints in ``joints`` order, command m/s, m/s, rad/s);
* ``load_raw``: J raw 16-bit register words (the two bytes at address 60 as read: low | high << 8), ``joints`` order;
* ``load_ok``: J booleans, True when that servo's read this tick worked (a False entry's word is ignored).

It returns the J servo targets (rad, ``joints`` order).

    python balance_controller.py --check     ->  replays balance_golden.json, prints "ok" when every observation, action and
                                                 target matches the simulator's (do this before the legs are powered)
"""

import json
import math
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from duck_controller import Controller as DuckController  # noqa: E402
from duck_controller import Reference  # noqa: E402

DIR_BIT = 10
FULL = 1000.0
# the observation's parts this loop builds, in order (robot_config.json "balance" "layout" must be exactly this, sizes aside)
PARTS = ("base", "phase", "duck", "servo_load", "run_target")


def signed_load(raw) -> np.ndarray:
    """Raw register words -> signed register values (-1000 .. 1000): bits 0-9 the magnitude, bit 10 set = negative."""
    raw = np.asarray(raw, dtype=np.int64)
    mag = raw & ((1 << DIR_BIT) - 1)
    return np.where(raw & (1 << DIR_BIT), -mag, mag)


class OnnxRecurrent:
    """policy.onnx with its memory: ``__call__(obs) -> actions`` feeds the hidden state back each call."""

    def __init__(self, path, hidden_shape):
        import onnxruntime as ort

        opts = ort.SessionOptions()
        opts.intra_op_num_threads = 1
        opts.inter_op_num_threads = 1
        self.sess = ort.InferenceSession(str(path), opts)
        self.shape = tuple(int(v) for v in hidden_shape)
        self.reset()

    def reset(self):
        self.h = np.zeros(self.shape, np.float32)

    def __call__(self, obs):
        a, self.h = self.sess.run(["actions", "h_out"], {"obs": np.asarray(obs, np.float32)[None], "h": self.h})
        return a[0]


class Controller(DuckController):
    def __init__(self, folder=HERE, policy=None, load_sign=None):
        """``policy``: None = policy.onnx with onnxruntime; or any object with ``__call__(obs) -> actions`` and ``reset()``
        (the hidden state is the policy's to keep). ``load_sign``: J of +-1 (None = robot_config.json's): pass the signs of
        your own servo map (the same direction that turns the servo's position into the joint angle)."""
        folder = pathlib.Path(folder)
        self.cfg = c = json.loads((folder / "robot_config.json").read_text())
        self.bal = b = c["balance"]
        names = tuple(n for n, _ in b["layout"])
        if names != PARTS:
            raise ValueError(f"this loop builds the observation {PARTS}, the package's policy wants {names}")
        self.ref = Reference(json.loads((folder / "reference.json").read_text()))
        self.J = len(c["joints"])
        self.stand, self.lo, self.hi = (np.array(c[k], float) for k in ("stand_rad", "min_rad", "max_rad"))
        self.dt = 1.0 / float(c["control_hz"])
        self.run = c.get("run")
        if not (self.run and self.run.get("target_obs")):
            raise ValueError("a balance package carries the walk-to-run target input ('run' 'target_obs')")
        self.top = np.maximum(self.ref.top_plus, self.ref.top_minus)
        sl = b["servo_load"]
        self.flags = bool(sl["flags"])
        self.load_sign = np.array(sl["load_sign"] if load_sign is None else load_sign, float)
        if self.load_sign.shape != (self.J,) or not np.all(np.abs(self.load_sign) == 1):
            raise ValueError("load_sign must be one +1 or -1 per joint")
        self.n_in = int(b["policy"]["inputs"])
        if policy is None:
            policy = OnnxRecurrent(folder / "policy.onnx", b["policy"]["hidden_shape"])
        self.policy = policy
        self.reset()

    def reset(self):
        """Start-up: everything from zero, the memory too."""
        super().reset()
        self.load_held = np.zeros(self.J)  # the last good reading of each servo (register / 1000, joint sign)
        self.load_flag = np.zeros(self.J)
        self.load_now = np.zeros(self.J)  # this tick's inputs before the hold (for a status page)
        self.reset_memory()

    def reset_memory(self):
        """The robot starts over (Start, after a fall, after a get-up, put back down): the policy's memory is emptied."""
        if hasattr(self.policy, "reset"):
            self.policy.reset()

    def loads(self, load_raw, load_ok) -> np.ndarray:
        """This tick's servo-load block: J inputs (held on failed reads) + J missing flags."""
        ok = np.asarray(load_ok, bool)
        v = self.load_sign * signed_load(load_raw) / FULL
        self.load_now = np.where(ok, v, np.nan)
        self.load_held = np.where(ok, v, self.load_held)
        self.load_flag = (~ok).astype(float)
        return np.concatenate([self.load_held, self.load_flag]) if self.flags else self.load_held.copy()

    def step(self, gravity, gyro, acc_g, q, qd, command, load_raw=None, load_ok=None):
        if load_raw is None:  # (no reading at all this tick: every read failed)
            load_raw, load_ok = np.zeros(self.J, int), np.zeros(self.J, bool)
        self._load_block = self.loads(load_raw, load_ok)
        return super().step(gravity, gyro, acc_g, q, qd, command)

    def observation(self, gravity, gyro, acc_g, q, qd):
        o = super().observation(gravity, gyro, acc_g, q, qd)  # base, phase, duck, run target (the last 3)
        obs = np.concatenate([o[:-3], self._load_block, o[-3:]])
        if obs.shape[0] != self.n_in:
            raise ValueError(f"built {obs.shape[0]} inputs, the policy takes {self.n_in}")
        return obs


def check(folder=HERE, policy=None) -> dict:
    """Replay the simulator's recording: the same sensor readings must give the same observations, actions and servo targets."""
    folder = pathlib.Path(folder)
    g = json.loads((folder / "balance_golden.json").read_text())
    ctl = Controller(folder, policy, load_sign=g["load_sign"])
    obs_err = act_err = tgt_err = 0.0
    for s in g["steps"]:
        if s.get("reset_memory"):
            ctl.reset_memory()
        tg = ctl.step(s["gravity"], s["gyro"], s["acc_g"], s["joint_angles"], s["joint_speeds"], s["command_after"], s["load_raw"], s["load_ok"])
        obs_err = max(obs_err, float(np.abs(ctl.last_obs - np.array(s["observation"])).max()))
        act_err = max(act_err, float(np.abs(ctl.action - np.array(s["action"])).max()))
        tgt_err = max(tgt_err, float(np.abs(tg - np.array(s["targets"])).max()))
    # the network alone: the recorded observations straight in (the memory fed back, reset where the recording reset it)
    net = ctl.policy
    net.reset()
    net_err = 0.0
    for s in g["steps"]:
        if s.get("reset_memory"):
            net.reset()
        net_err = max(net_err, float(np.abs(np.asarray(net(np.array(s["observation"])), float) - np.array(s["action"])).max()))
    tol = {"observation": 1e-4, "action": 1e-4, "target_rad": 1e-4, "network": 1e-5, **g.get("tolerance", {})}
    return {"steps": len(g["steps"]), "network_max_diff": net_err, "observation_max_diff": obs_err, "action_max_diff": act_err,
            "target_max_diff_rad": tgt_err, "ok": net_err < tol["network"] and obs_err < tol["observation"] and act_err < tol["action"]
            and tgt_err < tol["target_rad"]}


if __name__ == "__main__":
    if "--check" in sys.argv:
        r = check()
        print(json.dumps(r), "ok" if r["ok"] else "MISMATCH")
