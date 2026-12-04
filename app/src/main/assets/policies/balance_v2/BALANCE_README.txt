Balance policy (walk + run + balance): running it on the robot
===============================================================

One policy walks, runs (the fast trot) and catches side pushes. It is the walk-to-run loop (duck_controller.py, unchanged)
with three differences:

  1. it has a memory: policy.onnx takes obs [1, n_in] and h [layers, 1, size] and gives actions [1, 12] and h_out; feed
     h_out back as the next tick's h. Zeros at Start, after a fall, after a get-up, after it was picked up and put down;
  2. it reads every servo's Present Load register (address 60 = 0x3C, 2 bytes, bit 10 = direction) every tick, plus a
     "missing" flag per servo (1 = this tick's read failed: keep the last good value);
  3. the observation is base, phase, duck, servo load (12 values + 12 flags), run target: robot_config.json "balance"
     "layout" has the sizes and offsets.

balance_controller.py does all of it with numpy + onnxruntime; port it (it builds on duck_controller.py's Controller).

First, check your port against the simulator:

    python balance_controller.py --check     ->  {"steps": ..., ...} ok

It replays balance_golden.json (ticks recorded in the simulator: standing, a side push standing, a memory reset, a walk, a
side push walking, the top speed, braking, turning) and must reproduce every observation, action and servo target
(< 1e-4). Do this before the legs are powered. The golden's load words were made with its own "load_sign": replay them with
those signs; on the robot use your servo map's.

Each tick:

    targets = controller.step(gravity, gyro, acc_g, joint_angles, joint_speeds, command, load_raw, load_ok)

  - gravity, gyro, acc_g in the IMU's own axes, joints in "joints" order, command m/s, m/s, rad/s (as duck_controller.py);
  - load_raw: the 12 raw words read from address 60 (low byte | high byte << 8), "joints" order;
  - load_ok: 12 booleans, False where that servo's read failed this tick.

Read the servos once per tick (a sync read of addresses 56..70 per bus gives position, speed and load in one packet) and run
the policy straight after: the policy was trained with each load reading 1-20 ms old.

What comes out: 12 joint targets in radians, "joints" order, sent every tick with the servos' own speed and acceleration
limits off (0), as for the walk.

Safety: tipped over (gravity z > -0.5) -> torque off; a servo silent for 0.2 s or the IMU stale -> stop (stand still,
send nothing new); after any stop, zero the memory before the next Start.
