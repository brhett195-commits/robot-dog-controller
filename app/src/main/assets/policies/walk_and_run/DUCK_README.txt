Duck-recipe walker: running it on the robot
===========================================

This policy doesn't walk on its own: it corrects a reference motion. The robot's computer needs, every 20 ms:

  1. the reference pose for the command and the gait phase   (reference.json: a few curve numbers per joint)
  2. the policy's correction                                  (policy.onnx)
  3. a low-pass filter on the correction, then pose + correction -> the 12 servo targets

duck_controller.py does exactly that with numpy; port it or run it as it is (Python + onnxruntime on a laptop or a Pi).

First, check your port against the simulator:

    python duck_controller.py --check        ->  {"steps": 240, ...} ok

It replays duck_golden.json (240 control ticks recorded in the simulator) and must reproduce every observation and every
servo target. Do this before the legs are powered.

What to feed it (duck_config.json has the joint order, limits and timing):
  - gravity direction, gyro and accelerometer in the IMU's own axes (imu_frame says which axes the policy expects);
  - the 12 joint angles and speeds as the servos report them (read the bus once per tick);
  - the command: forward m/s, sideways m/s (+ left), turn rad/s (+ left).

What comes out: 12 joint targets in radians, in "joints" order. Convert them with your servo setup (Build -> Joints & servos
-> the servo setup sheet: centre, direction, 4096 steps per turn) and send them every tick, with the servos' own speed and
acceleration limits switched off.

The servo numbers this policy was trained on are in duck_config.json "servo_model". If "source" still says "datasheet +
estimates", the real servo hasn't been measured yet (docs/duck_recipe/MOTOR_ID.md): expect the first real steps to need it.

Walk-to-run packages (duck_config.json "run" is not null; reference.json "rates" is a list)
------------------------------------------------------------------------------------------
One policy from a slow walk to a fast trot ("run"). Give the command you want, e.g. the slider's speed for W and the top
forward speed (duck_config.json top_speeds.forward_m_s) for "run"; never ramp it yourself, the controller does:
  - the gait's step rate follows the speed (reference.json "rates": one per motion, blended like the curves) for the gait
    clock and for reading the reference ahead by lead_s;
  - the forward speed changes no faster than run.accel_m_s2 (speeding up / braking, gentler at speed), so letting go of
    W from a run slows it down over about half a second;
  - while the IMU says it's tipping (run.ease: tilt or roll / pitch rate past the limits) the speed eases to half, then
    back;
  - the asked (target) command is the policy's last 3 inputs.
The golden test of these packages (420 ticks) includes a speed-up to the top speed, a knock that eases it off, turning at
speed and braking to a stop. Older walk packages (no "run") behave exactly as before with this file.
