# Robot dog controller

<p>
  <img src="media/dog-walk.gif" width="32%" alt="The robot dog walking on a hardwood floor">
  <img src="media/dog-getup.gif" width="32%" alt="The robot dog getting back up after being pushed over">
</p>

Walking on hardwood, and getting back up by itself after I push it over.

Android app that walks my robot dog with policies I trained in my own MuJoCo-based simulator ([showcase](https://github.com/brhett195-commits/rl-robot-sim)). The phone rides on
the dog: its IMU goes in, the policy (ONNX) runs on the phone, and joint commands go out to 12 ST3215-HS bus servos
on two Waveshare Bus Servo Adapters (CH343, 1 Mbaud) through a USB-C hub.

You drive it from a browser. The phone serves the page on port 8081 (the address is on the phone's screen, or run
`adb forward tcp:8081 tcp:8081` and open http://localhost:8081). `scripts/localhost.sh` keeps that forward alive
when wireless adb keeps dropping it.

Videos of it walking and getting back up after a push are on [rhettbrewer.dev](https://rhettbrewer.dev).

## In simulation

Two of the trained policies side by side in my simulator: a faster one (left) and a steadier one (right).

<img src="media/sim-run-forward.gif" width="640" alt="Simulated robot dog running forward, two policies side by side">

<img src="media/sim-walk-half-speed.gif" width="640" alt="Simulated robot dog walking at half speed, two policies side by side">

<img src="media/sim-turn-left.gif" width="640" alt="Simulated robot dog turning left, two policies side by side">

Running forward, walking at half speed, and turning left.

## Policies

Each folder in `app/src/main/assets/policies/` is one policy, and the page lists them all: plain walking, walk and
run, walk and get up after a fall, versions trained for carpet, hardwood and rubber feet, and a balance policy that
reads every servo's load and catches side pushes.

A folder holds `policy.onnx`, the Python controller it was trained with (`duck_controller.py` and friends), its
config, a reference motion, and a golden recording from the simulator. `PAGE_NOTES.txt` is what the page shows
under the policy's name.

A policy only gets to power the legs after its golden test passes on the phone: the recording is replayed through
the Kotlin port with the real network, and observations have to match within 1e-4 and targets within 1e-3 rad.

The Kotlin port for each policy is picked by the SHA-256 of its Python controller (`policy/PolicyPackage.kt`,
`ControllerPorts`). A new policy with the same controller file just works. One with a different controller shows
"no port" on the page until someone ports it and registers the hash.

## Code

| Path | What's there |
|---|---|
| `app/.../policy/` | Controller ports (line for line with the Python), golden replay, ONNX |
| `app/.../servo/` | STS bus-servo packets, per-board exchanges, both boards, USB |
| `app/.../imu/` | Phone IMU |
| `app/.../control/` | The supervisor: stand, run, and every stop condition |
| `app/.../web/` | The control page and WebSocket |

## Tests

- `./gradlew testDebugUnitTest`: golden replay for every policy with the recorded actions, servo packet bytes, and
  the supervisor's stops.
- `./gradlew connectedDebugAndroidTest`: the golden test with the real `policy.onnx`, on the phone.
