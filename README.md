# dropbear_actuators

Which motor goes in which joint of Dropbear, and why: datasheets, models, recorded demand.

[Dropbear](https://github.com/Hyperspawn/Dropbear) › [Actuators](https://github.com/Hyperspawn/myactuator-can) › **dropbear_actuators**

[![code: PolyForm Noncommercial](https://img.shields.io/badge/code-PolyForm%20Noncommercial%201.0-1f6feb)](LICENSE) [![assets: CC BY-NC-SA 4.0](https://img.shields.io/badge/assets-CC%20BY--NC--SA%204.0-8250df)](LICENSE-ASSETS)

<table><tr>
<td width="45%"><img src="docs/images/motors_new_front.jpg" alt="Which motor is where in Dropbear v2"></td>
<td width="55%"><img src="docs/images/torque_speed_legs.jpg" alt="Leg joint demand against the motors' torque-speed envelopes"><br>
<img src="docs/images/torque_speed_arms.jpg" alt="Arm joint demand against the motors' torque-speed envelopes"></td>
</tr></table>

Dropbear v2 has 22 MyActuator motors: 10 X8-120, 4 X10-200, 4 X6-60, and the 4 X8 Pros it already had at the
upper-arm twist and the wrist. This repository says which motor goes in which joint and why, with the data to check it.
`select_motor.py` replays what each joint asked for in 17 recorded motions against any motor's torque-speed envelope, and
adds whether that motor fits the joint in the CAD.

## Quick start

```bash
git clone https://github.com/Hyperspawn/dropbear_actuators && cd dropbear_actuators
pip install numpy
python select_motor.py                                   # the final build: every joint, its motor, how it copes
python select_motor.py --joint knee --motor X10-200      # one motor in one joint, motion by motion
python select_motor.py --joint "ankle B"                 # every catalogue motor in that joint, usable first
python select_motor.py --list                            # the joints and the 29 motors
```

## The final build

| Joint (count) | Motor | On the robot today | Why |
|---|---|---|---|
| Hip roll (2) | **X8-120** | not installed | one-leg stance and kicks |
| Hip yaw (2) | **X8-120** | X10 1:7 | the X10 1:7 reaches its 40 N·m peak in the motion library once hands are on |
| Hip pitch (2) | **X8-120** | CEM-60 | squats and lunges |
| Knee (2) | **X10-200** | CEM-60 | the most loaded leg motor |
| Ankle (4) | **X6-60** | X8 Pro | the X8 Pro is over its rating just walking |
| Shoulder pitch (2) | **X10-200** | X10 1:7 | reaching forward with a 1 kg hand needs all of the X10 1:7's rating; an X8-120 does not fit |
| Shoulder roll (2) | **X8-120** | X8 Pro | raising the arm sideways with a 1 kg hand needs 1.7x the X8 Pro's rating |
| Upper-arm twist (2) | X8 Pro | same | 0.45x its rating with a 1 kg hand; an X6-60 would hit the elbow motor |
| Elbow (2) | **X8-120** | X8 Pro | the 4.8x elbow linkage multiplies the load; the X10-200 does not fit the upper arm |
| Wrist roll (2) | X8 Pro | same | about 0.1x its rating |

**To buy:** 10 x X8-120, 4 x X10-200 and 4 x X6-60. At public market prices that is about $12,000 (10 x $645,
4 x ~$899, 4 x $490). That frees the 4 CEM-60s, the 4 X10 1:7s and 8 of the 12 X8 Pros.

`python select_motor.py` on the 17 recorded motions:

| Joint | Motor | Asked peak | Max speed | Past the envelope | Heat, hardest motion | CAD fit |
|---|---|---|---|---|---|---|
| Hip roll | X8-120 | 94 N·m | 24 rpm | 0 % | 0.88x (squat) | re-made brackets |
| Hip yaw | X8-120 | 52 N·m | 32 rpm | 0 % | 0.46x | re-machined plates |
| Hip pitch | X8-120 | 97 N·m | 40 rpm | 0 % | 0.83x (squat) | re-made brackets |
| Knee | X10-200 | 184 N·m | 53 rpm | 0.02 % | 0.87x (stand, crouched) | re-made brackets |
| Ankle A | X6-60 | 49 N·m | 85 rpm | 0 % | 0.77x (disco) | re-made brackets |
| Ankle B | X6-60 | 94 N·m | 120 rpm | 0.07 % | 1.09x (walk) | re-made brackets, 10 mm standoff |
| Shoulder pitch | X10-200 | 29 N·m | 85 rpm | 0.33 % (speed) | 0.14x | re-made brackets |
| Shoulder roll | X8-120 | 39 N·m | 62 rpm | 0 % | 0.38x | re-made brackets |
| Upper-arm twist | X8 Pro | 15 N·m | 109 rpm | 0 % | 0.37x | on the robot |
| Elbow | X8-120 | 90 N·m | 26 rpm | 0 % | 0.87x (side jump) | re-made brackets |
| Wrist roll | X8 Pro | 7 N·m | 59 rpm | 0 % | 0.09x | on the robot |

Two lines need reading with their context:

- **Ankle B at 1.09x** is the motion-library tracker (`lib_v4_safe`) that recorded these motions. It crouches and
  presses on the inner edges of the feet. The default walker keeps the ankles at 0.37-0.51x, cut under 0.05 % of the
  time, and the heat-aware tracker keeps every motor under 0.6x on a typical clip. Rated torque is a heat limit over
  minutes; the hardest clips last seconds.
- **Shoulder pitch past its envelope 0.33 % of the time** is speed, not torque: jumping jacks swing the arm at 85 rpm,
  and the X10-200 tops out at 80 rpm. The arm's torque never comes near the motor's rating.

The evidence behind every pick is in dropbear-wbc
[docs/ACTUATORS.md](https://github.com/Hyperspawn/dropbear-wbc/blob/main/docs/ACTUATORS.md): arms holding poses with
a hand, the dance and motion library with hands, walking and pushes, and the two leg builds compared. How each motor
was put into the CAD, with its brackets, strength and moving-parts checks, is in
[dropbear_cad](https://github.com/Hyperspawn/dropbear_cad).

## How the numbers are made

- **Envelope**, as the simulator models a motor: the peak torque, then a straight line through the rated point that
  falls to zero at the no-load speed.
- **Demand**: the torque the policy asked for (the PD torque before the motor clipped it) and the joint speed, both
  sides, every 20 ms. The motions are walk, brisk walk, the walker, lunge, squat, one leg, pick up, jump, side jump,
  jumping jacks, kick, dance step, disco, cheer, celebrate, arm circles and stand.
- **Heat**: the RMS torque over a motion against the rated torque. Above 1.0x the motor heats up within minutes.
- **Verdict**: ok = never past the envelope and at most 0.8x rated; tight = past it under 0.5 % of the time and at
  most 1.0x; over = anything more. The project's margin rules are stricter for the final pick: 0.6x rated RMS on a
  typical motion and 0.9x on the hardest.
- **CAD fit** (dropbear_cad `tools/fit_catalog.py`): each motor's turned envelope on the joint's axis, with the CAD
  motor taken out. "designed" = the brackets were re-made for it; "fits" = fits as is; "brackets" = needs bracket
  changes; "blocked" = runs into a part that cannot change.

## What's inside

```
select_motor.py                     the selector (numpy only)
data/catalog.json             26 actuators from the Hyperspawn catalogue: datasheet numbers, public prices with source
data/extra_motors.json        X8 Pro, CEM-60, X10-S2: motors Dropbear used or considered, as the simulator has them
data/datasheets/myactuator/   MyActuator drawings, curves and stall tables, as JSON
data/demand/<motion>.npz      the recorded demand: asked and delivered torque, joint speed, 22 motors, 20 ms steps
data/fit_catalog.json         every catalogue motor test-fitted into every joint of the CAD
docs/images/                  motor map, torque-speed, torque use, envelopes, line-up
```

## What this does not prove

- The demand comes from simulation: Isaac Lab, a motor twin with datasheet envelopes, friction and latency, the
  `lib_v4_safe` tracker with 1 kg hands. These are not measurements on the robot.
- The motions were recorded with the final build's motors at each joint, so the policy moved the way those motors
  let it. A much weaker or slower motor would change the motion, not only fall short of it.
- At the time of recording the elbow had an X10-200; the final pick is the X8-120, and the elbow numbers here are
  checked against the X8-120's envelope. The right elbow of the simulated plant binds (dropbear-wbc ACTUATORS.md
  section 2.4), so the right side reads high.
- Prices are public listings (retrieval date in `data/catalog.json`), not quotes.

## How it fits

Part of **Actuators** (The motors: drivers, selection, benches). Hub: [myactuator-can](https://github.com/Hyperspawn/myactuator-can). Neighbours: [myactuator-can](https://github.com/Hyperspawn/myactuator-can), [actuator-testbench](https://github.com/Hyperspawn/actuator-testbench).
The whole ecosystem: [Dropbear](https://github.com/Hyperspawn/Dropbear) (start there) · docs: [dropbear_docs](https://github.com/Hyperspawn/dropbear_docs).

## Credits

Motor data: MyActuator and CubeMars datasheets, transcribed. Prices: public store listings (source and date per motor in `data/catalog.json`). Demand: dropbear-wbc's recorded motions. Fit: dropbear_cad.

## Licence

Code: [PolyForm Noncommercial 1.0.0](LICENSE). Everything else (CAD, models, docs, images, video, data, weights): [CC BY-NC-SA 4.0](LICENSE-ASSETS). Noncommercial use, sharing and remixing are welcome; commercial use needs a license from [Hyperspawn](https://hyperspawn.co) (priyanshu@hyperspawn.co). "Dropbear" and "Hyperspawn" are trademarks: see [TRADEMARKS.md](TRADEMARKS.md).
