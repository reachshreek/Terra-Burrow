# Halo bunny hop simulation

MuJoCo model of the Halo bunny, built from the BOM, for checking whether it
can hop, how far it goes, how well it steers, and whether it lands upright.

## Setup

```sh
python3 -m venv .venv
.venv/bin/pip install -r sim/requirements.txt
```

## The robot

**`bunny_v2` (the default): the robot as built.** From the CAD ("Jumping Robot Version 2") and the
parts list: all four legs wind-and-latch. Each leg has a winding module (a TD-8135MG turns a gear train
into a rack that loads two airsoft springs on 6 mm aluminium guide tubes; one "brake" latch at the end of
the rack), an MG90D trips the latch, the IMU is an LSM6DS3, and Pololu 1404 switches sense the rear feet.

| What changed | In the sim |
|---|---|
| Front legs wound and latched too | Built like the rear legs (spring at the hip, pawl, sear), `front_latch_spring_stiffness` |
| One latch point per leg | One ratchet tooth: every hop is full wind (no height loop) |
| TD-8135MG: PWM, no position feedback | Commands land on 50 Hz PWM frames; legs wind until a "latch engaged" switch (Pololu 1528) closes |
| No front hip servo or shoulder swing | Front lead = front sears trip early (`FRONT_LATCH_LEAD`); no Raibert speed/attitude loops |
| LSM6DS3 | Datasheet noise (7 mdps/√Hz, 180 µg/√Hz) and ±40 mg accelerometer offset (`hardware.IMUS`) |

Tuned on 24 randomized robots × 3 full hops: **rear 10 + front 7 N·m/rad, all four sears together: 99%
upright, 43 cm**; bounding 10 hops: 3/36 falls at 29 cm/s (the old design: 35 cm/s; the TD-8135MG winds
slower, 0.91 s against 0.62 s). It's touchy: firing the front 10 ms early drops it to 42%, front springs of
5 N·m/rad to 38%, no front spring falls every time, and rear 13 peaks at 75%.

Tried on bunny_v2 and removed, because neither helped (72 hops or 36 bounds per setting):
- **Landing posture:** choosing in flight when each winder reels its leg back in (front legs left out to
  catch a predicted nose-down landing). Best case rear 13: 69% against 64%, inside the noise; rear 10 got
  worse. The winders are too slow to change leg length much in a 0.3 s flight.
- **Launch gate:** relaunching only once the body's pitch rate is below 60…5°/s. No change at all: winding
  takes ~0.9 s, so the body has long settled by launch.
- Matching the four sears' trip times (or Pico timers) didn't help rear 13 either. Its falls are mechanical:
  the front springs have to grow with the rear (rear 13 + front 8: 16/36 bounding falls; + front 7: 24/36).

Placeholders, measure these: the TD-8135MG (no datasheet found; set to 35 kg·cm, 0.15 s/60°, 62 g from the
nearest TianKongRC models), the airsoft springs' rate (to give 10 N·m/rad at the rear hips and 7 at the
front, each leg's two springs need k = k_θ / (2 r²) for a lever arm r from rack to hip: 10 N·m/rad on
a 3 cm arm is 5.6 N/mm per spring), the winding modules' mass (70 g each, guessed), and the leg geometry
(the CAD has the modules but no legs yet, so the legs are the old design's). The Python firmware mock
(`run_firmware.py`) still runs the old design.

**`latch_tethered_front`**, the earlier design, which all the results below were run on: wind-and-latch
rear legs (an ST3025 winds a spring through a cord, a ratchet pawl holds it, an MG90D trips the sear), two
servo-driven front legs on RC shocks, power down a tether. Earlier designs (direct-drive rear legs, spring
assist, passive front legs, battery) and the scripts that only they used were removed; they're in git history.

**`piston_hop.py`: the piston-leg redesign (CAD 11-29), hopping in place.** Each leg is a rack on a rod pointing
straight down; the TD-8135MG winds it in through three gears against the spring until a latch catches the notch,
and all four sears trip together. Standalone (not on the hinge-leg controller stack): the sequencer only reads the
IMU (free fall, touchdown spike, steady 1 g) and the latch state. Legs are centered on the COM: the old hip and
shoulder spots sit 2.3 cm ahead of it, and four equal pushes there pitch the body 23° by the apex.

Flat feet matter most: the CAD's 50 x 20 mm foot blocks (now the default) against 12 mm balls, 8 cm stroke,
legs 15 x 12 cm apart: 24/24 upright against 6/24. Front-to-back spacing next: 9 cm apart falls about half the
time at any stroke, 15 cm holds 24/24 up to 8 cm of stroke (52 cm hops; `--spacing 0.15 --stroke 0.08 --trim`).
Side-to-side 9 cm is enough (6 cm: 11/24).

The older runs below used 12 mm ball feet and legs 15 x 12 cm apart
(24 randomized robots x 5 hops, ±10% springs, ±1 cm COM, MG90D trip-time spread, 10 cm stroke):

| Spring per leg | Rise | Finished upright | With Pico-timer sear trim |
|---|---|---|---|
| 600 N/m | 47 cm | 6/24 | 6/24 |
| 1000 N/m (M140 estimate), 10 cm | 81 cm | — | 1/24 |
| 1000 N/m, 6 cm | 29 cm | — | 22/24 |
| 1000 N/m, 5 cm | 21 cm | — | 24/24 |
| 400 N/m | 30 cm | — | 14/24 |
| 300 N/m | 23 cm | 16/24 | 20/24 |
| 200 N/m | 15 cm | 22/24 | 23/24 |

The legs need to be caught on landing: free spring legs bounce like a pogo stick and tip over every time
(`--free-legs`). The default re-arms the latch pawl onto the rack teeth in free fall, so a leg can be pushed
in but not spring back out. Placeholders, measure these: stroke (10 cm, read off the CAD screenshot), spring rate,
leg spacing (±7.5 x ±6 cm), rack + foot mass (40 g), gearing (1.5:1 onto a 20 mm pinion).

## Files

| File | What it does |
|---|---|
| `part_masses.csv` | Mass and position for every BOM line (keyed by BOM ID). **Most masses are estimates.** Replace them with weighed values as parts arrive. |
| `config.py` | Geometry, servo specs, spring, ratchet and release-servo values. |
| `build_model.py` | BOM + part masses + config → `bunny_latch_tethered_front.xml`. Warns if a BOM line has no mass entry. |
| `bunny_controller.py` | **The controller.** `BunnyController`'s control laws on top of the baseline: front-lead feedforward, steered bounding, Raibert-style height / speed / attitude loops. See "Controller" below. |
| `controller/` | The machinery under it, run once per 200 Hz tick as `outputs = controller.update(inputs)`. `interface.py`: Inputs, Outputs, commands, `HopPlan`, `HopRecord`. `estimator.py`: attitude filter and launch-to-landing velocity. `legs.py`: rear latch (wind/unwind/fire/re-arm) and front-leg phase logic (push, tuck, reach, stance). `baseline.py`: `BaselineController`, the hop and bounding sequencing with no control laws, and the hooks `bunny_controller.py` overrides. `bound_model.py`: the steering model (fit from the bound map, inverted by brute force). |
| `hardware.py` | The robot's parts between controller and physics, no decisions: MPU-6050 (bias, noise, mounting error, range), ST3025s on the bus (command latency, their own encoder-based position loops via `servo.py`), MG90D release servos on the PCA9685 (PWM frames + travel time), the ratchet and pawl, foot switches. |
| `servo.py` | ST3025 model: position control limited by the torque-speed line, running on its own 12-bit encoder (differenced speed, deadband, 1 kHz loop, proportional only). The host only sees the position it reports over the bus. |
| `legs.py` | Latch sizing helpers: spring energy, pawl force, winder gearing, wind-up time. |
| `hop.py` | `Bunny` = model + hardware + controller, ticked together (`controller_class=BaselineController` for no control laws). `simulate_hop` sends one `HopCommand` and reports distance, direction, turn, flight time, tilt and current. |
| `sweep.py` | Hop map: every command × randomized uncertainty → `results/hop_map_<design>.{csv,png}` (characterization only; the controller doesn't use it). Also `make_uncertain_bunny`, the randomized robot every script uses. |
| `bound_map.py` | Bound map: randomized robots bound with a random command every hop; each hop measured launch to next launch → `results/bound_map_<design>.csv`. The steered-bounding model is fit from it. `--spring` for stiffer springs. |
| `watch.py` | Watch it: live 3D window (`--live`, with live graphs of pitch, height, heading and speed plus a stats panel from `live_plots.py`; `--no-plots` to hide) or GIF, single hop / one at a time / bounding, any spring. `--no-controller` for the "before"; `--preset before_after` for both side by side. `--no-hud` hides graphs, stats and viewer panels; `--garden` dresses the scene as a mystical garden (`garden.py`: looks only, physics unchanged). |
| `piston_hop.py` | The piston-leg redesign: four straight spring legs fired together, hopping in place. `--k`, `--stroke`, `--offset` (legs off the COM), `--trim`, `--free-legs`, `--live` (`--seed` picks the robot). |
| `level2_big_hops.py` | Level 2: stiffer latch springs (bigger hops), with and without the control laws. → `results/level2_big_hops.txt` |
| `level3_bounding.py` | Level 3: bounding vs one hop at a time, with and without the control laws. `--spring`. → `results/level3_bounding*.txt` |
| `controller_eval.py` | Scores `bunny_controller.py` against the baseline on big single hops and bounding, with the release servos on the PCA9685 and on Pico timers. → `results/controller_eval.txt` |
| `raibert_eval.py` | Raibert loops on the front-swing design vs the current controller: falls, speed and height at springs 10 and 13, and the loops tracking targets hop by hop. → `results/raibert_eval.txt` |
| `agility_eval.py` | Agility: straight bounding speed, time to turn 90° and 180°, and a ±30° slalom, baseline vs BunnyController (steered bounding). `--spring 10`. → `results/agility_eval*.txt` |
| `firmware/` | **The robot's firmware, written as it would be flashed.** `main.py`: boot (gyro calibration), then the 200 Hz loop read → convert → `controller.update` → convert → write → sleep. `drivers.py`: raw counts/ticks/pulses/pins ↔ physics units. `robot_config.py`: the wiring and calibration sheet. Talks only to a Hal. See "Firmware dev environment" below. |
| `sim_hal.py` | The simulated robot as the firmware sees it: raw MPU-6050 counts, ST3025 encoder ticks (with occasional read timeouts), release-servo pulse widths, active-low bouncing foot switches, a µs clock whose `sleep_until_us` runs the physics, one-shot timers, and a serial link to the host. |
| `run_firmware.py` | Runs `firmware/main.py` on a simulated robot, with a host that sends it serial commands and a mocap that scores them. `--no-controller` too. |

## What the robot knows

The controller (`bunny_controller.py` + `controller/`) never reads the simulator's true state; everything
reaches it through `Inputs`. The true state is only used to move the physics and, in the scripts, to score
what happened, the way a motion-capture rig would. Each `Bunny(sensor_seed=...)` is a different physical
robot: its own IMU errors, release-servo speeds, PWM phase and command latencies.

## Commands

```sh
.venv/bin/python sim/piston_hop.py --k 300 --trim                # piston legs: 24 robots x 5 hops
.venv/bin/mjpython sim/piston_hop.py --live --seed 2              # watch one that falls (seed 0 stays up)
.venv/bin/python sim/build_model.py                               # rebuild after editing the BOM, masses or config
.venv/bin/python sim/hop.py                                       # one straight hop + spring/pawl sizing
.venv/bin/python sim/hop.py 1.0 0.7 -0.02                         # left push, right push, right-leg delay (s)
.venv/bin/mjpython sim/watch.py --spring 10 --mode bound --live   # watch bounding live (macOS needs mjpython)
.venv/bin/mjpython sim/watch.py --spring 10 --mode bound --live --no-controller   # the same, no control laws
.venv/bin/python sim/watch.py --preset before_after --spring 10 --mode bound      # side-by-side GIF
.venv/bin/python sim/sweep.py                                     # hop map (~30 s)
.venv/bin/python sim/bound_map.py --spring 10                     # bound map for a stiffer spring
.venv/bin/python sim/level2_big_hops.py                           # bigger hops (~2 min)
.venv/bin/python sim/level3_bounding.py --spring 10               # bounding (~2 min)
.venv/bin/python sim/raibert_eval.py                              # Raibert loops vs the current controller (~6 min)
.venv/bin/mjpython sim/watch.py --design latch_tethered_front_swing --spring 13 --live --height 10
.venv/bin/mjpython sim/watch.py --design latch_tethered_front_swing --spring 13 --live --garden --no-hud   # showcase view
.venv/bin/python sim/run_firmware.py --do "hop 1 1 0" --do "steer 90 8"  # the firmware's main loop on a sim robot
```

## Steering knobs

- **push** (0–1): the fraction of full spring energy, set by which ratchet tooth the leg is wound to.
- **right_delay**: positive fires the left leg first and the hop veers right. ±20 ms ≈ ±15° of travel
  direction. Beyond ±20 ms it starts falling over. Commands go out on 5 ms controller ticks.
- Firing only one leg flips the bunny.

## Results so far (straight hop, full push)

1.74 kg, 17 cm rise, 31 cm forward. Usable cone (lands upright in ≥95% of randomized trials with direction
repeatable to ±10°): −19° to +18°, 9–31 cm, 50 of 81 commands (`results/sweep_log_latch_tethered_front.txt`).

Push levels are real ratchet teeth (3° apart), and moving to a lower tooth takes the controller a few
hundred ms (take the load on the cord, trip the sear, pay out, re-arm, reel back up). Each robot's two
release servos differ by a few ms, so its "straight" hop has its own consistent turn.

- **Release timing is the main limit on steering.** The release servos run off the PCA9685 at 50 Hz, so a
  release only happens at a 20 ms frame boundary, then the MG90D takes 14–22 ms (different per servo) to
  trip the sear. Driving them from Pico timer pins (`release_pwm_hz = None`) removes the frame wait.
- **Dead reckoning drifts 1–3 m within ~50 hops**, because real hops scatter around the hop-map average and
  gyro yaw drifts. Knowing where it is needs a localization sensor.

## Level 2: bigger hops (`level2_big_hops.py`)

Stiffer latch spring, everything else the same. 12 randomized robots × (straight, ±10 ms) per row, single
hops from power-up:

| Spring | Energy/leg | Pawl force | Wind time | Baseline: upright, rise, distance | BunnyController: upright, rise, distance |
|---|---|---|---|---|---|
| 7 N·m/rad (now) | 3.0 J | 216 N | 0.44 s | 100%, 16 cm, 31 cm | 100%, 17 cm, 31 cm |
| 10 | 4.3 J | 308 N | 0.62 s | 89%, 21 cm, 47 cm | 97%, 23 cm, 46 cm |
| 13 | 5.6 J | 401 N | 0.81 s | 61%, 27 cm, 62 cm | 67%, 28 cm, 62 cm |
| 16 | 6.8 J | 493 N | 1.00 s | 39%, 32 cm, 78 cm | 53%, 34 cm, 75 cm |
| 20 | 8.6 J | 617 N | 1.25 s | 19%, 39 cm, 96 cm | 39%, 42 cm, 95 cm |

The control laws help most from spring 10 up, but past ~13 the body pitches 40–60° in flight and neither
holds. After a few calibration hops `controller_eval.py` gets 86% at spring 13.

## Level 3: bounding (`level3_bounding.py`)

Ten straight hops, 12 randomized robots per row. Bounding relaunches as soon as the legs are wound and
both rear feet are down (30 ms). Speeds average the runs that didn't fall.

| Spring, controller | One at a time | Bounding |
|---|---|---|
| 7, baseline | 18 cm/s, 0/12 fell | 36 cm/s, 0/12 fell |
| 7, BunnyController | 18 cm/s, 0/12 fell | 31 cm/s, 0/12 fell |
| 10, baseline | 21 cm/s, 4/12 fell | 38 cm/s, 5/12 fell |
| 10, BunnyController | 25 cm/s, 2/12 fell | 35 cm/s, **1/12 fell** |
| 13, baseline | 29 cm/s, 12/12 fell | 66 cm/s, 12/12 fell |
| 13, BunnyController | 31 cm/s, 7/12 fell | 34 cm/s, 6/12 fell |

Bounding about doubles ground speed. At spring 7 the control laws cost ~15% of bounding speed (the front lead,
and the ramp that was in place when this table was made); at 10 they're what keeps it upright. At 13 it still falls in half
the runs: going further needs hardware (more front-leg authority, a tail, lower centre of mass) or a landing
controller that does more than level.

Proposed BOM rows for the latch design are in `../BOM changes - wind and latch.csv`.

## Agility: steered bounding (`agility_eval.py`, `bound_map.py`)

`BoundCommand(heading_deg=...)` (or `STEER` over serial) bounds toward a heading (law 2 below). Each
landing: `turn = clip(heading - yaw, ±20°)`, teeth and release timing chosen from a model fitted on
bounding hops (`bound_map.py`); once the teeth are wound, the release timing is re-chosen at launch
from the yaw measured then. A new BoundCommand mid-bound takes over without stopping. Bounding hops
steer differently from standing hops (push mismatch turns the body the *other* way), hence the bound
map. The model leaves ~10° of per-hop turn scatter, which the heading loop corrects on the next hop.

12 unseen robots, same BoundCommands to both (the baseline ignores the heading):

| | spring 7, baseline | spring 7, bunny | spring 10, baseline | spring 10, bunny |
|---|---|---|---|---|
| straight bound: speed, s/hop (falls) | 37.2 cm/s, 0.81 (0) | 30.3 cm/s, 0.90 (0) | 40.2 cm/s, 1.04 (6) | 35.0 cm/s, 1.10 (1) |
| turn 90°: time (falls, gave up) | 14.3 s (0, 5) | **4.7 s** (0, 1) | 12.6 s (11, 0) | 11.1 s (1, 1) |
| turn 180°: time (falls, gave up) | 19.5 s (0, 8) | **9.5 s** (0, 1) | 12.0 s (11, 0) | 11.1 s (3, 2) |
| ±30° slalom: heading error, speed (falls) | 53° rms, 35 cm/s (0) | **31° rms**, 20 cm/s (0) | 61° rms, 39 cm/s (8) | **37° rms**, 18 cm/s (1) |

The baseline only "turns" by drifting, so its turn times are the robots that happened to drift the
right way. The slalom flips the order every 3 hops, faster than ~20°/hop can follow, so it's a stress test.

## Controller (`bunny_controller.py`)

`BaselineController` (`controller/baseline.py`) runs the same machinery with none of these laws: every
hop exactly as commanded, front legs pushing with the rear and holding their stance angle (no leveling), no
steering. That's the "before" for `--no-controller`. The machinery both share: the servos' own position loops,
the attitude estimator, and the rear-latch and front-leg state machines.

1. **Front-lead feedforward.** The front legs push `FRONT_LEAD` (now 50 ms; the tables here were run at 30 ms with a bounding ramp) before the rear releases.
   Step test: upright with a 0 / 15 / 30 ms lead was 100/100/100% at spring 7, 100/100/94% at 10,
   and 31/94/75% at 13.
2. **Steered bounding.** A heading loop, one correction per bound hop (see "Agility" above).
3. **Raibert-style three-part control** (needs the front shoulder swing, below). Marc Raibert's hopping
   controller splits hopping into three loops; here each runs once per hop or every tick:
   - **Height:** "flight-time height" from the IMU, `h = g T² / 8` (it lands crouched, lower than it took
     off, so this reads a few cm above the torso's true rise at spring 13); next push
     `+= HEIGHT_GAIN · (h* − h)` (`BoundCommand.height_cm`). Works on either design.
   - **Speed:** forward speed at liftoff, from the accelerometer integrated over the push (zeroed at each
     launch: landings spike past the IMU's 16 g range); next launch's front-foot placement
     `+= SPEED_GAIN · (v* − v)` (`BoundCommand.speed_cm_s`). Feet further forward at launch = faster,
     ~0.8 cm/s per degree. It only works upward from 0°: feet back past −5° tipped spring-13 robots
     over, so to go slower ask for a lower height.
   - **Attitude:** in flight the front feet are placed `SWING_TOUCHDOWN_DEG` (28°) forward for the
     landing; after touchdown the shoulder servos torque the body level through the planted feet,
     `swing = base + ATTITUDE_KP · pitch + ATTITUDE_KD · pitch_rate`. Only during the landing: run
     through the push, it fought the launch and killed the hop.

   Most of the gain is the landing placement: feet 15° forward alone took spring-10 bounding on the
   swing design from 5/12 falls to 0/24. `raibert_eval.py` (36 robots, `results/raibert_eval.txt`):

   | Bounding 10 hops | Falls, spring 10 | Falls, spring 13 | Ground speed, spring 13 |
   |---|---|---|---|
   | Current design, laws 1–2 | 1/36 | 16/36 | 42 cm/s |
   | Front swing + Raibert, no targets | 0/36 | 2/36 | 28 cm/s |
   | ...+ 10 cm height target | 0/36 | **1/36** | 21 cm/s |

   The cost is speed: the feet-forward landing brakes every hop and the swing adds 200 g. The loops
   track: a 9 cm height target settles from 13.4 cm in ~4 hops; a 100 cm/s speed target from 93 in ~6.
   Watch it: `watch.py --design latch_tethered_front_swing --spring 13 --live --height 10` (the stats
   panel shows each loop's last measurement against its target).

Touchdown for the `HopRecord` needs 3.5 g (`RECORD_TOUCHDOWN_G`) or a foot switch: reeling the rear legs in
mid-flight jolts the body 1.8–2.4 g, which at the old 1.8 g threshold ended most flights early (hop heights
of 0–6 cm in the stats). The front legs' reach → stance switch still uses 1.8 g: raising it too made
spring-13 bounding on the swing design worse (2/36 → 6/36 falls).

**Front shoulder swing (`latch_tethered_front_swing`, `front_swing=True`).** The front knee linkage keeps
each foot straight under its hip, so the front legs can only change length, not place a foot. This adds a
fore/aft hinge at each shoulder (range ±30°, + = foot forward), driven by another ST3025 (HAL2-068, 85 g
each, on the bus with the others) through a printed bracket and bearing (HAL2-069, 15 g), which then
carries the front hip servo. +200 g total (1737 → 1937 g). The shoulder servo has to hold the landing:
the front foot takes the landing ~9 cm below the shoulder.

`controller_eval.py`, 12 randomized robots the maps never saw:

| Test | Baseline | `bunny_controller` |
|---|---|---|
| Big hops, spring 10, upright (PCA / Pico) | 96% / 92% | **98% / 100%** |
| Big hops, spring 13, upright (PCA / Pico) | 75% / 78% | 77% / **85%** |
| Bounding 10 hops, spring 10, runs that fell (PCA / Pico) | 6/12 / 10/12 | **1/12 / 1/12** |
| Bounding 10 hops, spring 13, runs that fell (PCA / Pico) | 12/12 / 12/12 | **8/12 / 9/12** |

Removed to keep the controller small, or because they didn't help: aiming single hops at a landing spot (a fitted feedforward; ≈2 cm / 3–4° vs ≈5 cm / 9°),
planning each bound hop at the previous launch so the winders reel straight to its teeth (0.87 → 0.82 s
a hop), keeping teeth a landing folded the leg onto, holding the rear legs straighter to catch landing
energy (the landing adds only 1–2° of fold; the front shocks take most of it), an IMU launch gate for
bounding (no fewer falls), an integral loop on liftoff pitch rate, a per-robot release-mismatch integral
term, and front-leg reach scheduled from predicted landing pitch.

`release_pwm_hz = None` in a design means the release servos run straight from Pico timer pins, so the
controller can schedule each release to sub-millisecond precision (`Outputs.release_delay`). With this
controller it didn't beat the PCA9685; it matters if you want to trim timing per robot.

Fixed along the way: the attitude estimate used to start from a single accelerometer sample, which could
catch the bunny mid-bounce and start tens of degrees off; the front legs would then "level" it over. It
now waits for 0.1 s of stillness and averages. Commands wait (`status == "starting"`) until it's ready.

## Firmware dev environment (`firmware/`, `sim_hal.py`, `run_firmware.py`)

Develop the robot code the way it runs on the robot: `firmware/main.py` owns the main loop and
only ever sees raw numbers, through a `hal` object. In the sim that's `sim_hal.SimHal`; on the
robot it would be a Pico 2 class with the same calls wrapping the real drivers.

```
firmware/main.py                      sim_hal.py (here)  /  Pico 2 Hal (robot)
  boot: calibrate gyro  ─────────────▶  hal.imu.read_raw()           MPU-6050 counts
  loop every 5 ms:                      hal.servos.read_position(id) ST3025 ticks, or None
    read + convert   (drivers.py)       hal.gpio.read(pin)           foot switch, 0 = pressed
    host command     (serial line)      hal.link.readline()/write()  USB serial
    controller.update(inputs)
    convert + write  (drivers.py) ───▶  hal.servos.write(id, ticks, torque_on)
                                        hal.pwm.set_pulse_us(ch, us) release servos
                                        hal.clock.call_later_us()    sub-tick release timing
    sleep until next tick  ──────────▶  hal.clock.sleep_until_us()   (the physics runs here)
```

What the firmware has to deal with that the old `Inputs` hid:
- The gyro has a factory offset of a few °/s: `drivers.Imu.calibrate()` averages it out at boot
  while the robot sits still, and retries if it moved. A further ±0.5 °/s creeps in as the chip
  warms up (20 s), which no boot calibration can catch.
- Servo positions are encoder ticks at the servo shaft, through each horn's zero and direction
  and the winder's gearing (`robot_config.py`). About 1 in 500 bus reads times out; the driver
  keeps the last good value.
- Foot switches are active-low and chatter for 0.5-3 ms at each make and break; the driver debounces.
- Release servos take pulse widths; the controller's sub-tick release timing becomes a one-shot timer.
- Commands arrive as text lines over serial (`HOP`, `BOUND`, `STEER`), a few ms late, and the robot
  reports `STATUS` and `HOP_DONE` lines back.

Checked against the old path (controller called directly, `hop.py`), 12 unseen robots:
bounding 10 hops at spring 10, 2/12 runs fell either way. Same robots, different random draws, so not identical.

Not modeled: how long the loop takes to run (reads and the controller take zero time here; on
the Pico, a Python controller with numpy may not fit in 5 ms: check, or port the hot parts to C),
bus bandwidth, and I2C errors. ROS 2 isn't used: the Pico can't run it, and a 200 Hz loop
belongs on the microcontroller. If you want ROS 2 on the host side later, a node that speaks
this serial protocol (or micro-ROS on the Pico) slots in where `run_firmware.Host` is.

## Things the model does not include yet

- The tether: no cable, drag or length limit is modeled.
- Spring-rate tolerance: `sweep.Uncertainty` draws ±10% per latch spring, but it isn't applied yet (the
  latch spring's rate lives in `hardware.py`, not the model), so every robot's springs are exact.
- Head and ear servo motion, which is treated as fixed mass.
- Gearbox backlash and compliance, and flex in the printed parts.
- Cord slack: after latching, the winder servo's encoder is treated as still showing the hip angle.
- The joint limit switches (HAL2-010) aren't used yet, and encoder zeros are taken as known (no homing).
- Battery or tether voltage sag under the servos' current draw.
- The servo's internal loop rate, deadband and speed filter are guesses; Feetech doesn't publish them.
- Real contact stiffness and damping for the rubber feet. Tune these against slow-motion video of a one-leg test.
