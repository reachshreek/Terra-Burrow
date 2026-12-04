"""Piston-leg bunny (CAD 11-29): four straight spring legs that all fire at once, hopping in place.

Each leg (one per corner, pointing straight down) is a rack on a rod. The TD-8135MG winds it up
through a servo gear -> second gear -> main gear onto the rack, compressing the spring between the
foot and the housing, until a latch catches the rack's notch. Tripping all four latches together
fires the robot straight up. After landing the robot winds all four legs again and repeats.

This is separate from the hinge-leg sim (hop.py / controller/): no steering, no forward hop.
The sequencer below only uses the IMU accelerometer (touchdown spike) and the latch state, like
the firmware would; the true state is only used for scoring.

Run:  python sim/piston_hop.py                  (24 randomized robots x 5 hops, prints a summary)
      python sim/piston_hop.py --k 800 --hops 3 (another spring rate, N/m per leg)
      mjpython sim/piston_hop.py --live         (watch one robot; macOS needs mjpython)
"""

import argparse
import math
from dataclasses import dataclass

import mujoco
import numpy as np

from build_model import build_options, inertial_xml, parts_by_body, read_part_masses, LumpedBody
from config import DESIGNS, PART_MASSES_CSV, BunnyDesign
from hardware import RELEASE_JITTER, RELEASE_TRAVEL_TIME

G = 9.81
TOUCHDOWN_G = 3.5  # same threshold as controller/baseline.py RECORD_TOUCHDOWN_G
SETTLE_TIME = 0.25  # s of steady 1 g before winding


@dataclass
class PistonLeg:
    # Placeholders read off the CAD screenshot (~0.33 mm/px against the 249 mm part length). Measure these.
    stroke: float = 0.10  # m, rack travel from latched to fully extended
    extended: float = 0.20  # m, leg mount to foot center at full extension
    # Lancer Tactical M140 airsoft spring (listing: 178 mm x 12.7 mm, 20 g). Rate not published; from its mass and
    # ~40 coils: ~1.5 mm wire, 0.6-1.5 N/mm (irregular pitch: stiffens as it closes). Solid ~61 mm, so <=11 cm stroke.
    spring_k: float = 1000.0  # N/m per leg, one spring: measure it
    preload: float = 0.0  # m, spring still compressed at full extension
    moving_mass: float = 0.04  # kg, rack + foot (guess)
    rack_friction: float = 3.0  # N·s/m, slide damping (guess)
    pinion_radius: float = 0.020  # m, main gear on the rack (~43 mm tip diameter in the CAD)
    gear_ratio: float = 1.5  # servo turns per main-gear turn (servo gear -> second -> main, counted off the CAD)
    foot_half: tuple = (0.020, 0.030, 0.005)  # m, foot half-size: 40 front-back x 60 across (center spacing minus the measured 85 / 31.7 mm gaps) x 10 thick
    # Leg mounts: a rectangle centered on the robot's center of mass (body frame, right side mirrors y).
    # Off-center = the four equal pushes pitch the body: 2.3 cm off (the old hip/shoulder spots) = 23° in flight.
    half_length: float = 0.0625  # m, COM to front/rear legs (Assembly 3: leg centers 125 mm apart)
    half_width: float = 0.0457  # m (Assembly 3: leg centers 91.4 mm apart)
    mount_z: float = -0.03
    body_half: tuple = (0.100, 0.0875, 0.05)  # m, body box half-size: 200 long x 175 wide (CAD) x 100 tall (guess)
    com_offset_x: float = 0.0  # m, legs' center ahead of the COM (to test build error)


MOUNTS = {"rear_left": (1, 1), "rear_right": (1, -1), "front_left": (0, 1), "front_right": (0, -1)}


def mount_pos(leg: PistonLeg, name, com_x):
    rear, side = MOUNTS[name]
    x = com_x + leg.com_offset_x + (-leg.half_length if rear else leg.half_length)
    return (round(x, 5), side * leg.half_width, leg.mount_z)


def torso_body(design: BunnyDesign, leg: PistonLeg):
    """The whole robot from part_masses.csv lumped onto the torso, minus the four racks+feet that move."""
    bodies = parts_by_body(read_part_masses(PART_MASSES_CSV), build_options(design))
    total = sum(b.mass for b in bodies.values())
    torso = bodies["torso"]
    mass = total - 4 * leg.moving_mass
    # shortcut: the old leg parts' mass is spread like the torso's; fine until the CAD has real masses
    return LumpedBody(mass, torso.center_of_mass, torso.inertia * mass / torso.mass), total


def build_xml(design: BunnyDesign, leg: PistonLeg):
    torso, _ = torso_body(design, leg)
    crouched = leg.extended - leg.stroke
    start_z = crouched + leg.foot_half[2] - leg.mount_z + 0.001
    legs, latches, motors = [], [], []
    for name in MOUNTS:
        # Slide q = extension from the latched position: 0 = wound, stroke = fully out.
        legs.append(f"""
      <body name="leg_{name}" pos="{' '.join(map(str, mount_pos(leg, name, torso.center_of_mass[0])))}">
        <geom type="cylinder" fromto="0 0 0 0 0 0.06" size="0.012" rgba="0.55 0.7 0.85 1" mass="0"/>
        <body name="rack_{name}" pos="0 0 {-crouched}">
          <joint name="slide_{name}" type="slide" axis="0 0 -1" range="0 {leg.stroke}"
                 stiffness="{leg.spring_k}" springref="{leg.stroke + leg.preload}" damping="{leg.rack_friction}"
                 solreflimit="0.002 1"/>
          <inertial pos="0 0 0" mass="{leg.moving_mass}" diaginertia="1e-5 1e-5 1e-6"/>
          <geom type="capsule" fromto="0 0 0 0 0 {crouched + 0.02}" size="0.004" rgba="0.8 0.5 0.4 1"/>
          <geom name="foot_{name}" type="box" size="{' '.join(map(str, leg.foot_half))}" rgba="0.2 0.2 0.2 1"/>
        </body>
      </body>""")
        latches.append(f'    <joint name="latch_{name}" joint1="slide_{name}" polycoef="0 0 0 0 0" solref="0.002 1"/>')
        # Velocity actuator with kv = F_stall / v_free: force = F_stall (1 - v / v_free), the servo's torque-speed
        # line, integrated implicitly (a hand-rolled force cap on a 40 g rack blows up at this timestep).
        motors.append(f'    <velocity name="winder_{name}" joint="slide_{name}" kv="1" forcerange="-1e4 1e4"/>')
    return f"""<mujoco model="piston_bunny">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="{design.timestep}" integrator="implicitfast" cone="elliptic"/>
  <visual><global offwidth="1280" offheight="720"/></visual>
  <asset>
    <texture name="grid" type="2d" builtin="checker" rgb1="0.25 0.27 0.3" rgb2="0.3 0.32 0.35" width="512" height="512"/>
    <material name="grid" texture="grid" texrepeat="20 20"/>
  </asset>
  <default>
    <geom contype="2" conaffinity="1" condim="3" friction="0.1 0.005 0.0001" solref="0.004 1" solimp="0.9 0.95 0.001"/>
  </default>
  <worldbody>
    <light pos="0 0 3" dir="0 0 -1" directional="true"/>
    <geom name="floor" type="plane" size="10 10 0.1" contype="1" conaffinity="1"
          friction="{design.foot_floor_friction} 0.005 0.0001" material="grid"/>
    <body name="torso" pos="0 0 {start_z:.6g}">
      <freejoint name="root"/>
      {inertial_xml(torso)}
      <geom name="torso_shell" type="box" size="{' '.join(map(str, leg.body_half))}" rgba="0.95 0.93 0.9 1"/>
      <geom name="head" type="sphere" pos="{' '.join(map(str, design.head_pos))}" size="{design.head_radius}" rgba="0.95 0.93 0.9 1"/>
      <site name="imu" pos="0 0 0.02" size="0.005"/>{''.join(legs)}
    </body>
  </worldbody>
  <equality>
    <!-- Latches: hold each rack at its notch (q = 0). The sequencer switches them on and off. -->
{chr(10).join(latches)}
  </equality>
  <actuator>
    <!-- Winders: pull the rack in along the servo's torque-speed line (gain set in PistonBunny). -->
{chr(10).join(motors)}
  </actuator>
  <sensor><accelerometer name="imu_accel" site="imu"/></sensor>
</mujoco>
"""


class PistonBunny:
    """Model + a per-robot draw of the uncertain parts + the wind/fire/land sequencer."""

    def __init__(self, design: BunnyDesign, leg: PistonLeg, seed=0, randomize=True, catch=True, trim=False):
        # catch: after takeoff the latch pawl drops onto the rack teeth, so on landing each leg can be
        # pushed in but not spring back out (no pogo bounce). False = free legs until the next wind.
        # trim: sears on Pico timers, each leg's trip delay calibrated so all four let go together
        # (only the per-move jitter is left). False: one PCA9685 frame, each MG90D at its own speed.
        self.design, self.leg, self.catch, self.trim = design, leg, catch, trim
        self.model = mujoco.MjModel.from_xml_string(build_xml(design, leg))
        self.data = mujoco.MjData(self.model)
        rng = np.random.default_rng(seed)
        m, torso = self.model, mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "torso")
        self.slide = {n: m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"slide_{n}")] for n in MOUNTS}
        self.jid = {n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"slide_{n}") for n in MOUNTS}
        self.caught = {n: False for n in MOUNTS}
        self.qadr = {n: m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"slide_{n}")] for n in MOUNTS}
        self.eq = {n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_EQUALITY, f"latch_{n}") for n in MOUNTS}
        self.act = {n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, f"winder_{n}") for n in MOUNTS}
        self.travel = {n: np.mean(RELEASE_TRAVEL_TIME) for n in MOUNTS}  # MG90D time to trip each latch
        if randomize:
            for n in MOUNTS:
                jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"slide_{n}")
                m.jnt_stiffness[jid] *= rng.uniform(0.9, 1.1)  # spring rate tolerance
                self.travel[n] = rng.uniform(*RELEASE_TRAVEL_TIME)
            m.body_ipos[torso] += np.array([rng.uniform(-0.01, 0.01), rng.uniform(-0.005, 0.005), 0])
            m.body_mass[torso] *= rng.uniform(0.9, 1.1)
            m.geom_friction[0, 0] = rng.uniform(0.6, 1.0)
        self.rng = rng
        self.torso = torso
        mujoco.mj_forward(m, self.data)
        self.f_stall = design.servo_stall_torque * leg.gear_ratio / leg.pinion_radius  # N on the rack
        self.v_free = design.servo_no_load_speed / leg.gear_ratio * leg.pinion_radius  # m/s rack speed
        self.kv = self.f_stall / self.v_free
        for n in MOUNTS:
            self.set_winder(n, False)

    def set_winder(self, n, on):
        """Gears engaged and driving (on), or swung out of mesh so the rack runs free (off)."""
        a = self.act[n]
        self.model.actuator_gainprm[a, 0] = self.kv if on else 0.0
        self.model.actuator_biasprm[a, 2] = -self.kv if on else 0.0
        self.data.ctrl[a] = -self.v_free if on else 0.0  # q decreasing = rack going in

    # --- what the robot can see ---
    def accel_g(self):
        return np.linalg.norm(self.data.sensordata[:3]) / G

    def latched(self, n):
        return bool(self.data.eq_active[self.eq[n]])

    # --- scoring (true state) ---
    def height(self):
        return self.data.xpos[self.torso][2]

    def tilt_deg(self):
        return math.degrees(math.acos(np.clip(self.data.xmat[self.torso][8], -1, 1)))

    def step(self, winding):
        for n in MOUNTS:
            if self.caught[n]:  # ratchet: the rack's outer limit follows it inward
                r = self.model.jnt_range[self.jid[n]]
                r[1] = max(0.0, min(r[1], self.data.qpos[self.qadr[n]]))
            if winding.get(n) and self.data.qpos[self.qadr[n]] <= 0.001:  # notch reaches the latch: it snaps in
                self.data.eq_active[self.eq[n]] = 1
                winding[n] = False
                self.set_winder(n, False)
        mujoco.mj_step(self.model, self.data)

    def run(self, hops=5, on_step=None):
        """Fire, land, wind, repeat. Returns a list of per-hop dicts."""
        dt, d = self.model.opt.timestep, self.data
        results, winding = [], {}
        start_z = self.height()
        for hop in range(hops):
            # Fire: one PCA9685 frame trips all four sears; each MG90D takes its own time to get there.
            t0 = d.time
            travel = {n: np.mean(RELEASE_TRAVEL_TIME) if self.trim else self.travel[n] for n in MOUNTS}
            trip = {n: t0 + max(0.0, travel[n] + self.rng.normal(0, RELEASE_JITTER)) for n in MOUNTS}
            apex, max_tilt, touchdown, wind_start, still = start_z, 0.0, None, None, 0.0
            while d.time < t0 + 6.0:
                for n, t in trip.items():
                    if d.time >= t and t > 0:
                        d.eq_active[self.eq[n]] = 0
                        self.caught[n] = False
                        self.model.jnt_range[self.jid[n]][1] = self.leg.stroke
                        trip[n] = -1
                self.step(winding)
                if on_step:
                    on_step()
                apex, max_tilt = max(apex, self.height()), max(max_tilt, self.tilt_deg())
                in_air = d.time > t0 + 0.1
                if self.catch and in_air and touchdown is None and self.accel_g() < 0.3:
                    self.caught = {n: True for n in MOUNTS}  # free fall seen: re-arm the sears onto the racks
                if touchdown is None and in_air and self.accel_g() > TOUCHDOWN_G:
                    touchdown = d.time
                # The free spring legs bounce like a pogo stick after landing: wind only once the IMU
                # has read a steady 1 g for SETTLE_TIME (winding mid-bounce = landing on locked legs).
                still = still + dt if abs(self.accel_g() - 1) < 0.2 else 0.0
                if touchdown is not None and wind_start is None and still > SETTLE_TIME:
                    wind_start = d.time  # settled: wind all four
                    winding = {n: True for n in MOUNTS}
                    for n in MOUNTS:
                        self.set_winder(n, True)
                if wind_start is not None and all(self.latched(n) for n in MOUNTS):
                    break
                if self.tilt_deg() > 70:
                    break
            fell = self.tilt_deg() > 45
            results.append(dict(rise=apex - start_z, max_tilt=max_tilt, fell=fell, landed=touchdown is not None,
                                wind_time=(d.time - wind_start) if wind_start else float("nan"),
                                drift=float(np.linalg.norm(d.xpos[self.torso][:2]))))
            if fell or wind_start is None or not all(self.latched(n) for n in MOUNTS):
                break
            settle_until = d.time + 0.1
            while d.time < settle_until:
                self.step(winding)
                if on_step:
                    on_step()
        return results


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--k", type=float, help="spring rate per leg, N/m")
    p.add_argument("--stroke", type=float, help="m")
    p.add_argument("--spacing", type=float, help="front-to-back leg spacing, center to center, m")
    p.add_argument("--width", type=float, help="left-to-right leg spacing, center to center, m")
    p.add_argument("--offset", type=float, help="legs' center ahead of the COM, m")
    p.add_argument("--hops", type=int, default=5)
    p.add_argument("--robots", type=int, default=24)
    p.add_argument("--live", action="store_true")
    p.add_argument("--seed", type=int, default=0, help="which randomized robot --live shows (k 600: 2, 4, 5 fall on hop 1)")
    p.add_argument("--trim", action="store_true", help="sears on Pico timers, per-leg delay calibrated")
    p.add_argument("--free-legs", action="store_true", help="no catch on landing: legs bounce like a pogo stick")
    a = p.parse_args()
    leg = PistonLeg()
    if a.k:
        leg.spring_k = a.k
    if a.stroke:
        leg.stroke = a.stroke
    if a.spacing:
        leg.half_length = a.spacing / 2
    if a.width:
        leg.half_width = a.width / 2
    if a.offset is not None:
        leg.com_offset_x = a.offset
    design = DESIGNS["bunny_v2"]
    _, total = torso_body(design, leg)
    energy = 4 * 0.5 * leg.spring_k * ((leg.stroke + leg.preload) ** 2 - leg.preload ** 2)
    f_peak = leg.spring_k * (leg.stroke + leg.preload)
    print(f"robot {total * 1000:.0f} g, 4 legs x {leg.spring_k:.0f} N/m over {leg.stroke * 100:.0f} cm: "
          f"{energy:.1f} J stored, ideal rise {energy / (total * G) * 100:.0f} cm (no losses)")
    print(f"per leg: peak spring {f_peak:.0f} N, servo torque to hold it "
          f"{f_peak * leg.pinion_radius / leg.gear_ratio:.2f} N·m of {design.servo_stall_torque:.2f} stall")

    if a.live:
        import mujoco.viewer
        bunny = PistonBunny(design, leg, seed=a.seed, catch=not a.free_legs, trim=a.trim)
        with mujoco.viewer.launch_passive(bunny.model, bunny.data) as v:
            import time
            wall = time.time()

            def sync():
                if not v.is_running():
                    raise SystemExit  # window closed
                if bunny.data.time > time.time() - wall:
                    time.sleep(max(0.0, bunny.data.time - (time.time() - wall)))
                v.sync()
            for r in bunny.run(a.hops, on_step=sync):
                print(r)
            print("done (all hops, or it fell); close the window to quit")
            while True:  # keep the physics running so a fall plays out, until the window is closed
                bunny.step({})
                sync()

    rows = [r for s in range(a.robots) for r in [PistonBunny(design, leg, seed=s, catch=not a.free_legs, trim=a.trim).run(a.hops)]]
    hops = [h for r in rows for h in r]
    falls = sum(any(h["fell"] for h in r) for r in rows)
    done = sum(len(r) == a.hops and not r[-1]["fell"] for r in rows)
    rise = np.array([h["rise"] for h in hops]) * 100
    print(f"{a.robots} robots x {a.hops} hops: {done}/{a.robots} finished upright, {falls} fell")
    print(f"  rise {rise.mean():.1f} cm (min {rise.min():.1f}, max {rise.max():.1f}); "
          f"max tilt {np.mean([h['max_tilt'] for h in hops]):.1f}° avg, "
          f"{max(h['max_tilt'] for h in hops):.1f}° worst")
    print(f"  wind {np.nanmean([h['wind_time'] for h in hops]):.2f} s; "
          f"drift after the last hop {np.mean([r[-1]['drift'] for r in rows]) * 100:.1f} cm avg")


if __name__ == "__main__":
    main()
