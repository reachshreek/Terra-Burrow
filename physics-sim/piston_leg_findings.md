# Piston-leg redesign: simulation findings

Results from the MuJoCo sim `sim/piston_hop.py`. The legs are modelled from the 11-29 CAD: a rack-and-spring
leg wound through a slip gear, with all four legs firing together and the robot hopping in place.

Each result is **24 simulated robots × 5 hops**. Every robot gets random build errors:
- springs ±10%,
- center of mass ±1 cm front-to-back and ±0.5 cm side-to-side,
- release timing a few ms apart,
- floor grip.

"Upright" means the robot finished all 5 hops without falling.

## What's modelled, and what's still a guess

| Item | Value used | Source |
|---|---|---|
| Robot mass | 1.86 kg | old parts list, **no head**; needs weighing / Onshape Mass Properties |
| Spring | Lancer M140/M120 (listing: 178 × 12.7 mm, 20 g), ~1.0 N/mm | rate **estimated** from mass + ~40 coils (likely 0.6–1.5 N/mm); not published. Irregular pitch. Solid length ~61 mm → max ~11 cm compression |
| Stroke | 10 cm (current gear) | read off CAD screenshot |
| Leg spacing | 125 mm front-to-back × 91.4 mm side-to-side, center to center | Assembly 3 parasolid (leg module transforms) |
| Feet | 40 front-back × 60 across × 10 mm blocks | center spacing minus the measured 85 / 31.7 mm gaps between feet |
| Body | 200 × 175 mm box, 100 mm tall | height guessed |
| Gearing | 1.5:1 onto ~20 mm pitch-radius main gear, TD-8135MG | counted off CAD; servo has no datasheet |
| Rack + foot moving mass | 40 g | guess |

## Findings

### 1. Release: the legs must not spring back out on landing
If the legs are free after takeoff, the robot bounces like a pogo stick and tips over every time.
In the sim the catch drops onto the rack teeth after takeoff, so on landing a leg can be pushed in but can't
extend again. The real latch or slip gear must do this (a pawl on the rack teeth), or the design won't work.

### 2. Legs must be centered on the center of mass
Four equal pushes that are off-center pitch the body. With the legs 2.3 cm ahead of the center of mass, the body
is already tilted 23° at the top of the hop. ±1 cm of center-of-mass error is enough to cause falls on
high hops.

### 3. Flat feet are essential
At 8 cm stroke with legs 15 × 12 cm apart: CAD foot blocks **24/24** upright, 12 mm round feet **6/24**.

### 4. Leg spacing: the current CAD (12.5 × 9.1 cm) is good

**Current CAD (Assembly 3, 12.5 × 9.1 cm, 40 × 60 mm feet):** 5 cm stroke 24/24, 8 cm 24/24 (52 cm hops),
10 cm 22/24 (81 cm), all with timed latches. Without timed latches: 23/24, 24/24, 20/24.

Earlier layouts tried, for comparison (gaps between feet were misread as center spacing at first):

| Front-back × side-to-side (center to center) | 5 cm stroke | 8 cm stroke | 10 cm stroke |
|---|---|---|---|
| 8.5 × 3.2 cm | 17/24 | 11/24 | — |
| 15 × 3.2 cm | 21/24 | 10/24 | — |
| 15 × 6 cm (feet long front-back) | — | 19/24 | — |
| 15 × 12 cm (feet long front-back) | — | 24/24 | — |
| **15 × 9 cm** | **24/24** | **24/24** | 21/24 |
| 20 × 9 cm | 24/24 | 24/24 | 23/24 |
| 15 × 6 cm | — | 11/24 | 8/24 |

### 5. Hop height vs stroke (k ≈ 1 N/mm, 15 × 9 cm legs)

| Stroke | Stored energy (4 legs) | Rise | Upright |
|---|---|---|---|
| 5 cm | 5 J | 21 cm | 24/24 |
| 7 cm | 10 J | 40 cm | 24/24 |
| **8 cm** | **13 J** | **52 cm** | **24/24** |
| 10 cm (current gear) | 20 J | 81 cm | 21/24 |

The stroke can be shortened by removing teeth from the slip gear's **leading** end (the end that grabs the rack
first), so the release tooth stays untouched. Stroke = length of the toothed arc on the pitch circle.

### 6. Release timing
When the four latch servos (MG90D) are triggered together, they let go a few ms apart. On hard hops that
costs several robots. Triggering each latch from a Pico timer, with each leg's delay calibrated, helps (15→21/24 at
10 cm stroke). If the slip gear is what releases the leg, the four servos will reach their gaps at different
times. Wind each leg to just short of the gap, then advance all four together.

### 7. Surface: carpet and soft foot pads hurt
The feet sink unevenly during the push, so the robot launches tilted.

| Floor / feet | 8 cm stroke | 10 cm stroke |
|---|---|---|
| Hard floor, bare print | 24/24 | 21/24 |
| Carpet | 19/24 | 14/24 |
| Thick carpet | 14/24 | 6/24 |
| ~2 mm rubber pads | 23/24 | 13/24 |
| ~5 mm rubber pads | 18/24 | 14/24 |

(The sim's soft contact only roughly approximates carpet and rubber. Treat these as a trend.)

### 8. Loads
- **Winding:** spring force at full wind = k × stroke ≈ 80 N (8 cm) to 100 N (10 cm) per leg, on the rack
  teeth and gear every cycle. The servo needs ~1.1–1.3 N·m of its ~3.4 N·m stall to hold it.
- **Normal landing (all four feet):** the springs absorb it. Each leg compresses ~7 cm of its 8 cm
  stroke, about **70–100 N per foot**, similar to the winding load.
- **Bad landing (one foot first):** that leg uses up its whole stroke and **bottoms out**, then stops rigidly.
  Sim peaks of **~300–900 N** on one foot. The sim's rigid parts overstate this, but it's the load case that
  breaks prints. The parts that take it are the catch tooth on the rack, the rack teeth, and the end stops.
- **Every launch:** the 40 g rack and foot slam into the full-extension stop.
- There's little spare stroke. An all-four landing already uses ~85–90% of it, so slightly crooked landings
  bottom out.

## Suggestions

1. **Keep the current leg layout** (12.5 cm front-to-back × 9.1 cm side-to-side, 40 × 60 mm feet): it holds 24/24 up
   to 8 cm stroke. Don't bring the legs closer. Below ~9 cm front-to-back or ~6 cm side-to-side, it starts falling.
2. **Center the leg rectangle on the center of mass (head included)**, within a few mm. Get the center of mass
   from Onshape Mass Properties once the head is in, and leave a way to adjust it (e.g. move the battery).
3. **Start with ~8 cm stroke** (≈50 cm hops, 24/24 upright in the sim) by trimming the slip gear's leading teeth.
   Keep the full 10 cm for later, once the parts survive.
4. **Make sure the catch works:** after takeoff a pawl must stop the rack extending again, or the robot pogo-bounces
   and falls.
5. **Add bumpers inside the leg, not under the foot:**
   - a rubber/O-ring bumper where the rack bottoms out (fully wound end),
   - one at the full-extension stop.
   Keep the feet firm and flat; for grip, use thin hard rubber only (≤2 mm, e.g. grip tape or inner tube).
6. **Strengthen the bottom-out load path:**
   - catch tooth, rack teeth, end stops and gear in PETG/ASA/nylon rather than PLA,
   - 4+ walls, 40%+ infill,
   - print the rack flat so teeth aren't loaded across layer lines.
   Design for a few hundred N on one leg.
7. **Synchronize release:** either Pico-timer latches with per-leg calibrated delays, or wind each slip gear to just
   before its gap and advance all four together.
8. **Test on a hard floor** (or plywood over carpet). Work up from short strokes, checking for whitening or cracks
   around teeth and stops.
9. **Measure and send back so the sim can be redone with real values:**
   - spring rate (kitchen scale + ruler at 10/20/30/40 mm),
   - total mass and center of mass,
   - real leg spacing,
   - main gear tooth count and module.
