# Roller Coaster Designer

A from-scratch roller coaster design tool in Python. It builds a 3D steel
coaster track from curvature (the way real coaster designers do), runs a
6-car train over it, and works out the g-forces in every seat. It then
searches 187 designs for the safest ride that meets a set of comfort and
safety targets. Before it designs anything, the physics model is checked
against the published speeds of 7 real coasters.

![Ride animation](results/ride_preview.gif)

*Full ride video: [`results/ride.mp4`](results/ride.mp4)*

## What's inside

- **Curvature-based track builder.** The track is described by how sharply
  it bends along its length. Every bend eases in and out with a clothoid
  (Euler spiral) ramp, so the g-forces never jump. The builder includes
  straights, hills that land exactly on a target height, banked turns and
  vertical loops of any shape from a circle to a clothoid teardrop.
- **Rider frame through loops.** The rider's "up" direction is carried along
  the track without twisting (parallel transport). A loop with a sideways
  shift picks up about 15° of roll, and a matching built-in roll undoes it.
- **Train dynamics.** A rigid 6-car train (each car feels its own slope)
  moves under gravity, wheel rolling resistance (proportional to how hard the
  wheels press on the rails), air drag, a chain lift, a trim brake and
  magnetic brakes. Integration is RK4 at 100 Hz.
- **g-forces in every seat.** Vertical, sideways and forward g in each
  seat's own frame, including track banking. They are judged on 0.2 s
  averages, because ride acceleration limits apply to events lasting 0.2 s
  or longer.
- **Automatic banking.** Each turn is tilted so a rider in the middle of the
  train feels no sideways push.
- **Calibration against real coasters.** One friction coefficient is fitted
  to the first drops of 7 real hyper and giga coasters.
- **Design search.** Lift height × loop shape, 187 designs, run on 2 CPU
  cores. It picks the design with the biggest safety margin to its nearest
  limit, then checks that design with friction 25% higher and 25% lower.
- **26 tests.** They check the physics against hand calculations and
  energy conservation, and confirm the headline results.

## The design

![Track layout](results/layout.png)

Station → 47 m chain lift → 60° first drop → 30 m vertical loop → airtime
hill → 180° banked turn → trim brake → two bunny hops → brake run.

| | Chosen design |
|---|---|
| Lift height | **47 m** (154 ft) |
| Loop | **30 m clothoid teardrop** |
| Top speed | 104 km/h (65 mph) |
| Track length / ride time | 857 m / 81 s |
| Peak g (any seat) | **+4.58 g**, front seat, entering the loop |
| Strongest airtime | **−0.71 g**, front seat, bunny hops |
| Lowest g in the loop | **+0.93 g** (riders stay pressed into their seats upside down) |
| Largest sideways g | 0.12 g |
| Turn banking | up to 56° |
| Worst margin to any target | **0.29 g** (airtime) |

### Requirements

| Target | Limit | ASTM F2291 (simplified, see sources) |
|---|---|---|
| Peak vertical g | ≤ +5 g | about +6 g, only for brief peaks |
| Airtime | ≥ −1 g | about −2 g |
| Sideways g | ≤ 0.5 g | about ±1.5 g (popular summary) |
| Upside down in the loop | ≥ +0.5 g | |
| Speed on every crest | ≥ 3 m/s | |

These are my own design targets, set inside the limits that sources
attribute to ASTM F2291. For comparison, published peak g for real
hypercoasters is 4.1–4.5 g.

## Design question 1: what shape should the loop be?

![Loop shapes](results/loop_shapes.png)

A circular loop is the obvious shape, but it fails:

- **The entry jolt.** On a circle, the curvature jumps from zero to 1/R in an
  instant. At 47 m that gives **6.6 g** at the entry.
- **The top.** By the time the train reaches the top it has slowed so much
  that riders feel only **+0.26 g**, which is almost weightless while upside
  down.
- **Raising the lift doesn't help.** A circle needs a 50 m lift to keep
  riders seated at the top, and then the entry hits **7.0 g**. That is over
  the ~6 g brief-peak limit, never mind the 5 g target.

A **clothoid teardrop** ramps the curvature up gradually and puts the
tightest bend at the top, where the train is slowest. It gets a gentle
entry (4.6 g) *and* a firm top (+0.9 g) from the same lift. That is why
modern coasters use clothoid-style loops instead of circles.

![Design map](results/design_map.png)

In the design map, each line on the right is one loop shape as the lift
height goes from 40 to 56 m. Only shapes close to a pure clothoid pass
through the box where both loop targets are met.

## Design question 2: how tall a lift?

Only 17 of the 187 designs meet every target, all with lifts of 45–51 m and
loop shapes of 0–0.3. Lower lifts don't keep riders seated at the top of the
loop. Higher lifts are too intense in the loop and give too much airtime.
The chosen 47 m lift has the largest margin to its closest limit (0.29 g).

**Does it survive real-world variation?** Wheel friction changes with
temperature and wear, so I re-ran the chosen design with friction 25% lower
and 25% higher than the fitted value. It still meets every target, with
margins of 0.19 g and 0.17 g. The trim brake before the hops is what makes
this work. It only acts when the train is too fast (above 22 m/s). Without
it, low friction pushed the airtime past −1 g.

## Ride forces, front vs. back seat, banking

![Ride forces](results/ride_forces.png)

- **Front vs. back seat.** All the cars share one speed, but each meets each
  element at a different moment. The front seat enters the loop while the
  rest of the train is still coming down the hill, so it is going faster
  there. That gives it the highest peak (4.58 g vs 4.15 g for the back
  seat). The back seat gets pulled over the top of the first drop by the
  cars already going down, so it gets airtime the front seat doesn't
  (−0.5 g).
- **Banking.** If the 180° turn were flat, riders would be pushed sideways
  at **1.49 g**, right at the ~1.5 g limit. Banking it up to 56° cuts that to
  almost zero and turns it into a firm 1.8 g push into the seat.
- **Where the energy goes.** After the lift, 48% of the energy is lost to
  wheel friction, 10% to air drag and 41% to the brakes.

## Validation against real coasters

![Calibration](results/calibration.png)

| Coaster | Drop | Published | Model | Error |
|---|---|---|---|---|
| Magnum XL-200 | 194.7 ft | 72 mph | 73.5 mph | +2.1% |
| Apollo's Chariot | 210 ft | 73 mph | 76.3 mph | +4.5% |
| Nitro | 215 ft | 80 mph | 77.2 mph | −3.5% |
| Diamondback | 215 ft | 80 mph | 77.1 mph | −3.6% |
| Behemoth | 226 ft | 77 mph | 79.0 mph | +2.6% |
| Millennium Force | 300 ft | 93 mph | 91.8 mph | −1.3% |
| Fury 325 | 320 ft | 95 mph | 93.8 mph | −1.3% |

With one fitted rolling-resistance coefficient (μ = 0.0196), every coaster
is within 4.5% and the RMS error is 2.9%. Without friction the model is
2–8% too fast for five of the seven.

The data itself has limits. Nitro and Diamondback are published at 80 mph,
which is faster than even the no-friction model allows from a 215 ft drop
(79.4 mph). So the published speeds must be rounded, and about ±3% is as
close as any model can get to them.

## Checks (26 tests)

| Check | Result |
|---|---|
| Energy conserved with no friction or drag | drift 4 × 10⁻⁶ of total |
| Energy budget adds up with friction, drag and brakes | within 0.2% |
| Speed at the bottom of a drop vs. √(v₀² + 2gh) | within 0.1% |
| Circle loop, bottom: 1 + v²/gR; top: v²/gR − 1 | within 1–2% |
| Flat turn sideways g vs. v²/gR | within 1% |
| Banked turn: angle = atan(v²/gR), seat g = √(1 + (v²/gR)²) | within 0.5° / 1% |
| Rolling friction and drag deceleration on the flat | within 1% |
| Loops come out the right height, level, and shifted to clear themselves | within 2 cm |
| Rider frame stays square, upside down at the top, upright after | yes |
| Model vs. 7 real coasters | all within 5% |
| Chosen design passes, also at ±25% friction | yes |
| Circle loop fails at every lift height | yes |

## Run it

```bash
pip install -r requirements.txt
python run_all.py          # ~1.5 min on 2 cores; writes everything in results/
python run_all.py --no-video
pytest -q                  # 26 tests, ~10 s
```

## Files

| File | What it is |
|---|---|
| `coaster/track.py` | track builder: curvature pieces, clothoid ramps, loops, rider frame |
| `coaster/ride.py` | train dynamics, brakes, banking, g-forces, energy budget |
| `coaster/layouts.py` | the coaster being designed, and simple first drops of the 7 real coasters |
| `run_all.py` | calibration, design search, robustness check, plots and animation |
| `tests/` | the checks above |
| `docs/HOW_IT_WORKS.md` | the physics in plain words, plus likely interview questions |
| `results/` | plots, ride video, preview GIF and `summary.json` with every number |

## Limitations

- **The train is rigid and the cars are points.** Real cars have wheels
  ahead of and behind the seat, and the seats sit above the track. Real
  designs are computed along the riders' "heartline" about 1 m above the
  rails.
- **The acceleration limits are simplified.** ASTM F2291 uses limits that
  change with how long an acceleration lasts and combine different
  directions. I used single numbers from published summaries, so this is not
  a substitute for checking against the standard itself.
- **Friction is fitted, not measured.** One coefficient covers wheel
  friction, bearings and anything else. The real-coaster drops are simple
  shapes built from published heights and angles, not the real track.
- **No structure.** It doesn't size the supports or the track, check fatigue
  or check clearances.

## Sources

- RCDB entries for real coaster statistics (drop, speed, angle, lift):
  [Magnum XL-200](https://rcdb.com/11.htm), [Apollo's Chariot](https://rcdb.com/531.htm),
  [Nitro](https://rcdb.com/1106.htm), [Diamondback](https://rcdb.com/4253.htm),
  [Millennium Force](https://rcdb.com/594.htm). Behemoth and Fury 325 from their
  Wikipedia entries ([Behemoth](https://en.wikipedia.org/wiki/Behemoth_(roller_coaster)),
  [Fury 325](https://en.wikipedia.org/wiki/Fury_325)).
- Lift speeds: Magnum XL-200 chain at 6 mph
  ([Wikipedia](https://en.wikipedia.org/wiki/Magnum_XL-200)), used for every chain lift;
  Millennium Force cable lift at 15 mph ([Wikipedia](https://en.wikipedia.org/wiki/Millennium_Force)).
- ASTM F2291 acceleration limits, as summarized in: Rohde, *Some details about the
  development of acceleration limits for amusement rides*
  ([VDV](https://www.vdv-freizeittechnologie.de/files/bilder-vdv/pdf/Rohde-Accelerationlimits-2nd-edition-2024.pdf));
  ASTM work item [WK91645](https://store.astm.org/workitem-wk91645) (limits apply to
  events of 0.2 s or longer); Greathead et al., *Journal of Physics Special Topics*,
  University of Leicester, 2024 ([PDF](https://journals.le.ac.uk/index.php/pst/article/download/4796/4821/17345));
  sideways limit from a popular summary ([Thrillzing](https://thrillzing.com/science/roller-coaster-g-forces-explained/)).
- Real hypercoaster peak g (4.1–4.5 g): Apollo's Chariot on RCDB; Nitro, Diamondback,
  Millennium Force and Behemoth on Wikipedia.
