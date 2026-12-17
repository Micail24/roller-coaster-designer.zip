# How It Works (plain English)

## The big idea

A roller coaster has no engine after the lift hill. The chain drags the train
up 47 m, and after that **height turns into speed and speed turns back into
height**, over and over. A little energy leaks out every second to wheel
friction and air, so each hill has to be lower than the one before.

Energy per kilogram = `g × height + ½ × speed²`. At the top of the lift
that's about 460 J/kg. At the bottom of the first drop nearly all of it is
speed: √(2 × 9.81 × 46) ≈ 30 m/s ≈ 108 km/h. Friction and air shave that to
104 km/h.

## What "g-force" means here

Sitting still, your seat pushes you up with exactly your weight. That's **+1 g**.

- **+4 g**: the seat pushes four times harder. You feel four times heavier
  (bottom of a dip, entering a loop).
- **0 g**: the seat isn't pushing at all. You float.
- **−0.7 g**: the lap bar is holding you down. That's "airtime", the
  stomach-drop feeling on top of a hill.

The formula: g-force = (the train's acceleration − gravity) ÷ 9.81, measured
in the seat's own up / sideways / forward directions.

On a curve of radius R at speed v, you need an extra v²/R of acceleration
toward the centre of the curve. So:

- bottom of a dip: g = 1 + v²/(gR)
- top of a hill: g = 1 − v²/(gR) (goes negative if v is big or R is small: airtime!)
- top of a loop (upside down): g = v²/(gR) − 1

## How the track is built

Instead of drawing points, I describe **how sharply the track bends** at each
metre (its curvature). A straight has zero curvature. A circle of radius
R has curvature 1/R everywhere.

The trick real designers use is to never let curvature *jump*. If it jumped
from 0 to 1/R, the g-force would jump too, which is a hard jolt. Instead,
every bend starts with a **clothoid**: curvature growing steadily from zero,
like turning a steering wheel smoothly instead of yanking it.

Then I add the bends up: curvature → direction → position.

## Why the loop isn't a circle

- **A circle** has full curvature right from the entry, where the train is
  fastest. That gives a huge jolt (6.6 g). By the top the train has slowed a
  lot, but the curve is just as gentle, so riders barely stay in their seats
  (+0.26 g).
- **A teardrop (clothoid) loop** starts gently, where it's fast, and is
  tightest at the top, where it's slow. Result: 4.6 g in, +0.9 g at the top.
  Both are comfortable.

## How the train moves

Every 0.01 s:

1. Find where each of the 6 cars is on the track.
2. **Gravity:** each car on a downhill gets pulled forward and each car on an
   uphill gets pulled back. Add them up.
3. **Wheel friction:** a small pull backward, bigger when the wheels are
   pressed hard into the rails (like at the bottom of a loop).
4. **Air drag:** grows with speed².
5. **Brakes:** the trim brake only acts if the train is faster than 22 m/s.
   The final brakes slow it to a stop.
6. Step forward with RK4 (four small trial steps averaged, which is very
   accurate).

## How I know it's right

- **Energy check:** with no friction, height + speed energy stays the same
  to 4 parts in a million.
- **Hand calculations:** speed after a drop, g in a circle loop, sideways g
  in a turn and the bank angle all match the textbook formulas within 1–2%.
- **Real coasters:** 7 real coasters' first drops, with one fitted friction
  number, are all within 4.5% of their published top speeds.

## Likely interview questions

**Why did you pick the 47 m lift?** It has the biggest safety margin to the
closest limit. Lower lifts leave riders too light at the top of the loop.
Higher ones give too many g's and too much airtime. I also checked that it
still passes if friction is 25% off.

**Why does the front seat feel more g's in the loop?** The whole train
moves at one speed. When the front car enters the loop, most of the train is
still coming down the hill, so the train is going faster than when the
middle car gets there.

**Why does the back seat get airtime over the first drop?** When the back car
reaches the top, the rest of the train is already diving and yanks it over
faster than the front car went.

**Why bank the turn?** On a flat turn riders would slide sideways at 1.5 g.
Tilting the track 56° points the push straight into the seat, the same idea
as a banked racetrack.

**What's the trim brake for?** If the wheels have less friction than
expected (warm day, new wheels), the train arrives at the small hills too
fast and the airtime gets too strong. The trim brake only clips speed
above 22 m/s, so it fixes that case without touching a normal run.

**Why is the fitted friction so high (μ ≈ 0.02)?** It's an "everything"
number: wheel rolling resistance, bearings, wheel slip and anything else the
simple model leaves out. It's fitted to real data, not measured.

**What would you add next?** Compute forces at the riders' heart height
(about 1 m above the track), use the real duration-based ASTM limit curves,
add wind, and size the support structure.
