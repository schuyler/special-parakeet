# Craft-agnostic autopilot: requirements and architecture direction

*Design note, no code yet. Companion to `level-flight-fuel-optimization.md` (the
optimizer that will sit on top) and successor-in-spirit to the scheduling work in
`reference/original/flight_control.ks` (the warp and airspeed scalings, which are point
instances of the laws below). Registers the direction; the migration ladder at the end
is the plan of record for getting there without abandoning the evidence discipline.*

## Requirements

Fly a range of aircraft — subsonic, supersonic, and orbit-capable — at fuel-efficient
speeds, with and without physics warp, without retuning the control loops per craft.

What the envelope implies:

- **Fuel-efficient cruise is boundary cruise.** For overpowered airframes the optimum
  may be interior, but the expected case (see the optimizer note) is trim throttle
  near 1 at the highest altitude the engine holds. The control law's hardest duty
  station is therefore thin air, thin thrust margin, high trim angle of attack — the
  regime where surface authority is weakest and the altitude and speed loops couple
  most strongly through induced drag.
- **Orbit-capable craft mode-switch their engines**, so available thrust is
  discontinuous in flight. Anything tuned in throttle units breaks across the switch.
- **Warp multiplies the sample step**, so every loop's stability argument must survive
  a 4x coarser sampling of the same airframe.

## The units test

A gain's units diagnose its craft-dependence. If the units contain only kinematic
quantities — metres, seconds, degrees of attitude, g — the gain can be stated
craft-free: its plant is physics shared by every aircraft. If the units contain
surface deflection, throttle fraction, or force, the gain owns craft physics and no
argument will free it; it can only be scheduled, normalized, or measured.

Applied to the current cascade:

| loop | gain units | plant gain | craft in it? |
|---|---|---|---|
| altitude → pitch | deg per m | climb rate per pitch = TAS | no — kinematics |
| heading → bank | deg per deg | turn rate per bank = g·tan(bank)/v | no — kinematics |
| speed → throttle | throttle per (m/s) | accel per throttle = thrust/mass | yes, but queryable |
| pitch → elevator | deflection per deg | authority·q / inertia | yes, irreducibly |
| bank → aileron | deflection per deg | authority·q / inertia | yes, irreducibly |

## The layer stack

- **Outer loops in kinematic units, craft-free forever.** Altitude error commands a
  climb rate; heading error commands a turn rate. Conversion to attitude is physics:
  pitch = arcsin(vs/tas) + trim AoA datum, bank = arctan(v·ω/g), load factor from
  bank as now. The gains become chosen time constants — how aggressively to close an
  error is policy, not a craft property — and never need a flight to transfer between
  airframes. (This dissolves the current alt_v_ref scaling: a climb-rate command
  divided by TAS *is* that scaling, stated in the right units from the start.)
- **Throttle normalized by queryable physics.** The speed (or, later, energy) gain is
  stated in m/s² per m/s and converted to throttle through live
  `ship:mass / ship:availablethrust`. Engine count, engine type, and mode switches
  drop out of the tuning; what remains assumes only that thrust responds roughly
  proportionally to throttle, with spool lag as the residual unmodelled dynamic.
- **Attitude loops carry the craft, contained by scheduling.** The irreducible
  per-craft core is two PID loops. Scheduling laws with craft-free arguments contain
  their condition-dependence: gains divided by warp rate (bandwidth × sample step
  held constant — flown, autopilot_40577.csv) and by q relative to a reference
  (deflection per attitude goes as 1/q). What remains after scheduling is
  authority-over-inertia, one number per axis per craft. Options in order of
  ambition: accept one conservative tune per craft family (time-scale separation
  makes inner tuning uncritical); or measure it at engagement with a brief surface
  doublet — pitch acceleration per deflection per q — extending the datum-capture
  philosophy one level down. The doublet is a project, not a patch; it earns
  consideration only if a shared conservative tune demonstrably fails to span craft.
- **An envelope card per craft: limits, not gains.** Stall AoA floor, flameout
  ceiling, structural n_max. Not queryable, not removable by architecture, required
  as clamps by boundary cruise (the optimizer must not discover flameout
  empirically). One certification flight per craft gathers them. This is the whole
  per-craft artifact once the layers above exist.
- **TECS as the outer-loop endgame.** Pitch-for-altitude/throttle-for-speed couples
  worst exactly at the fuel-optimal boundary: with the throttle railed there is no
  speed control left, and altitude corrections pump speed through induced drag
  (autopilot_42344.csv rode that limit cycle at 1013 m/s, 20.7 km). TECS reassigns:
  throttle commands total energy rate, pitch commands the energy split between
  height and speed. Under throttle saturation it degrades gracefully into a pure
  energy trade with an explicit priority (protect speed floor over altitude). Part
  VI's energy framing arrives at the same place, so the register should design
  toward TECS even while shipping the simpler kinematic loops first.

## Migration ladder

One loop per flight, each step with a testable signature, so the evidence chain is
extended rather than re-based wholesale. Order chosen so the least-witnessed loops
convert first:

1. Heading loop → turn-rate command (current hdg kp has no flown evidence to lose).
2. Altitude loop → climb-rate command (retires alt_v_ref; signature: today's
   1013 m/s condition settles like the 438 m/s one).
3. Throttle → thrust/mass normalization (signature: trim behaviour unchanged at a
   witnessed condition; then a mode-switch or big-altitude-change flight).
4. Attitude loops → q-scheduling around a reference q (signature: low-q roll
   sluggishness at 20 km improves without touching low-altitude behaviour).
5. Envelope card + clamps (prerequisite for optimizer flights near the boundary).
6. TECS restructure of the outer pair, if boundary cruise keeps demanding it.
7. The cruise optimizer (its own note) on top.

## Open questions

- Guidance during upset. The waypoint chase commands bank_max whenever heading error
  is large, including while the longitudinal state is departed -- in both departures
  on record (autopilot_39663.csv, autopilot_41769.csv) the flip-flopping max-bank
  command is what kept recovery from happening. flight_control.ks's wings-level
  recovery latch (|gamma| beyond 2 * gamma_clamp or |aoa| beyond aoa_clamp_) is
  the candidate reflex, awaiting its verification flights; whether its bounds
  belong with the envelope card is open.
- Turns at cruise. Turn radius goes as v² and reachable bank is capped by AoA
  margin, not bank_max, once q is low -- turn performance lives at the opposite
  envelope corner from fuel-optimal cruise. Three pieces, in rising ambition: the
  bank clamp derated by AoA margin (trim AoA and the envelope card's stall AoA give
  reachable load factor, lift being near-linear in AoA); guidance that anticipates
  tens-of-km turn radii at cruise or descends before course reversals; and the
  w_balance saturation slide, which already turns an unaffordable turn into a
  descending one with no special case.
- Fleet definition: which airframes actually certify the "one conservative attitude
  tune spans a family" claim.
- Whether the doublet auto-calibration ever earns its complexity.
- Where the transonic drag rise needs explicit handling (speed commands that avoid
  parking in the ridge) versus being the optimizer's problem alone.
- TECS gain units and priority policy under saturation — design before implementing
  step 6.

## The balance loop's gain

*Registers `balance_pid` in `reference/original/flight_control.ks`.*

The balance error is the difference of two rates, climb and acceleration, both in
flight-path degrees. With the throttle fixed the total energy rate is fixed, so a degree
of pitch does two things: the flight path rises a degree, and the acceleration falls by a
degree's worth, because the climb is paid for out of speed. Both move the balance error
the same way. **A degree of pitch is two degrees of balance error**, the gain that cancels
an error outright is 0.5, and `kp` belongs under that.

`kp` 0.7 was argued against an exact gain of 1, which put it 40% over the real one.
`autopilot_17548273.csv` flew it at 650 m and 190 m/s, a 9.7 t craft at q 20: with
altitude, speed and heading all settled, the pitch swing over successive 8 s windows went
0.27, 0.48, 0.98, 1.44 deg and then broke into an oscillation the elevator reversed on
every row. Through the growth the pitch command swung 0.4 of what pitch did and pitch
2.5 times its command; their product is 1, the condition for a loop to sustain itself.
The balance error's swing was mostly `acc`, the flight path's a third of it: over a few
seconds drag answers angle of attack at once and the flight path lags, so the
acceleration path is stronger than the steady argument above allows for.

The inner loop is not the cause. `level_flight_17548255.csv` is the same craft at the same
condition on the same pitch gains, with no acceleration path: over 106 s no 8 s window
held a pitch swing above 0.06 deg.

`kp` 0.35 and `ki` 0.025 halve the controller, keeping the margin under the exact gain
and the 14 s integral time. `autopilot_17548321.csv` flew them at 3400 m and 233 m/s,
q 22, the same craft, and the oscillation did not appear. From 96 s on, the pitch swing
over successive 8 s windows ran 0.08, 0.16, 0.12, 0.04, 0.07, 0.03, 0.01, 0.01, 0.01,
0.00 deg, `errB`'s fell to nothing with it, and pitch stayed within 0.04 deg of its
command. The flight ended with `err` at -0.2 m.

**The engagement transient is not settled.** Both flights engaged with the waypoint
astern and flew a turn of about 170 deg at 60 deg of bank, and they are not at the same
speed or height, so the comparison is loose:

| | `kp` 0.7, 190 m/s, 650 m | `kp` 0.35, 233 m/s, 3400 m |
|---|---|---|
| largest `err` in the turn | 33 m | 129 m |
| largest `err` rolling out | 68 m | 163 m |
| `err` inside 5 m from | 78 s | 117 s |
| speed error, extremes | 4.8 m/s | 9.9 m/s |
| throttle, highest | 0.42 | 0.79 |

On the second flight the altitude went 129 m low, 163 m high, 56 m low, then inside 6 m:
one exchange of height and speed about 50 s long, losing two thirds of itself each half
cycle. In the turn the speed fell 10 m/s while the throttle took 20 s to climb from
0.25 to 0.79, and with speed served first the height paid for it. Whether the larger
excursion belongs to the weaker balance loop, to the faster turn, or to how slowly the
throttle answers a 60 deg bank, these two flights cannot say.

## The income limiter under a railed throttle

*Registers a defect in `reference/original/flight_control.ks`. Not fixed.*

The income limiter caps the climb demand at what the craft can earn:
`gcmd = min(gcmd, inc − acmd)`, with `inc = gamma + acc + headroom` and headroom the
flight path the unused throttle would buy. Put that into the two errors while the cap
binds and they become

```
errE = headroom
errB = 2 · (acc − acmd) + headroom
```

The flight path has dropped out of the balance error. Pitch is then driven by the
acceleration error alone, at twice its weight, through the one measurement in the loop
that is differentiated and filtered.

`autoland_17549015.csv` flew it: 295 m/s at 4 km, q 30, the throttle above 0.9 from
22 s. The cap bound on 86 of 102 rows, and on the 77 of those where `gcmd` was off its
own clamp the second identity holds to 0.02 deg. `errB` sat on its 15 deg clamp on 24
rows, alternating sign. Pitch ran from -14 to +12 deg, moving 8 deg between rows at the
median in a pattern that repeats every three rows; the elevator ran from -0.63 to 1.0.
At one row a second the period is 3.2 s or an alias of it.

`autopilot_17548321.csv` had the cap binding through its turn with the throttle at 0.79
and q 20, and no such oscillation. The identity is true of the code, but it is not shown
to be what made the pitch oscillate: `autoland_17548399.csv` oscillated the same way with
the cap never binding. See the next section.

## The pitch loop at high dynamic pressure

*Registers a defect in `reference/original/flight_control.ks`. Not fixed.*

How closely pitch follows the command `pitch_pid` is given, on the 9.6 t craft, in every
log there is of it:

| log | q (kPa) | tas (m/s) | `cmd − pitch`, median | largest | limiter binding |
|---|---|---|---|---|---|
| `level_flight_17548255`, settled | 16.6-24.1 | 171-206 | 0.01 | 0.12 | n/a |
| `autopilot_17548273`, 170 deg turn | 20.0-21.3 | 188-195 | 0.16 | 5.28 | never |
| `autopilot_17548273`, settled | 20.2-20.6 | 189-190 | 0.04 | 0.09 | never |
| `autopilot_17548321`, turn and recovery | 20.1-23.1 | 223-243 | 0.20 | 3.36 | 3 rows |
| `autopilot_17548321`, settled | 21.6-21.7 | 232-233 | 0.01 | 0.04 | never |
| `autoland_17549015` | 28.9-33.0 | 283-297 | 5.39 | 14.15 | 86 of 102 rows |
| `autoland_17548399` | 26.9-29.4 | 259-271 | 3.77 | 9.11 | never |

Up to q 24 the pitch stays within a fraction of a degree of its command, through a
60 deg banked turn as well as settled. At q 27 and above it does not follow the command
at all: the command moves a degree or two a second and the pitch swings five to nine
either side of it, the elevator reversing from row to row. `autoland_17548399.csv` did
that from its first second, in the level-off phase, at a throttle of 0.37 to 0.60 and
with the income limiter never binding.

So the oscillation goes with dynamic pressure, not with the limiter or the throttle rail.
The deflection an attitude needs goes as 1/q, so the pitch loop's gain goes as q, and
somewhere between 24 and 27 kPa this craft's margin is spent. The gains were witnessed
"across q 14-85" on a 17.6 t craft, which is not evidence for one of half the mass.

Not separated from it: the two logs that oscillate are also the two flown by
`autoland.ks`, whose pass takes 0.098 to 0.102 s against `autopilot.ks`'s 0.09.

**The sample step is the first thing to remove, because it is the one cause that is not
the craft's.** A loop sampled every `dt` acts on a state about 1.5 `dt` old, and the
phase that costs grows with the frequency of whatever it is closing around. The fastest
thing the pitch loop closes around is the aircraft's short-period pitching mode, whose
frequency rises as the square root of dynamic pressure and falls with the craft's
inertia. Faster flight and a lighter craft both push it toward the point where 0.15 s of
staleness is a quarter of its period. A pass took four to five physics ticks only
because kOS's default budget is 200 instructions a tick; nothing about the control law
wants that. `control_engage()` now raises `config:ipu` so a pass fits in one tick.

That is a test as well as a repair, and it needs no number fitted to a craft. At the
conditions of `autoland_17548399.csv`, with the gains untouched:

- `dt` reads 0.02 s at warp 1;
- `cmd − pitch` stays within about half a degree through the level-off, where it had a
  median of 3.8 and reached 9.

`autoland_17548781.csv` flew at the new rate, `dt` 0.02 s, and pitch followed its command
within 0.05 deg at the median, but it slowed to 151 m/s at 6.7 km and never saw more
than 16 kPa. It shows the gains are sound at the fast rate; it does not test the
condition that oscillated.

If it does, the fault was the step. If the pitch still swings with `dt` at 0.02, the
gain itself is too high for this craft at that dynamic pressure, and the layer stack
above already says what follows: the attitude gains carry the craft irreducibly, a
conservative tune has now failed to span two craft, and the principled containment is
to measure pitch authority at engagement and state the gain as a bandwidth, bounded
below by the outer loops and above by the sample step. A reference dynamic pressure
read off one craft's logs would be a fitted value, and is not proposed.

