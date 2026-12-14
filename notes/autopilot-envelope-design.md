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
and the 14 s integral time. Unflown. What a flight at the same condition has to show:

- pitch and `errB` swing over successive 8 s windows flat or shrinking once the turn has
  settled;
- `err` still inside 5 m, and the balloon on rolling out of the turn compared with the
  68 m it was, since a weaker balance loop trades speed for height more slowly.

A swing that still grows, more slowly, says the factor of two was not the whole of it,
and `acc_tau` is the next thing to look at.
