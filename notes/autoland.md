# Autoland: a powered approach, flare and rollout

*Design register for `reference/original/autoland.ks`. **Not built, and nothing here is
flown.** `reference/original/survey_runway.ks` exists and is unflown; it supplies the
runway and terrain numbers this design leaves blank. Companions:
`level-flight-tuning.md` (the inner loops this stands on) and
`powered-descent-invariants.md` (where the gate and refusal structure comes from).*

## Scope

The pilot hand-flies to a rough final: inside the capture box, pointed within the
intercept clamp of the runway heading, below the approach slope, with jet fuel aboard.
The script takes it from there to a stop on the pavement.

Out of scope, by choice:

- **Dead-stick.** Without thrust, speed is held by pitch and airbrakes, the slope is
  whatever the airframe's drag gives, and no go-around exists. Centreline tracking, flare
  and rollout are the same either way; only the slope phase's allocation changes.
- **Everything between entry and final.** Taking over from the end of an entry needs an
  energy-management phase that spends altitude and speed to arrive in the capture box.
- **Wind.** Stock KSP has none, so the nose and the ground track agree and there is no
  crab to remove before touchdown.

## The premise: track a line, not a point

`autopilot.ks` steers at the bearing to a waypoint, which arrives over the point on
whatever heading the approach happened to have. A runway needs the aircraft *on a line*,
travelling along it, in two planes at once. So the design is two line-tracking loops, each
handing a setpoint to a loop that already exists:

```
cross-track xtk --> course cmd --> heading err --> bank cmd --> roll  --> aileron
slope dev gsdev ----------------------------------> pitch cmd --> pitch --> elevator
speed error     --------------------------------------------------------> throttle
```

**Lateral.** `course_cmd = rwy_hdg − atan(xtk / L)`, clamped to an intercept angle. Far
from the line this flies a fixed intercept; near it, the commanded course turns onto the
runway heading in proportion to the offset. If the heading loop delivered the course
instantly, `xtk` would decay with time constant `L / speed`; `L` is therefore a time,
expressed as a distance.

**Vertical.** `pitch_cmd = aoa_datum − γ + gs_pid(gsdev)`. The first two terms are the
attitude that flies the slope with no error at all: pitch is angle of attack plus flight
path angle, the datum is the angle of attack being flown, and `−γ` is the flight path
wanted. This is the same mechanism as `level_flight.ks`'s `aoa_at_engage`: a loop
captured at zero error commands zero, so what the loop cannot supply is fed forward.
`gs_pid` takes the deviation as its input against a setpoint of zero. Fed altitude against
a moving reference, `PIDLoop`'s derivative, which differentiates the measurement
(`kos-facts.md`), would read the intended descent as a disturbance.

**Speed.** Throttle holds an approach speed, as `autopilot.ks`'s `spd_pid` does. Pitching
up to regain the slope bleeds speed, and near the stall that is the dangerous direction,
so angle of attack is a gate quantity (below), not just a logged one.

## Geometry

The runway is two surveyed points, `a` and `b`, on the centreline at either end. They
give the heading, the line, the length and the elevation of the pavement.

- `d`: ground distance to the threshold along the great circle, as `ground_distance()`
  measures it.
- `xtk`: distance off the extended centreline, signed.
- `href = h_thr + d · tan(γ)`, compared against `ship:altitude`. Altitude above sea
  level, not the vertical component of a straight-line vector to the threshold: the
  ground falls away from a tangent line by `d² / 2R`, which on Kerbin (R = 600 km) is
  330 m at 20 km out. A straight line would read that as slope error.
- `gsdev = ship:altitude − href`, metres, positive above the slope.

`h_thr` is the pavement, from `Bounds:BOTTOMALT` with the craft parked on it, not
`TERRAINHEIGHT`. The docs describe `TERRAINHEIGHT` as terrain and do not say whether a
structure standing on the terrain counts; the survey records both so the difference is
measured.

## Phases and gates

| Phase | Flies | Leaves when |
|---|---|---|
| INTERCEPT | altitude hold; centreline capture; slow to approach speed; gear down | `gsdev` rises through zero |
| SLOPE | `gsdev` to pitch with `−γ` fed forward; throttle holds speed | wheel height falls through the gate height |
| FLARE | `sink_cmd = h / τ + v_td`; throttle closed | `ship:status` reads `LANDED` |
| ROLLOUT | brakes; wheel steering holds the centreline | stopped |
| GO-AROUND | full throttle, wings level on runway heading, climb | safe altitude, then released to the pilot |

**The slope is met from below, in level flight.** Capture is then a transition out of
altitude hold, the one vertical mode with flights behind it, and the reference comes down
to the aircraft instead of the aircraft chasing it.

**Deceleration happens in INTERCEPT, and the datum is re-taken at capture.** Slowing from
cruise to approach speed raises the angle of attack by degrees. On the slope that would
leave `aoa_datum` wrong, with only the slope loop's integral to correct it; in level
flight it is a transient the altitude loop already handles.

**The gate is refusal**, as in the powered descent, where declining to ignite is the
abort. At the gate height the approach is either stable — `xtk` inside the pavement's
half-width, `gsdev`, speed error and angle of attack inside bounds — or the script goes
around. It does not try to rescue an approach below the gate. The entry conditions are
refusal too: outside the capture box the script declines to engage and says why.

**Flare.** Commanding sink in proportion to height makes height decay exponentially onto
the runway, with `v_td` left over as the touchdown sink so the wheels arrive in finite
time. It begins where the commanded sink equals the sink already being flown,
`h_flare = τ · (speed · sin γ − v_td)`, so there is no step at the handover. Height is
`Bounds:BOTTOMALTRADAR` from a box captured after the gear is down (`kos-facts.md`: the
box goes stale on a shape change).

## Tunables, and what argues each

None has a value yet. All are unflown.

| Tunable | What it is | The argument that sets it |
|---|---|---|
| `γ` | approach slope | Above: the steepest terrain angle on that approach (survey `ang`) plus clearance. Below: the sink `speed · sin γ` the flare must arrest. |
| `L` | lateral lookahead | `L / speed` must be several times the heading loop's own settling time, or the outer loop outruns the inner and oscillates. |
| intercept clamp | largest angle to the centreline | Small enough that the turn onto the line, at the bank clamp's turn radius, finishes before the slope is captured. |
| `τ` | flare time constant | Several times the pitch-to-sink response time below; the flare's ground run, a few `speed · τ`, short against the runway above. |
| `v_td` | touchdown sink | What the gear survives, with margin. `powered_descent.ks` found no impact tolerance among a `Part`'s suffixes to derive one from. |
| gate height | where stability is judged | High enough that a go-around's sink reversal completes above the ground. |
| approach speed | held on the slope | A property of the craft: a margin over its stall speed at landing weight. Supplied per craft, not tuned. |

The principled replacement for approach speed is an approach *angle of attack*: holding
it gives the same stall margin at any weight with no number per craft beyond the stall
angle. Deferred until the speed-held version has flown.

## What is not yet known

1. **The runway.** Coordinates, heading, length, elevation, half-width: `survey_runway.ks`
   marks `a`, `b`, `edge`.
2. **Terrain under each approach**: the survey's profile and its `ang` column. This fixes
   which direction to land in as much as it fixes `γ`.
3. **Whether radar altitude sees the pavement.** The survey reads `BOTTOMALTRADAR` and
   `ALT:RADAR` with the wheels on the runway. Near zero means the flare can use it as is;
   near `surface − terrain` means radar sees through to the ground beneath and flare
   height has to be `Bounds:BOTTOMALT − h_thr` instead.
4. **How the existing loops settle.** `autopilot.ks` has flown; its CSVs are untracked and
   have not been read against this design. `L` and the intercept clamp need the heading
   loop's settling time and overshoot after a waypoint switch; the gate's speed bound
   needs `sperr` through a turn.
5. **Signs.** Which way `xtk` is positive, and that `course_cmd` turns toward the line:
   a sign check on the first engagement, like those in `autopilot.ks`.

## Flights

One instrumented change per flight. New columns over `autopilot.ks`'s row: `phase`, `d`,
`xtk`, `course` (the commanded course), `href`, `gsdev`, `sink`, `hwheel`.

1. **Virtual runway.** `h_thr` raised about 3 km, so the whole approach is flown in clear
   air and the gate always goes around. Signatures, with bounds to be stated before the
   flight from item 4 above: peak `|xtk|` after capture and its time to settle; peak
   `|gsdev|` after slope capture and its time to settle; `cmd − pitch` at capture, which
   shows whether the fed-forward attitude was right; `xtk`, `gsdev` and `sperr` at the
   gate.
2. **Real approach, forced go-around.** Witnesses `hwheel` against the real pavement, the
   gate's verdict, and the height lost in the go-around.
3. **Flare.** `sink` against `hwheel / τ + v_td` through the flare, and `sink` on the row
   before `LANDED`.
4. **Rollout.** `xtk` from touchdown to stop.
