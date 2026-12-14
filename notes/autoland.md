# Autoland: a powered approach, flare and rollout

*Design register for `reference/original/autoland.ks`. **Not built, and nothing here is
flown.** `reference/original/survey_runway.ks` exists and is unflown; it supplies the
runway and terrain numbers this design leaves blank. Companions:
`autopilot-envelope-design.md` (the control layers this stands on, and the envelope card
the approach speed belongs to) and `powered-descent-invariants.md` (where the gate and
refusal structure comes from).*

## Scope

The pilot hand-flies to a rough final: inside the capture box, pointed within the
intercept clamp of the runway heading, below the approach slope, with jet fuel aboard.
The script takes it from there to a stop on the pavement.

Out of scope, by choice:

- **Dead-stick.** Without thrust the total energy is not controllable, only its split:
  the slope is whatever the airframe's drag gives, and no go-around exists. Centreline
  tracking, flare and rollout are the same either way.
- **Everything between entry and final.** Taking over from the end of an entry needs an
  energy-management phase that spends altitude and speed to arrive in the capture box.
- **Wind.** Stock KSP has none, so the nose and the ground track agree and there is no
  crab to remove before touchdown.

## The premise: guidance over an unchanged control law

`autopilot.ks` already separates guidance from control. Its control law takes three
things — a heading error, an altitude target, a speed target — and flies them through the
heading cascade and TECS. Its guidance is a waypoint chase that supplies the first and
holds the other two constant. An approach is a different guidance layer supplying the
same three, each now a function of where the aircraft is relative to a line:

```
cross-track xtk --> course cmd --> hdg_err  \
slope dev gsdev --> gamma_cmd                >  autopilot.ks's control law, unchanged
approach speed  --> acmd                    /
```

The control law is to be lifted out of `autopilot.ks` into a library both scripts load,
so an envelope fix is made once. The lift follows `autopilot.ks`'s own verification
flights and gets a flight of its own: it moves code that has flights behind it, and its
signature is that nothing moved.

Steering at the bearing to a waypoint arrives over the point on whatever heading the
approach happened to have. A runway needs the aircraft *on a line*, travelling along it,
in two planes at once; that is the whole of what is new.

**Lateral.** `course_cmd = rwy_hdg − atan(xtk / L)`, clamped to an intercept angle, and
`hdg_err` is that course less the compass heading. Far from the line this flies a fixed
intercept; near it, the commanded course turns onto the runway heading in proportion to
the offset. If the heading loop delivered the course instantly, `xtk` would decay with
time constant `L / speed`; `L` is therefore a time, expressed as a distance.

**Vertical.** TECS's altitude demand is `vs_cmd = (target_alt − altitude) / tau_alt`. On
the slope the target moves, so the demand gains the target's own rate:

```
vs_cmd = −groundspeed · tan(γ) − gsdev / tau_alt
```

The first term is the descent that stays on the slope with no error at all, and the
second closes whatever error there is. Without the first, the aircraft could only descend
by trailing the slope, high by `tau_alt` times the sink rate. This is the same reasoning
as `aoa_at_engage`: what a loop cannot supply at zero error is fed forward.

**Speed.** `target_spd` is the approach speed, and TECS's `acmd` does the rest. The
coupling an approach is known for — pitching up to regain the slope bleeds speed toward
the stall — is what TECS exists to remove: a craft low and on speed has a total-energy
error, which is the throttle's, not a balance error for pitch to trade speed against.
`aoa_clamp_` bounds the pitch setpoint against the stall regardless.

**The idle rail bounds the slope.** TECS's income limiter caps a climb demand the engines
cannot fund; nothing caps a descent the airframe cannot *shed*. On a slope steeper than
the craft's idle glide at approach speed, gear down, the throttle rails at closed, the
energy error stands, and with speed served first the aircraft rides high. So `γ` has a
craft-dependent upper bound — the idle glide angle in landing configuration — and that
angle is also the only slope a dead-stick approach can fly.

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

| Phase | Guidance supplies | Leaves when |
|---|---|---|
| INTERCEPT | constant altitude; centreline capture; approach speed; gear down | `gsdev` rises through zero |
| SLOPE | `vs_cmd` on the slope; centreline; approach speed | wheel height falls through the gate height |
| FLARE | `sink_cmd = h / τ + v_td`; throttle closed; pitch flies flight path alone | `ship:status` reads `LANDED` |
| ROLLOUT | brakes; wheel steering holds the centreline | stopped |
| GO-AROUND | runway heading, a climb to a safe altitude, approach speed | at that altitude, then released to the pilot |

**The slope is met from below, in level flight.** Capture is then a transition out of
altitude hold, and the reference comes down to the aircraft instead of the aircraft
chasing it.

**Deceleration and gear happen in INTERCEPT.** Slowing to approach speed and dropping the
gear are each an energy transient and a trim change. In level flight TECS meets them one
at a time; on the slope they would stack on the capture.

**The gate is refusal**, as in the powered descent, where declining to ignite is the
abort. At the gate height the approach is either stable — `xtk` inside the pavement's
half-width, `gsdev`, speed error and angle of attack inside bounds — or the script goes
around. It does not try to rescue an approach below the gate. The entry conditions are
refusal too: outside the capture box the script declines to engage and says why.
Go-around needs no special control: a higher altitude target is an energy error, and
TECS opens the throttle for it.

**Flare leaves TECS.** Commanding sink in proportion to height makes height decay
exponentially onto the runway, with `v_td` left over as the touchdown sink so the wheels
arrive in finite time. It begins where the commanded sink equals the sink already being
flown, `h_flare = τ · (speed · sin γ − v_td)`, so there is no step at the handover. With
the throttle closed TECS would spend pitch protecting speed and let the height go, which
is the wrong priority within a few metres of the ground: in the flare pitch tracks flight
path only, and speed is allowed to bleed. Height is `Bounds:BOTTOMALTRADAR` from a box
captured after the gear is down (`kos-facts.md`: the box goes stale on a shape change).

## Tunables, and what argues each

None has a value yet. All are unflown.

| Tunable | What it is | The argument that sets it |
|---|---|---|
| `γ` | approach slope | Above the steepest terrain angle on that approach (survey `ang`) plus clearance; below the craft's idle glide angle in landing configuration; and shallow enough that the flare can arrest `speed · sin γ`. |
| `L` | lateral lookahead | `L / speed` must be several times the heading loop's own settling time, or the outer loop outruns the inner and oscillates. |
| intercept clamp | largest angle to the centreline | Small enough that the turn onto the line, at the approach bank limit's turn radius, finishes before the slope is captured. |
| approach bank limit | bank clamp below cruise's `bank_max` | Load factor multiplies stall speed by `√n`; the limit is the `n` whose stall speed still sits under the approach speed with margin. |
| `τ` | flare time constant | Several times the pitch-to-sink response time below; the flare's ground run, a few `speed · τ`, short against the runway above. |
| `v_td` | touchdown sink | What the gear survives, with margin. `powered_descent.ks` found no impact tolerance among a `Part`'s suffixes to derive one from. |
| gate height | where stability is judged | High enough that a go-around's sink reversal completes above the ground. |
| approach speed | held on the slope | An envelope-card entry: a margin over the craft's stall speed at landing weight. Supplied per craft, not tuned. |

The principled replacement for approach speed is an approach *angle of attack*: holding
it gives the same stall margin at any weight, from the envelope card's stall angle alone.
Deferred until the speed-held version has flown.

## What is not yet known

1. **The runway.** Coordinates, heading, length, elevation, half-width: `survey_runway.ks`
   marks `a`, `b`, `edge`.
2. **Terrain under each approach**: the survey's profile and its `ang` column. This fixes
   which direction to land in as much as it fixes `γ`.
3. **Whether radar altitude sees the pavement.** The survey reads `BOTTOMALTRADAR` and
   `ALT:RADAR` with the wheels on the runway. Near zero means the flare can use it as is;
   near `surface − terrain` means radar sees through to the ground beneath and flare
   height has to be `Bounds:BOTTOMALT − h_thr` instead.
4. **How the heading loop settles.** `autopilot.ks` marks `hdg_pid` and `n_max` unflown.
   `L` and the intercept clamp need its settling time and overshoot after a waypoint
   switch, read from a CSV.
5. **The idle glide angle in landing configuration**, per craft: `gamma` at closed
   throttle, gear down, approach speed held by pitch. One descent measures it.
6. **Signs.** Which way `xtk` is positive, and that `course_cmd` turns toward the line:
   a sign check on the first engagement, like those in `autopilot.ks`.

## Flights

One instrumented change per flight. New columns over `autopilot.ks`'s row: `phase`, `d`,
`xtk`, `course` (the commanded course), `href`, `gsdev`, `hwheel`. `gcmd`, `gamma` and
`sperr` are already there.

1. **Virtual runway.** `h_thr` raised about 3 km, so the whole approach is flown in clear
   air and the gate always goes around. Signatures, with bounds to be stated before the
   flight: peak `|xtk|` after capture and its time to settle; peak `|gsdev|` after slope
   capture and its time to settle; `thr` against its closed rail on the slope, which
   shows whether `γ` is inside the idle glide; `xtk`, `gsdev` and `sperr` at the gate.
2. **Real approach, forced go-around.** Witnesses `hwheel` against the real pavement, the
   gate's verdict, and the height lost in the go-around.
3. **Flare.** Sink, `tas · sin(gamma)`, against `hwheel / τ + v_td` through the flare,
   and on the row before `LANDED`.
4. **Rollout.** `xtk` from touchdown to stop.
