# Autoland: a powered approach, flare and rollout

*Design register for `reference/original/autoland.ks`. The script flies the approach as
far as the gate and goes around; flare and rollout are designed here and not built.
Two flights are behind it, below; the second flew a whole approach to a virtual runway. `reference/original/survey_runway.ks` has surveyed the KSC
runway: `survey_runway_17549952.csv` to 40 km in a corridor 2 km either side, and
`survey_runway_17548327.csv` to 200 km, 5 km either side. Companions: `autopilot-envelope-design.md` (the
control layers this stands on, and the envelope card the approach speed belongs to) and
`powered-descent-invariants.md` (where the gate and refusal structure comes from).*

## Scope

The script is engaged anywhere within reach of the runway, in whatever attitude, with jet
fuel aboard. It levels off, flies to a fix on the extended centreline, lines up, and
flies the approach. The design takes it from there to a stop on the pavement; the
script, so far, to the gate.

Out of scope, by choice:

- **Dead-stick.** Without thrust the total energy is not controllable, only its split:
  the slope is whatever the airframe's drag gives, and no go-around exists. Centreline
  tracking, flare and rollout are the same either way.
- **Everything between entry and final.** Taking over from the end of an entry needs an
  energy-management phase that spends altitude and speed to arrive in the capture box.
- **Wind.** Stock KSP has none, so the nose and the ground track agree and there is no
  crab to remove before touchdown.

## The premise: guidance over an unchanged control law

The control law takes a heading error, an altitude target and a speed target, and flies
them through the heading cascade and TECS. `autopilot.ks`'s guidance is a waypoint chase
that supplies the first and holds the other two constant. An approach is a different
guidance layer supplying the same three, each now a function of where the aircraft is
relative to a line:

```
cross-track xtk --> course cmd --> hdg_err  \
slope height    --> target_alt, vs_ff        >  flight_control.ks, unchanged
approach speed  --> target_spd              /
```

The control law is `reference/original/flight_control.ks`, which both scripts load, so
an envelope fix is made once. `control_engage()` takes the controls and returns the law
as delegates; each pass, guidance calls

```
control_tick:call(hdg_err, target_alt, vs_ff, target_spd, bank_limit, turn_hold)
```

and the approach differs from the waypoint chase only in what it passes: `vs_ff` is the
rate the altitude target is itself moving, zero for a held altitude, and `bank_limit` is
the bank the heading loop may command. The library's log columns come first in a row and
each script adds its own after them.

Steering at the bearing to a waypoint arrives over the point on whatever heading the
approach happened to have. A runway needs the aircraft *on a line*, travelling along it,
in two planes at once; that is the whole of what is new.

**Lateral.** `course = rwy_hdg − atan(xtk / L)`, clamped to an intercept angle, and
`hdg_err` is that course less the compass heading. Far from the line this flies a fixed
intercept; near it, the commanded course turns onto the runway heading in proportion to
the offset. If the heading loop delivered the course instantly, `xtk` would decay with
time constant `L / groundspeed`, so the tunable is that time, `tau_xtk`, and
`L = tau_xtk · groundspeed`. `xtk` is positive to the right of the landing direction,
and `rwy_hdg` is the centreline's heading abeam the aircraft, since a great circle's
compass heading changes along it.

**Vertical.** TECS's altitude demand is `vs_cmd = (target_alt − altitude) / tau_alt`. On
the slope the target moves, so the demand gains the target's own rate:

```
vs_cmd = −closing speed · tan(γ) − gsdev / tau_alt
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

The runway is two surveyed points on the centreline: the threshold the approach arrives
over, and a far point, normally the other end. They give the line and its heading. The
threshold's altitude, `h_thr`, is given separately.

- `d`: ground distance still to fly to the threshold, measured along the centreline to
  the point abeam the aircraft; negative once past it.
- `xtk`: distance off the extended centreline, signed.
- `href = h_thr + d · tan(γ)`, compared against `ship:altitude`. Altitude above sea
  level, not the vertical component of a straight-line vector to the threshold: the
  ground falls away from a tangent line by `d² / 2R`, which on Kerbin (R = 600 km) is
  330 m at 20 km out. A straight line would read that as slope error.
- `gsdev = ship:altitude − href`, metres, positive above the slope.

`h_thr` is the pavement's altitude, from `Bounds:BOTTOMALT` with a craft parked on it.
A virtual runway, in clear air, is placed from the aircraft (below).

## The KSC runway, surveyed

From `survey_runway_17549952.csv`, marks taken with a rover parked on the pavement.

| | |
|---|---|
| west end, `a` | -0.048561, -74.727906, pavement 69.11 m ASL |
| east end, `b` | -0.049669, -74.488871, pavement 68.78 m ASL |
| length | 2503 m |
| heading | 090.27 eastbound, 270.27 westbound |
| half-width | 23.1 m: the edge mark's distance off the `a`-`b` line, so only as good as the marks' placement on the centreline |

**Radar altitude reads the pavement.** Parked, `BOTTOMALTRADAR` read -0.07 to -0.09 m at
all three marks and `TERRAINHEIGHT` came within 0.1 m of the pavement's altitude. The
flare can take wheel height from `BOTTOMALTRADAR` as it is.

**Terrain.** The survey's `ang` is how far above the horizontal the highest ground in its
corridor stands, seen from the nearer threshold. The 200 km survey's corridor is 5 km
either side, so its `ang` near the runway is set by hills well off the approach, up to
9.4 deg from one 5 km south; the 40 km survey's 2 km corridor is the one the slope is
judged against.

- *Westbound, over the east end.* Open sea from under 2 km out, to 200 km. Nothing stands
  above the threshold.
- *Eastbound, over the west end, inside 40 km.* The largest `ang` is 2.25 deg, a 246 m
  hill 4.5 km out and 2 km north of the centreline. A 3 deg slope clears it by 59 m and
  every other hill inside 40 km by more.
- *Eastbound, beyond 40 km.* A range stands across the centreline from 44 to 64 km out.
  Under the centreline it is above 2.4 km from 46 to 56 km, with summits of 4879 m at
  51 km and 4908 m at 54 km; 5 km to either side it is 2.2 to 4.6 km over that stretch.
  West of it the ground falls to the sea by 150 km.

**The terrain figures have one witness.** Every height here is `TERRAINHEIGHT` asked of a
point far from the vessel, by a script with two runs behind it; no other instrument has
checked that call anywhere but on the runway. A radar altimeter read over -0.024,
-79.884, where the survey puts 4908 m, would be a second.

**Both directions are flown; they differ in where the slope can be met.** Westbound there
is no terrain, and the slope can be captured at any distance. Eastbound the slope is
captured inside the range: a 3 deg slope is 2.2 km up at 40 km out and is in the
mountains from 44 km. An aircraft arriving from the west crosses the range above it and
descends on the near side to the altitude it will hold, which is the pilot's to fly; the
script takes over from there. The script's defaults land eastbound.

**The level leg is not checked against terrain.** The script holds one altitude
until the slope arrives, and again after a go-around or a missed approach,
tracking the centreline until the pilot takes the aircraft. Inside 40 km eastbound the
ground in the 5 km corridor stays under 1.4 km. Engaged west of the range, or left to
fly on westbound after a go-around, an aircraft below 5 km is pointed at it: the range
begins 44 km west of the west threshold.

## Phases and gates

| Phase | Guidance supplies | Leaves when |
|---|---|---|
| LEVEL | wings level; the altitude and speed targets follow the aircraft, so only the rates are nulled | the flight path has stayed within `level_within` of level for `level_for` |
| FIX | the altitude held; the bearing of the fix; approach speed | within a turn radius of the fix, or abeam it close by and below the slope |
| INTERCEPT | constant altitude; centreline capture; approach speed | to SLOPE once the slope has come down to the aircraft inside the corridor; to MISS on passing the threshold without it |
| MISS | constant altitude; centreline | the pilot takes the aircraft |
| SLOPE | `vs_cmd` on the slope; centreline; approach speed | height above the runway falls through the gate height, the threshold is passed, or the corridor is left |
| FLARE | `sink_cmd = h / τ + v_td`; throttle closed; pitch flies flight path alone | `ship:status` reads `LANDED` |
| ROLLOUT | brakes; wheel steering holds the centreline | stopped |
| GO-AROUND | the centreline, a climb back to the altitude held in INTERCEPT, approach speed | the pilot takes the aircraft |

**The fix is what makes the start position not matter.** It stands on the extended
centreline. Steering at it first means lining up always begins on the centreline with a
known length of it ahead, whatever direction the aircraft came from.

**The speed is the aircraft's, and the fix is placed to suit it.** The script does not
know a craft's stall speed, so it holds the speed asked for, or the one levelled off
at, and never a slower one of its own choosing. What speed changes is how much
centreline is needed to line up in, since the turn radius goes as speed squared; so the
fix is put that much further out than the point where the slope arrives. The second
flight reached the fix 34 deg off the centreline's heading at 151 m/s and was within
50 m of the line 11 km later; half a turn radius and three of the cross-track law's
time constants come to 11.1 km at that speed, and that is the room allowed. It gives a
fix 30.7 km out at 150 m/s and 35.2 km at 200. Eastbound into KSC the fix is put no
further than 38 km, short of the range, so above about 230 m/s the room is less than
wanted. An aircraft that reaches the fix heading away from the runway needs more room
than this allows at any speed; it lines up late, and takes the slope from above or
misses.

**A virtual runway is placed from the aircraft, not the aircraft from the runway.** With
no runway altitude given, the script puts the threshold where the slope meets the
altitude being flown `virtual_capture` short of it. The whole approach is then flown at
that altitude until the slope, with no climb to reach it: a climb rails the
throttle, and the control law misbehaves there (`autopilot-envelope-design.md`).

**Levelling off comes first, because what is held is what the aircraft levels off at.**
The first flight was engaged in a 9 deg dive and held the altitude it was passing
through and a speed it could not keep level. So the script takes the aircraft in any
attitude and hands the control law targets that follow it — the altitude target is the
present altitude and the speed target the present speed — which leaves no error to
chase, only the climb rate and the acceleration to null. When the flight path has stayed
level for one of the altitude loop's time constants, that altitude is the one held, and
that speed if none was given.

**The approach is planned once level, and nothing about the aircraft's state is
refused.** The script has the elevator and the throttle, so an altitude or speed the
approach cannot be flown from is changed, not handed back. For a real runway, the
default, the altitude held is `approach_alt`, a figure that belongs to the runway and
the direction as the coordinates do: an aircraft above it descends on the way to the
fix and one below it climbs. For a virtual runway it is the altitude levelled off at,
raised if need be to the lowest such a runway clears the ground from. The speed held is the one wanted.

**Terrain on the way to the fix is the pilot's.** The script is started where nothing
stands between the aircraft and the fix at the altitudes it will pass through on the
way down to `approach_alt`. Inside the fix, the ground is the survey's: within 5 km
either side of the centreline it reaches 770 m, 330 m under `approach_alt`. Beyond the
fix it rises, to 995 m by 38 km and 1362 m at 39 km, so an aircraft carried past the
fix at `approach_alt` has less under it the further it goes.

**The slope is met from below, in level flight, when the approach goes as planned.**
Capture is then a transition out of altitude hold, and the reference comes down to the
aircraft instead of the aircraft chasing it. An aircraft still above the slope when it
is inside the corridor — it reached the fix high, or lined up late — takes the slope up
from above only while a descent at twice the slope's angle would regain it before the
gate. Otherwise it stays level, and the approach is missed on passing the threshold.

**Deceleration happens on the way to the fix.** Slowing to approach speed is an energy
transient and a trim change. In level flight TECS meets it alone; on the slope it would
stack on the capture.

**The gear comes down 1 km from the threshold**, the pilot's figure: any earlier it is
only drag. On a 3 deg slope that is 52 m up, below the 60 m gate, so two things follow.
The script as it stands, which goes around at the gate, lowers the gear only if it is
still above the slope 1 km out. And once
a landing is built, the gear's drag and trim change arrive after the approach has been
judged stable and a few seconds before the flare; the idle glide the slope is bounded
by is then the clean one for all but the last kilometre.

**The gate is refusal**, as in the powered descent, where declining to ignite is the
abort. At the gate height the approach is either stable — `xtk` inside the pavement's
half-width, `gsdev`, speed error and angle of attack inside bounds — or the script goes
around. It does not try to rescue an approach below the gate. Until the flare is built
there is nothing to pass the gate to, so the script goes around at the gate whatever the
approach looks like. Go-around needs no special control: a higher altitude target is an energy
error, and TECS opens the throttle for it.

**Flare leaves TECS.** Commanding sink in proportion to height makes height decay
exponentially onto the runway, with `v_td` left over as the touchdown sink so the wheels
arrive in finite time. It begins where the commanded sink equals the sink already being
flown, `h_flare = τ · (speed · sin γ − v_td)`, so there is no step at the handover. With
the throttle closed TECS would spend pitch protecting speed and let the height go, which
is the wrong priority within a few metres of the ground: in the flare pitch tracks flight
path only, and speed is allowed to bleed. Height is `Bounds:BOTTOMALTRADAR` from a box
captured after the gear is down (`kos-facts.md`: the box goes stale on a shape change).

## Tunables, and what argues each

Values are in `autoland.ks`, each marked unflown or citing the log that flew it. Flare `τ` and `v_td` have no value;
the flare is not built.

| Tunable | What it is | The argument that sets it |
|---|---|---|
| `γ` | approach slope | Above the steepest terrain angle on that approach (survey `ang`) plus clearance; below the craft's idle glide angle in landing configuration; and shallow enough that the flare can arrest `speed · sin γ`. |
| `tau_xtk` | time to close a cross-track offset | Several times the heading loop's own settling time, or the outer loop outruns the inner and oscillates. |
| intercept clamp | largest angle to the centreline | Small enough that the turn onto the line, at the approach bank limit's turn radius, finishes before the slope is captured. |
| approach bank limit | bank clamp below cruise's `bank_max` | Load factor multiplies stall speed by `√n`; the limit is the `n` whose stall speed still sits under the approach speed with margin. |
| `τ` | flare time constant | Several times the pitch-to-sink response time below; the flare's ground run, a few `speed · τ`, short against the runway above. |
| `v_td` | touchdown sink | What the gear survives, with margin. `powered_descent.ks` found no impact tolerance among a `Part`'s suffixes to derive one from. |
| `corridor` | half-width inside which the descent is flown | The flank of the survey the slope's terrain clearance was read from. |
| `line_up_radii`, `line_up_taus` | room to line up in, in turn radii and `tau_xtk` | What the second flight used, arriving 34 deg off the centreline's heading. |
| `fix_min`, `fix_max` | nearest and furthest the fix is put | The distance that has flown; eastbound into KSC, short of the range at 44 km. |
| `virtual_capture` | where the slope meets the held altitude, for a virtual runway | Sets the length of the descent to be witnessed. |
| `virtual_floor` | lowest a virtual runway is placed | Above the highest ground the survey shows inside 40 km. |
| `approach_alt` | altitude held to the slope, real runway | The highest ground the survey shows under the centreline between the fix and the slope, cleared by several times the altitude error seen in a deceleration. |
| `capture_min`, `capture_max` | nearest and furthest the slope may be met | Enough slope to be established on before the gate; a third of the centreline inside the fix left to line up in. |
| `level_within`, `level_for` | what counts as having levelled off | Level for one of the altitude loop's time constants, so the loop has had that long to act. |
| `gear_dist` | where the gear is lowered | The pilot's figure; earlier is drag for nothing. |
| gate height | where stability is judged | High enough that a go-around's sink reversal completes above the ground. |
| approach speed | held on the slope | An envelope-card entry: a margin over the craft's stall speed at landing weight. Supplied per craft, not tuned. |

The principled replacement for approach speed is an approach *angle of attack*: holding
it gives the same stall margin at any weight, from the envelope card's stall angle alone.
Deferred until the speed-held version has flown.

## What is not yet known

0. **What speed to approach at.** With none given the script holds whatever speed the
   aircraft levelled off at, which is a cruise speed, not an approach speed. The
   craft-free answer is an angle of attack: slow until the wing is at a set fraction of
   its stall angle and hold that. Not built.

1. **How the heading loop behaves at approach speed.** Its time constant should be
   `speed / (1.5 g)`, from the bank its gain commands and the turn rate that bank gives.
   `autopilot_44341.csv` agrees at one condition: heading error fell from 8.8 to 4.8 deg
   in 12.2 s at 285 m/s, a time constant of 20 s against the 19 s predicted. That flight
   was riding its angle-of-attack clamp with the altitude cycling a kilometre either
   way, so it says nothing about overshoot. `autopilot_17548273.csv`, the first flight on
   `flight_control.ks`, is a second condition and a clean one: 24.4 to 9.1 deg in 12.9 s
   at 190 m/s, 13.1 s against 12.9 predicted, and the error stopped at -0.1 deg without
   overshooting. `autopilot_17548321.csv` is looser: 18.9 s against 16.2 at about
   237 m/s, through an altitude excursion. At 100 m/s the prediction is 7 s, a third of `tau_xtk`; no log yet shows
   it.
2. **The idle glide angle**, per craft: `gamma` at closed throttle, gear up, approach
   speed held by pitch. One descent measures it. A
   craft whose idle glide is shallower than the slope cannot hold speed on it on throttle
   alone.
3. **Signs** are witnessed for a centreline to the aircraft's left (the first flight,
   below); the mirror case is not.
4. **Other runways.** Only KSC is surveyed.
5. **The path to the fix is not checked against terrain**, nor the level-off before it
   or the turn-about at it.
6. **Above about 250 m/s near sea level the pitch loop oscillates on the light craft**
   (`autopilot-envelope-design.md`): dynamic pressure, not anything this script asks
   for. `autoland_17548399.csv` was given up after 10 s of it, in the level-off.
7. **Meeting the slope from above** is unflown, and the twice-the-slope descent it is
   allowed assumes the craft can hold speed that steeply at idle, which is not known.
8. **The turn-about at the fix** is unflown and is not given room.
   An aircraft still slowing when it reaches the fix turns wider than planned.
   So is the level-off: if the pitch does not settle, the flight path never stays level
   and the script waits in `LVL`.
9. **The fed-forward descent rate takes the nose for the track.** It uses the nose's
   angle off the centreline to find the speed along it; with sideslip the two differ.
10. **Control tick period.** One pass of `autopilot.ks`'s loop takes about 0.09 s at
   `config:ipu` 200 (`autopilot_17548321.csv`), so some 900 instructions; this script's pass does more arithmetic. Its `dt` column
   on first run says whether the loop still samples fast enough for gains witnessed at
   that step.

## The first flight

`autoland_17549015.csv`, on a virtual runway at 3000 m. It was engaged 32 km out and
1.5 km right of the centreline, heading 179 against a runway heading of 090, in a 9 deg
dive at 295 m/s. All four entry conditions passed.

What it witnessed:

- **Signs.** South of an eastbound centreline read as positive `xtk`; the course was
  060, the runway heading turned 30 deg toward the line; the aircraft turned left onto
  it and `hdgerr` shrank throughout.
- **The turn.** 1.14 deg/s at 30 deg of bank, against 1.12 from `g tan(bank) / speed`. At
  295 m/s that is a radius of 15 km, so `xtk` grew to 15.8 km before it began to close.
- **The interlock.** The slope arrived at 73 s with `xtk` at 15.7 km; the phase went to
  `MISS` and no descent was made.
- **Pass time.** `dt` 0.098 s against `autopilot.ks`'s 0.09.

What it showed wrong with the entry conditions as they then stood:

- Within 90 deg of the runway heading admits an aircraft flying almost square to it.
- The speed held is the speed at engagement, here a dive speed the craft could not hold
  level: the throttle sat above 0.9 from 22 s and the altitude went 690 m under the
  altitude being held.
- `tau_xtk` and `bank_limit` are argued for approach speeds. At 295 m/s the heading
  loop's time constant equals `tau_xtk` and the turn radius is larger than the corridor
  by a factor of seven.
- The altitude held is the altitude at engagement, taken mid-dive.

The level-off, the fix, and the script choosing its own altitude and speed answer these.
They are unflown.

The pitch oscillated through the whole flight, 8 deg from one row to the next at the
median. That belongs to the control law under a railed throttle and is registered in
`autopilot-envelope-design.md`.

## The second flight: a whole approach

`autoland_17548781.csv`, engaged 59 km west of the threshold and 21 km south of the
centreline at 6720 m and 251 m/s, descending at 3.6 deg. Virtual runway; `config:ipu`
2000, `dt` 0.02 s. Every phase ran in order and none was missed.

| Phase | From | What happened |
|---|---|---|
| `LVL` | 0 s | Flight path from -3.6 to within 1 deg in 5 s; planned at 10 s on 6677 m and, wanting 251 m/s, 151 m/s. |
| `FIX` | 10 s | Slowed 100 m/s in 74 s with the throttle closed for 16 of them; altitude went 112 m high, then 90 m low, and was inside 5 m from 110 s. Reached the fix's turn radius at 194 s, 2.2 km off the line and 34 deg off its heading. |
| `INT` | 194 s | Inside the corridor within seconds; crossed the line and overshot 149 m; inside 50 m from 270 s, 11 km of the 20 km of room used. Largest bank 15.5 deg. |
| `SLP` | 354 s, 9.9 km out | Trailed the slope by 44 m at 10 s, inside 10 m from 30 s, then 4 m high and steady at a flight path of -3.0. Throttle 0.22 to 0.29; speed within 2 m/s. |
| `GA` | 414 s, 54 m above the runway | Climbing back when the pilot took the aircraft at 427 s. |

What it settles and what it leaves:

- **The slope is inside this craft's idle glide at this condition**, with the throttle a
  quarter open: 151 m/s at 6.5 km, q under 6 kPa. Lower and slower is not shown.
- **The 44 m at capture is the fed-forward rate arriving as a step.** The descent rate
  is 7.9 m/s and the altitude loop's time constant 5 s; their product is 40 m. Beginning
  the descent that much before the slope arrives would remove it.
- **A standing 11 to 13 m to the right of the line**, with the heading error at -0.2 to
  -0.3 deg and no bank. The heading loop has no integral, so a quarter of a degree
  between where the nose points and where the aircraft goes is held as an offset of
  `tau_xtk` times groundspeed times its tangent, which is 13 m. The pavement's half-width
  is 23 m.
- **The fix was reached heading toward the runway.** The turn-about, and the room
  estimated for it, are still unflown.
- **Pitch followed its command** within 0.05 deg at the median with the control law run
  every tick, at q 5.5 to 16. The oscillation above q 27 is not tested by this flight.

## Flights

One instrumented change per flight. Columns `autoland.ks` adds to the control law's:
`phase` (`LVL`, `FIX`, `INT`, `SLP`, `GA` or `MISS`), `fixd`, `d`, `xtk`, `course` (the commanded course), `href`, `gsdev`, and `hrwy`, the
altitude above `h_thr`. `gcmd`, `gamma` and `sperr` are the control law's. Wheel height
off the bounds box, `hwheel`, arrives with the flare.

1. **Virtual runway.** Placed from the aircraft, so the whole approach is flown in clear
   air, and the gate always goes around. Signatures, with bounds to be stated before the
   flight: peak `|xtk|` after capture and its time to settle; peak `|gsdev|` after slope
   capture and its time to settle; `thr` against its closed rail on the slope, which
   shows whether `γ` is inside the idle glide; `xtk`, `gsdev` and `sperr` at the gate.
2. **Real approach, forced go-around.** `run autoland.` now flies this. It witnesses the
   descent to `approach_alt` on the way to the fix, `hrwy` against the real pavement at
   the gate, the height lost in the go-around (11 m on the virtual runway), and the
   pitch loop at the low-altitude dynamic pressures the first flights oscillated at.
3. **Flare.** Sink, `tas · sin(gamma)`, against `hwheel / τ + v_td` through the flare,
   and on the row before `LANDED`.
4. **Rollout.** `xtk` from touchdown to stop.
