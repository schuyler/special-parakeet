# kOS facts, verified

*Settled from the docs and from the live game through `util/kos_bridge.py`. Don't
re-litigate these; if one turns out to be wrong, fix it here.*

- `nd:ORBIT` is the post-burn orbit patch. It **survives into and out of a `lexicon`**,
  and `remove` works on a node fetched back out.
- `orbit_at(t, orbit_)` (`reference/core/kepler.ks`) takes a **TimeStamp, not a scalar**.
  It works on a node's orbit, walked backward.
- A node patch answers `ORBIT:TRUEANOMALY` out of its cached state at `ORBIT:EPOCH`, and
  **that epoch is the node's own time**, while `ORBIT:POSITION` is the position *now*.
  Mix the two and the prediction comes out rotated by the true anomaly the patch sweeps
  between now and the node. Take the anomaly from `true_anomaly(time, orbit_)` instead —
  the same number on a live orbit. Measured 2026-07-25 over the Mun: eight nodes walked
  once around one orbit, the error tracked the sweep to 0.01 deg the whole way, 27 deg
  at a 200 s lead and 174 deg at 1200 s.
- `geoposition_at(t, orbit_, pos)` works for times before now; passing `pos` matches
  letting it recompute.
- `body:angularvel` is in **radians**/sec, so `|ω|·r ≡ 2π·r/T`.
- `geopositionlatlng(lat, lng)` works for arbitrary lat/lng, off-rails.
- **No body-global maximum-terrain suffix exists.** `TERRAINHEIGHT` is per
  `GeoCoordinates` only. Minmus peaks ≈ 5.7 km.
- Function forward references are fine.
- `orbital_speed` is defined once, in `reference/core/kepler.ks`. Pass orbit objects, not
  scalars — it reads the sma off the orbit.
- `r(pitch, yaw, roll)` applies its angles **roll, then pitch, then yaw**, and a
  **positive first angle turns the nose down** — negate it to pitch up. The docs give the
  order but not the sign; the sign is from a flight.
- A `Direction`'s top vector is only defined for the ones you build: `prograde` and friends
  carry an undocumented roll reference, so an `r()` about them turns about an unnamed axis.
  `lookdirup(fore, top)` fixes both vectors and makes the pitch axis the one you meant.
- kOS binds a script's `parameter` values *before* `run common.`, so a tunable whose
  default depends on an imported constant needs a sentinel (this repo uses -1) resolved
  after the imports.
- `ship:bounds` (a `Bounds`) is **expensive to obtain and should be captured once**:
  computing it walks every part's own bounds and re-runs the coordinate transforms.
  Suffixes read off an already-captured box are cheap — the "absolute" ones
  (`bottomaltradar`, `bottomalt`, `absmin`, `absmax`, `abscenter`, `absorigin`, `facing`,
  `furthestcorner`) **recompute themselves from the ship's current position/attitude on
  every read**, so a box captured once still tracks rotation and translation correctly.
  The box **goes stale on a shape change** — gear, solar panels, and cargo bay doors
  deploying or retracting, robotic parts moving, docking/undocking, staging, or a control-
  orientation change — so capture only after the shape that matters has settled.
  `bottomaltradar` is the radar-altitude reading from the box's lowest corner: the height
  of the craft's lowest point above the ground, as opposed to `alt:radar`, which reads
  from the part-tree origin and can sit metres above where the craft actually touches.
- A `Bounds`'s `SIZE` suffix is the vector from `RELMIN` to `RELMAX` — the ray diagonally
  across the whole box (equal to `EXTENTS * 2`), expressed in the box's own reference
  frame, so its `:mag` is a frame-independent diagonal length
  (ksp-kos.github.io/KOS/structures/vessels/bounds.html, verified 2026-07-27).
- **Not writing a raw control axis is not releasing it.** `SHIP:CONTROL` belongs to the
  vessel, not the program, so an axis keeps whatever was last written into it — including
  by an earlier run — and kOS goes on applying that value to any script holding raw
  control. A `mainthrottle` of 0.5 left by a previous run still reached the engines of a
  script that had stopped writing the axis. `SET SHIP:CONTROL:NEUTRALIZE TO TRUE` is what
  releases; writing zero is a command, not a release
  (ksp-kos.github.io/KOS/commands/flight/raw.html).
- **A raw `mainthrottle` of zero is neutral, and a neutral throttle is the pilot's
  setting, not idle.** With the pilot's throttle open, a script writing
  `ship:control:mainthrottle` can command every value *except* closed: nonzero commands
  reach the engines exactly, but at zero the pilot's setting shows through
  (autopilot_39176.csv: cthr 0.022 ran the engines at 0.025, cthr 0 ran them at the
  pilot's 0.42, sending a speed loop that wanted idle into a speed runaway). Zero
  `SHIP:CONTROL:PILOTMAINTHROTTLE` first if a commanded zero must close the throttle.
  Which layer implements the passthrough — kOS or KSP's own axis handling — is not
  established; the boundary was measured between cthr 0.002 and 0.022.
- **`and` short-circuits.** "kerboscript doesn't bother calculating the righthand side once
  the lefthand side is false", so `if i >= 2 and list[i-2] …` is safe on the first pass
  (ksp-kos.github.io/KOS/language/features.html, read 2026-07-30). Pre-1.0 builds did not,
  so don't make it load-bearing where a nested `if` costs nothing.
- **Ask the addon *list* whether an addon is available, not the addon.** `ADDONS:AVAILABLE("X")`
  returns false for an unregistered id; `ADDONS:X:AVAILABLE` **raises**, because `ADDONS:X`
  is itself a suffix that only exists for addons kOS has registered. Both suffixes exist —
  the base `Addon` class registers `AVAILABLE` on every addon — but only the list form is
  safe when the addon's own DLL may be absent.
- **`PIDLoop` differentiates the *measurement*, not the error**: `dTerm = -ChangeRate * Kd`
  where `ChangeRate` is `(input − last input) / dt`. So a moving setpoint never enters the
  derivative path, and `DTERM` reads as `Kd` times the rate of the measured quantity.
  `MAXOUTPUT`/`MINOUTPUT` are the anti-windup mechanism — kOS adjusts `ITERM` when the
  output saturates. `ITERM` is **read-only**, so an integrator cannot be seeded for a
  bumpless handover; `RESET()` clears `ERRORSUM`, `ITERM` and `LASTSAMPLETIME`
  (ksp-kos.github.io/KOS/structures/misc/pidloop.html, read 2026-07-30).
- **`PIDLoop:RESET()` leaves the next `UPDATE` proportional-only.** `RESET` binds to
  `ResetI()`, which sets `ErrorSum = 0` and `LastSampleTime = double.MaxValue` — the same
  value the constructor uses. `Update`'s `if (LastSampleTime < sampleTime)` guard is
  therefore false on the next tick, so neither the I nor the D term is computed and no dt
  is measured against the cleared timestamp. The published docs are ambiguous here: they
  say `RESET` "clears" `LASTSAMPLETIME`, which read as zero would make `dt` the whole game
  clock and hand the loop a saturating `ITERM` on its first tick. It does not
  (`src/kOS.Safe/Encapsulation/PIDLoop.cs:129-131, 168, 201-203, 263-267`, read
  2026-08-13). A reset loop is safe to re-engage mid-flight; what it costs is the integral
  itself, which must be rebuilt over `kp/ki`.
- **`dynamic_pressure()` in `reference/original/aero.ks` returns kPa, not Pa**, because
  `air_density()` divides a pressure already converted with `constant:atmtokpa` and so
  returns kg/L — 1.225e-3 at sea level. kOS also supplies `SHIP:Q` directly (sea-level
  Kerbin atmospheres; multiply by `ATMtokPa`), which `reentry.ks` already logs. A `q`
  column taken from `aero.ks` is our own model read back, not an independent witness.
- **Disabling AFBW does not release the throttle.** Its `rightClickDisabled` flag guards
  only the joystick-polling loop; `UpdateFlightProperties` runs unguarded and applies a
  latched throttle offset additively as `mainThrottle = clamp(commanded + latch, 0, 1)`,
  and `ZeroOutFlightProperties` clears the rotational axes' value but only the throttle's
  velocity and acceleration. Measured across three flights commanding 0.5: 0.975, 1.000
  and 0.989, the last with AFBW confirmed switched off by the script. The kOS-AFBW bridge
  now clears the latch inside its `ENABLED` setter, and only on a write — so `afbw.ks`
  writes `ENABLED` unconditionally rather than skipping when it already reads false.
- **`kuniverse:timewarp:rate` ramps through fractional values between physics-warp
  settings** — rows at 1.8, 2.2, and 3.9 caught mid-transition (autopilot_39188.csv,
  autopilot_40577.csv) — so code gating on the rate needs inequalities, not equality,
  and anything scaled by it should tolerate a continuous ramp.
- **A running program is the copy loaded at `run`.** Editing the `.ks` on the archive
  changes nothing in flight; the edit flies only after the program is stopped and re-run.
  Check the log header for a marker the edit writes before attributing flight behaviour
  to it.
- **`WRITEJSON(object, path)` takes the object first**; `READJSON(path)` reads it back and
  `EXISTS(path)` tests for the file. Collections of numbers, strings and booleans
  serialize, so a `lexicon` of scalars survives between runs
  (ksp-kos.github.io/KOS/commands/files.html and .../serialization.html, read 2026-12-14;
  relied on by `survey_runway.ks`, which wrote `runway.json` in its mark runs and read it back for the profile).
- **`SHIP:STATUS` is one of** `LANDED`, `SPLASHED`, `PRELAUNCH`, `FLYING`, `SUB_ORBITAL`,
  `ORBITING`, `ESCAPING`, `DOCKED`
  (ksp-kos.github.io/KOS/structures/vessels/vessel.html, read 2026-12-14).
- **`STEP` is a reserved word**, from `FROM .. UNTIL .. STEP .. DO`, so no variable,
  function or bare suffix can be named `step`. A lexicon key `"step"` is only a string
  and is fine (ksp-kos.github.io/KOS/language/flow.html).
- **A delegate's `parameter` is its own local**, so it should shadow a captured variable
  of the same name, a `set` inside the delegate then writing the parameter and never the
  captured one. Reasoned from the scoping rules, not measured; `flight_control.ks` avoids
  the case by giving the captured copies other names.
- **A delegate keeps the locals of the function that made it**: "KOSDelegates of user
  functions do hold their 'closure' information inside themselves", and both
  `del:call(a, b)` and `del(a, b)` call one held in a variable. Delegates can be values
  in a `lexicon`. **A delegate can write its captured locals.** `flight_control.ks` keeps
  its whole state in locals its delegates `set`. Run on a parked rover
  (`autopilot_17548211.csv`), the `t`, `acc`, `cmd`, `hdgerr` and `sperr` columns all
  changed from row to row, where a write made to a copy would have left them frozen at
  their initial values. The docs describe a delegate reading its closure and say nothing
  of writing it (ksp-kos.github.io/KOS/language/delegates.html and .../anonymous.html,
  read 2026-12-14).
- **One pass of `autopilot.ks`'s loop takes about 0.09 s of game time, four to five
  physics ticks,** on a parked rover at warp 1 (`autopilot_17548211.csv`, `dt` column):
  about eleven control ticks a second, not fifty. `config:ipu`, a readable scalar, was
  not recorded for that run; a flight at 0.09 s read 200 (`autopilot_17548321.csv`), which
  makes a pass about 900 instructions. No log from
  before the control law moved into `flight_control.ks` has a `dt` column to compare
  with.
- **On the KSC runway, radar altitude and `TERRAINHEIGHT` both read the pavement.** A
  rover parked at three points on it read `Bounds:BOTTOMALTRADAR` -0.07 to -0.09 m, and
  `TERRAINHEIGHT` within 0.1 m of `Bounds:BOTTOMALT`, the altitude of the craft's lowest
  point (`survey_runway_17549952.csv`). The docs call both "terrain" and do not say what
  a structure standing on the terrain does to them; this is one runway, measured, and
  says nothing about a building that stands proud of the ground
  (ksp-kos.github.io/KOS/math/geocoordinates.html, .../vessels/alt.html,
  .../vessels/bounds.html, read 2026-12-14).
- **`TERRAINHEIGHT` answers far from the vessel and is negative over the sea bed.**
  Sampled out to 200 km from a parked rover: 4908 m in the range west of KSC, below
  -1000 m under the sea either side (`survey_runway_17548327.csv`).
- **Trim goes through `ship:control:pilotpitchtrim`, not `ship:control:pitchtrim`.** The
  raw-control one "has no real effect and is just here for completeness" — KSP reads trim
  only off the *pilot's* control structure, never an autopilot's. The pilot ones are
  settable, scalar [-1,1], and unlike `pilotpitch` are explicitly meant for autopilot use.
  Trim written to `pilotpitchtrim` **survives `NEUTRALIZE` and reaches the surfaces**:
  flown 2026-07-30 (`autotrim_82920.csv`), where releasing the elevator to zero left the
  nose held and `gamma` flat, −2.33 to −2.26 across a 3 s window, with the `trim` column
  reading back the written 0.118 on every row. Whether trim also acts while a script is
  *actively writing* raw `ship:control:pitch` is still untested — that flight neutralized
  the raw axes first, which is exactly the case it does not cover
  (ksp-kos.github.io/KOS/commands/flight/raw.html and .../pilot.html, read 2026-07-30).
- **A burnt-out SRB reports `Engine:FLAMEOUT` true, and `IGNITION` stays true.**
  `THROTTLELOCK` marks solids, so `ignition and throttlelock` selects the lit boosters.
  Flown 2026-10-04 (`launch.ks`): staging on all-boosters-`flameout` fired at burnout,
  watched on the console, no CSV. The `Engine` handles are cached once after liftoff
  rather than rebuilt per tick, since a `when` condition runs every physics tick against
  the CPU's instruction budget (ksp-kos.github.io/KOS/structures/vessels/engine.html, read
  2026-10-04).
