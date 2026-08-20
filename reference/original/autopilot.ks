// autopilot.ks -- hold altitude and speed while following a list of
// waypoints.
//
// Five loops in the classic cascade:
//
//   bearing-to-waypoint -> heading err -> bank cmd -> roll -> aileron
//   altitude error (+ turn load factor) -> pitch cmd -> pitch -> elevator
//   speed error         ------------------------------------> throttle
//
// Outer loops (slow, geometric: where am I) set the setpoints of inner
// loops (fast, attitude: which way am I pointed). Guidance -- choosing which
// waypoint to aim at -- is a thin layer on top of that control law.
//
// Altitude and speed are captured at start (hold what you've got); edit the
// route below before flying.
//
// If this script exits without "released" on the status line -- an uncaught
// exception -- AFBW stays switched off and the raw axes stay at whatever
// they last held; recover from AFBW's own toolbar button.

@lazyglobal off.

runoncepath("aero").   // pitch_angle(), bank_angle(), angle_of_ascent(),
                       // heading_error(), ground_distance(), dynamic_pressure()
runoncepath("afbw").   // afbw_release(), afbw_restore(), afbw_throttle_release_bound()

// --- the route ------------------------------------------------------------
// Replace with your own coordinates: latlng(latitude, longitude).
// KSC to the Dessert Airfield, roughly 730 km west-southwest. The airfield's
// runway thresholds are (-6.4480, -144.0383) north and (-6.5998, -144.0409)
// south (KSLib lib_location_constants.ks); the last waypoint is the runway
// centre, the one before it an approach fix ~21 km due east, so the
// autopilot arrives pointed at the field and loiters overhead for the pilot
// to take it from there.
local route is list(
  latlng(-6.45,  -142.0),
  latlng(-6.524, -144.040)
).
// metres; count a waypoint reached inside this. Unflown, and small against
// the turn radius bank_max implies at cruise speed -- expect arrival by the
// off-nose branch below, not this radius, until flown.
local arrival_radius is 500.

// --- loops ----------------------------------------------------------------
// hdg_pid, spd_pid, and arrival_radius above are unflown, chosen with no
// flight behind any of them. alt_pid's kp and ki, pitch_pid, and roll_pid
// carry level_flight.ks's flown gains, ported together with the
// aoa_at_engage datum they were validated against (see pitch_pid:setpoint
// below) -- but that flight exercised level_flight.ks's simpler cascade,
// not this one, so they are not yet evidence for this script.
// alt_pid's kd: PIDLoop differentiates the measurement, not the error
// (notes/kos-facts.md), and this loop's measurement is altitude, so kd is
// damping on climb rate: 0.1 opposes each 20 m/s of climb with 2 deg of
// pitch. The argument for carrying damping at all is that the climb rate a
// pitch deviation produces scales with airspeed, so a proportional gain
// witnessed at one speed is underdamped at a higher one; the damping term is
// what lets one gain set span speeds. Witnessed at 438 m/s
// (autopilot_39445.csv, error settling to under 1 m) and at 770 m/s, q 80
// (autopilot_41798.csv, an 830 m engagement excursion recovered through one
// decaying overshoot) -- where kd 0 at 712 m/s grew a ~50 s limit cycle for
// as long as it ran (autopilot_39414.csv). The sustained bank_max turn that
// 39414 flew has not been reflown since kd went in.
local pitch_range is 30.  // deviation from the load-factor datum alt_pid may
                          // command, either way; ported from level_flight.ks,
                          // where no flight has commanded more than about 7 deg.
// The bank clamp is stated as a load factor, not a bank angle, because load
// factor is the quantity the airframe has margin against: lift in a level
// turn grows as 1/cos(bank), so n_max caps both the structural load and the
// angle-of-attack rise the turn demands, and the same n_max transfers
// between airframes where a bank angle would not. n_max 2 (bank_max 60 deg)
// is unflown.
local n_max    is 2.
local bank_max is arccos(1 / n_max).  // deg of bank at which lift demand = n_max
local hdg_pid   is pidloop(1.5,  0,     0,     -bank_max, bank_max).        // hdg err -> bank cmd
local alt_pid   is pidloop(0.05, 0.001, 0.1,   -pitch_range, pitch_range).  // alt err -> pitch deviation
local spd_pid   is pidloop(0.1,  0.01,  0,      0,  1).                     // spd err -> throttle
local pitch_pid is pidloop(0.05, 0.025, 0.005, -1,  1).                     // pitch   -> elevator
local roll_pid  is pidloop(0.01, 0,     0.005, -1,  1).                     // bank    -> aileron

// Physics warp multiplies the game time each control sample spans, and the
// phase a loop loses to sampling delay grows with bandwidth times step -- at
// 4x the pitch loop that held every rate through 3x diverged within a minute
// (autopilot_39188.csv), and recaptured within seconds of warp returning
// to 1. Dividing the attitude loops' kp and kd by the warp rate holds
// bandwidth times step constant, carrying the margin witnessed at 1x to
// higher rates; at warp 1 the divisor is 1, so flown behavior is unchanged.
// ki is left alone because its term carries the standing surface trim, and
// rescaling it at a warp change would step the surface by the same factor.
// Only pitch_pid and roll_pid are scheduled: 39188's divergence flips sign
// row to row, placing it in the attitude loops; the outer loops' periods are
// long against even a 4x sample. Witnessed by autopilot_40577.csv: four
// minutes at each of 2x, 3x and 4x, altitude error within 1.3 m throughout,
// including past the ~200 s exposure at which 39188's unscheduled 3x block
// began its slow divergence.
local pitch_kp0 is pitch_pid:kp.
local pitch_kd0 is pitch_pid:kd.
local roll_kp0  is roll_pid:kp.
local roll_kd0  is roll_pid:kd.

// The climb rate a degree of pitch buys scales with airspeed, so airspeed is
// the altitude loop's plant gain: pitch deviation -> climb rate -> altitude.
// Above alt_v_ref, alt_pid's output is scaled by alt_v_ref / airspeed so
// that pitch times airspeed -- climb rate commanded per metre of error --
// holds the value the gains were witnessed at; below it the factor is 1 and
// every flown condition is unchanged. alt_v_ref is the fastest airspeed the
// unscaled gains are witnessed stable at: 770 m/s (autopilot_41798.csv). It
// is a property of the gain set's evidence, not of the airframe -- a faster
// clean flight raises it; changing craft does not move it. The
// scaling itself is unflown; the unscaled loop at 1013 m/s, 20.7 km rode a
// bounded ~28 s limit cycle, err +/-130 m with cmd swinging 13 deg and the
// throttle railing both ends chasing the induced-drag pumping
// (autopilot_42344.csv).
local alt_v_ref is 770.

// --- state row ------------------------------------------------------------
// One row of state per second, rendered two ways from one list of values so
// the console and the CSV cannot drift apart: the CSV joins the list, the
// console prints it down the screen a value to a line. Nothing scrolls, so
// what is on the screen is the current state rather than a history of it.
//
// cmd is the pitch attitude pitch_pid is asked to hold: aoa_at_engage grown
// by the live turn load factor (1/cos(bank), capped at n_max) plus alt_pid's
// deviation; pitch is what the airframe is actually holding -- cmd tracking
// pitch means the inner loop is delivering what it was asked, cmd lagging
// pitch means it cannot. gamma is the velocity vector's angle above
// the horizon (v_vert = tas * sin(gamma)); aoa is pitch minus gamma, the
// nose's angle off the velocity vector in the vertical plane, signed because
// a stall limit needs a sign.
// bankcmd is hdg_pid's output, the bank roll_pid is asked to hold; bank is
// bank_angle(), what the airframe is actually holding; ail is the aileron
// holding it. beta is sideslip, the angle between the nose and the relative
// wind in the horizontal plane -- positive means the wind is from the
// right. A settled turn with a standing bankcmd-bank gap and a matching ail
// answers whether that demand is adverse yaw (beta nonzero, same sign as
// ail -- the fix is a yaw channel) or a genuine standing bank error (beta
// near zero -- the fix is roll_ki). This script never writes
// ship:control:yaw.
// hdgerr is the signed error to the active waypoint's bearing
// (heading_error()). wp is the route index being sought, 0-based; it holds
// at route:length once the route is flown and nothing is being sought. dist
// is ground_distance() to that waypoint, 0 once the route is flown.
// sperr is the speed loop's error, target_spd less the surface speed
// spd_pid is holding to. thr is the throttle the vessel is running, the
// independent witness; cthr is ship:control:mainthrottle read back in the
// same tick it was written, so it echoes the command unless AFBW or some
// other axis-writer is also touching the throttle.
// q is dynamic pressure, air density times airspeed squared over two. The
// deflection an airframe needs to hold an attitude goes as 1/q, so elev and
// ail alone are not comparable across conditions without it.
// warp is the physics-warp rate the row was flown under. Warp multiplies the
// game time each physics tick advances, so every loop samples the airframe
// that much more coarsely; gains witnessed at one rate are not evidence at
// another, and rows are only comparable through this column.
// mass is ship:mass in tonnes. In cruise nothing leaves the ship but burned
// fuel, so across a settled window the mass delta over the ground distance
// covered is fuel per metre -- the J of
// notes/level-flight-fuel-optimization.md -- with no thrust or drag model in
// the way. Rounded to 10 g, about a minute's resolution on a trimmed burn.
local col_names is list("t", "alt", "err", "cmd", "pitch", "gamma", "aoa",
                        "elev", "bankcmd", "bank", "ail",
                        "beta", "hdgerr", "wp", "dist", "sperr", "thr", "cthr",
                        "tas", "q", "warp", "mass").

// Screen rows the fixed display occupies: a status line, then one line per
// value below it.
local status_row  is 1.
local readout_top is 3.

// Values are right-aligned in a fixed-width field, which is what erases the
// tail of a number that has shrunk: 0.2 printed over -10.53 without it leaves
// 0.2.53 on the screen.
function show_readout {
  parameter values.
  local i is 0.
  until i >= values:length {
    print col_names[i]:padright(8) + ("" + values[i]):padleft(10)
        at (1, readout_top + i).
    set i to i + 1.
  }
}

// The loop never scrolls, so a message that would have been printed overwrites
// the status line instead.
function show_status {
  parameter text.
  print text:padright(terminal:width - 2) at (1, status_row).
}

// --- setup ----------------------------------------------------------------
// KSP's abort action group is a toggle, and the control loop below ends when
// it reads true. A run stopped with it therefore leaves it set, so the next
// run would end on its first tick, having written one tick of controls and no
// log rows. Clear it, and say so: a script that silently unsets an action
// group its pilot set is harder to reason about than one that announces it.
// The screen is cleared before the loop, so this is carried to the status line
// rather than printed here, where it would be wiped before it was read.
local abort_note is "".
if abort {
  set abort_note to "abort latch from an earlier run cleared.  ".
  set abort to false.
}

// Take the axes off AFBW before anything else: it wins the arbitration
// against kOS, so a raw control command written while it holds an axis is
// obeyed by nothing but the variable that reads it back.
local afbw_released is afbw_release().

// SAS holds an attitude of its own by writing the same axes this script
// writes, so the two fight, and SAS wins. Switched off for the run, and
// handed back only if this script was what took it, so a pilot who had it
// off keeps it off.
local sas_was_on is sas.
if sas_was_on { set sas to false. }

local target_alt    is ship:altitude.               // hold present altitude (ASL)
local target_spd    is ship:velocity:surface:mag.   // hold present speed (m/s)
local thr_at_engage is throttle.                    // hold present throttle
// The angle of attack the aircraft is flying as the script takes over,
// ported from level_flight.ks: an aircraft in level flight sits nose-up, so
// a pitch command of zero degrees is a command to dive. Angle of attack
// rather than pitch is the safe datum because it stays within a few degrees
// whatever the flight path is doing at the instant of capture, where pitch
// would import whatever climb or descent was already underway.
local aoa_at_engage is pitch_angle() - angle_of_ascent().
set alt_pid:setpoint to target_alt.
set spd_pid:setpoint to target_spd.

// The correction below adds to thr_at_engage rather than commanding
// throttle outright, so its reachable range is what's left between closed
// and full throttle from that setting, not the (0, 1) spd_pid was
// constructed with. AFBW's own throttle axis re-ranges itself the same way,
// every tick, against whatever mainThrottle currently reads.
set spd_pid:minoutput to -thr_at_engage.
set spd_pid:maxoutput to 1 - thr_at_engage.

// A raw mainthrottle at or near zero is treated as neutral, and a neutral
// throttle axis is the pilot's setting, not zero -- so with the pilot's
// throttle open, the speed loop can command every value except idle
// (autopilot_39176.csv: cthr 0 ran the engines at 0.42, cthr 0.022 ran them
// at 0.025). Zeroing the pilot's setting makes neutral mean closed; it is
// handed back at release.
set ship:control:pilotmainthrottle to 0.

local idx     is 0.                    // waypoint we're chasing
local arrived is route:length = 0.     // true once the last waypoint is
                                       // reached, or immediately if there is
                                       // no route to fly

// Lines beginning '#' are the settings the flight is judged against.
// thr_at_engage is what the throttle loop's correction is added to, and
// aoa_at_engage is what alt_pid's pitch deviation is added to -- both
// datums for the same reason: a loop captured at zero error commands zero,
// not "hold what you have", so the datum supplies what the loop cannot.
local settings is "# target_alt " + round(target_alt) + " m ASL"
    + "  target_spd " + round(target_spd, 1) + " m/s"
    + "  thr_at_engage " + round(thr_at_engage, 3)
    + "  aoa_at_engage " + round(aoa_at_engage, 2) + " deg"
    + "  pilotpitchtrim " + round(ship:control:pilotpitchtrim, 4)
    + "  arrival_radius " + arrival_radius + " m"
    + "  n_max " + n_max
    + "  bank_max " + round(bank_max, 1) + " deg"
    + "  alt_v_ref " + alt_v_ref + " m/s"
    + "  waypoints " + route:length
    + "  afbw_released " + afbw_released
    + "  throttle_release_bound " + afbw_throttle_release_bound()
    + "  sas_was_on " + sas_was_on.
local gains is "# gains (kp ki kd)  hdg " + hdg_pid:kp + " " + hdg_pid:ki + " " + hdg_pid:kd
    + "  alt " + alt_pid:kp + " " + alt_pid:ki + " " + alt_pid:kd
    + "  spd " + spd_pid:kp + " " + spd_pid:ki + " " + spd_pid:kd
    + "  pitch " + pitch_pid:kp + " " + pitch_pid:ki + " " + pitch_pid:kd
    + "  roll " + roll_pid:kp + " " + roll_pid:ki + " " + roll_pid:kd
    + "  (pitch, roll kp kd divided by the row's warp)".
// alt_pid's clamp is pitch_range, ported from level_flight.ks rather than
// guessed. hdg_pid's is +/-bank_max, fixed for the run.
local limits is "# limits (min max)  hdg " + hdg_pid:minoutput + " " + hdg_pid:maxoutput
    + "  alt " + alt_pid:minoutput + " " + alt_pid:maxoutput.
local flightlog is "autopilot_" + round(time:seconds) + ".csv".
log settings to flightlog.
log gains to flightlog.
log limits to flightlog.
log col_names:join(",") to flightlog.

// The screen is cleared because everything below it is written at a fixed
// position. What the settings, gains and limits say is in the CSV's '#'
// lines, which is where a flight is judged from; the top line keeps only
// what a pilot needs at a glance while flying.
clearscreen.
print "autopilot  " + route:length + " wp  " + round(target_alt) + " m ASL  "
    + round(target_spd) + " m/s  " + flightlog at (1, 0).
local route_note is "".
if route:length = 0 {
  set route_note to "route is empty -- loitering from the start.  ".
}
show_status(abort_note + route_note
    + "abort (backspace) hands controls back.").

// --- control loop ---------------------------------------------------------
// Let go of every axis before taking the ones this script flies. The raw
// control structure belongs to the vessel, not to the program, so an axis
// keeps whatever value was last written into it -- including by a previous
// run -- and kOS goes on applying that value to any script holding raw
// control, whether or not this one writes the axis. Neutralize is what
// releases an axis; leaving it alone does not, and writing zero to it is a
// command, not a release.
set ship:control:neutralize to true.

// SIGN CHECK (roll): this loop is already flown -- level_flight.ks runs the
// identical bank_angle() -> roll_pid -> ship:control:roll pipeline. A wrong
// sign here is positive feedback, not a wrong-way bank: the aircraft rolls
// off continuously to the aileron stop instead of settling. If that
// happens, negate roll_pid's output where it reaches ship:control:roll; not
// bank_angle(), which other scripts have flown.
// SIGN CHECK (heading): the aircraft should roll toward the waypoint and
// hdgerr, dist should both shrink within a second or two of engaging. If
// they grow instead, the loop is feeding back positively and the run is
// over -- negate hdg_pid's output where it sets roll_pid:setpoint, not
// heading_error().
local done      is false.
local last_note is time:seconds.
until done {
  local now is time:seconds.

  // GUIDANCE: pick a bank command. While there are waypoints left, aim at
  // the current one (wp:heading = compass bearing to it). Once the route is
  // done, loiter: command wings level and just hold altitude and speed.
  local target_bearing is 0.
  local hdg_err        is 0.
  local dist           is 0.
  if not arrived {
    local wp is route[idx].
    set target_bearing to wp:heading.
    set hdg_err to heading_error(target_bearing).
    set dist to ground_distance(wp).

    // ARRIVAL: reached if inside the radius, OR the waypoint has slipped
    // more than 90 deg off the nose while we're already close (an abeam
    // pass we'd otherwise loop back for). The distance gate stops a bad
    // initial heading from skipping waypoints.
    if dist < arrival_radius
       or (abs(hdg_err) > 90 and dist < arrival_radius * 4) {
      show_status("reached waypoint " + (idx + 1) + " of " + route:length + ".").
      set idx to idx + 1.
      if idx >= route:length {
        set arrived to true.
        show_status("route complete -- loitering (wings level).").
      }
    }
  }
  // after arrival, hdg_err stays 0 -> bank command 0 -> wings level

  // outer loops -> inner setpoints. kOS's PIDLoop computes setpoint - input,
  // so hdg_pid, fed hdg_err as its input against a setpoint of zero, returns
  // the negative of the bank wanted -- negate it back.
  local bankcmd is hdg_pid:update(now, hdg_err).
  set roll_pid:setpoint to -bankcmd.
  // A level turn is pulled, not just banked: holding altitude at bank angle
  // phi needs lift, and so angle of attack, grown by the load factor
  // 1/cos(phi). Scaling aoa_at_engage by the measured bank's load factor
  // supplies that pull as the bank develops, instead of leaving alt_pid's
  // integral to find it after the altitude has sagged. The bank is capped at
  // bank_max so the factor never exceeds n_max whatever the airframe is
  // doing. alt_pid's output is a deviation from that datum, not an absolute
  // attitude, for the same reason thr_at_engage anchors the throttle loop.
  local bank_  is bank_angle().
  local pitch_ is pitch_angle().
  local load_factor is 1 / cos(min(abs(bank_), bank_max)).
  set pitch_pid:setpoint to aoa_at_engage * load_factor
                            + alt_pid:update(now, ship:altitude)
                              * min(1, alt_v_ref / max(ship:airspeed, 1)).

  // inner loops -> surfaces and throttle. warp_ is floored at 1 because the
  // rate ramps through fractional values on the way between settings
  // (autopilot_39188.csv rows at 1.8, 2.2, 3.9), and a reading below 1 must
  // not raise the gains above their witnessed base.
  local warp_ is max(1, kuniverse:timewarp:rate).
  set pitch_pid:kp to pitch_kp0 / warp_.
  set pitch_pid:kd to pitch_kd0 / warp_.
  set roll_pid:kp  to roll_kp0  / warp_.
  set roll_pid:kd  to roll_kd0  / warp_.
  local aileron  is roll_pid:update(now, bank_).
  local elevator is pitch_pid:update(now, pitch_).
  set ship:control:roll  to aileron.
  set ship:control:pitch to elevator.
  // spd_pid carries the correction from thr_at_engage rather than commanding
  // throttle outright, for the same reason alt_pid needed aoa_at_engage in
  // level_flight.ks: captured at zero error, an uncorrected loop would
  // command zero throttle for as long as it takes the integral to wind up.
  local spd_correction is spd_pid:update(now, ship:velocity:surface:mag).
  set ship:control:mainthrottle to thr_at_engage + spd_correction.

  // one state row a second, to the console and the log, for tuning feedback
  if now - last_note >= 1 {
    local gamma is angle_of_ascent().
    local beta  is arcsin(vdot(ship:facing:starvector, ship:velocity:surface:normalized)).
    local row is list(round(now, 1),
                      round(ship:altitude, 1),
                      round(target_alt - ship:altitude, 1),
                      round(pitch_pid:setpoint, 2),
                      round(pitch_, 2),
                      round(gamma, 2),
                      round(pitch_ - gamma, 2),
                      round(elevator, 3),
                      round(bankcmd, 2),
                      round(bank_, 2),
                      round(aileron, 3),
                      round(beta, 2),
                      round(hdg_err, 1),
                      idx,
                      round(dist, 1),
                      round(target_spd - ship:velocity:surface:mag, 1),
                      round(throttle, 3),
                      round(ship:control:mainthrottle, 3),
                      round(ship:airspeed, 1),
                      round(dynamic_pressure(), 2),
                      round(warp_, 1),
                      round(ship:mass, 5)).
    log row:join(",") to flightlog.
    show_readout(row).
    set last_note to now.
  }

  wait 0.
  if abort { set done to true. }
}

// hand the controls back to the pilot, with the throttle setting they
// engaged at
set ship:control:pitch to 0.
set ship:control:roll  to 0.
set ship:control:mainthrottle to 0.
set ship:control:pilotmainthrottle to thr_at_engage.
set ship:control:neutralize to true.
afbw_restore(afbw_released).
if sas_was_on { set sas to true. }
show_status("released -- controls handed back.").
