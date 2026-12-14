// autopilot.ks -- hold altitude and speed while following a list of
// waypoints.
//
// The lateral chain is a classic cascade; the longitudinal pair is TECS,
// total energy control (notes/autopilot-envelope-design.md):
//
//   bearing-to-waypoint -> heading err -> bank cmd -> roll -> aileron
//
//   altitude err -> climb-rate demand \  sum  -> energy err  -> throttle
//                                      X
//   speed err    -> accel demand      / diff -> balance err -> pitch -> elevator
//
// Pitch cannot add energy -- it trades height for speed and back -- while
// the throttle changes the total. Wiring the two errors to the sum and the
// difference of the two demands is what keeps the loops from fighting each
// other through the airframe. Guidance -- choosing which waypoint to aim at
// -- is a thin layer on top.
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
// hdg_pid and arrival_radius above are unflown, chosen with no flight
// behind them. pitch_pid and roll_pid carry level_flight.ks's flown gains,
// ported together with the aoa_at_engage datum they were validated against
// (see pitch_pid:setpoint below); this cascade has since witnessed them
// across q 14-85 (autopilot_39445.csv through autopilot_41798.csv).
local pitch_range is 30.  // deviation from the load-factor datum the balance
                          // loop may command, either way; ported from
                          // level_flight.ks, where no flight has commanded
                          // more than about 7 deg.
// The bank clamp is stated as a load factor, not a bank angle, because load
// factor is the quantity the airframe has margin against: lift in a level
// turn grows as 1/cos(bank), so n_max caps both the structural load and the
// angle-of-attack rise the turn demands, and the same n_max transfers
// between airframes where a bank angle would not. n_max 2 (bank_max 60 deg)
// is unflown.
local n_max    is 2.
local bank_max is arccos(1 / n_max).  // deg of bank at which lift demand = n_max
local hdg_pid   is pidloop(1.5,  0,     0,     -bank_max, bank_max).  // hdg err -> bank cmd
local pitch_pid is pidloop(0.05, 0.025, 0.005, -1,  1).               // pitch   -> elevator
local roll_pid  is pidloop(0.01, 0,     0.005, -1,  1).               // bank    -> aileron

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

// --- TECS: the longitudinal outer loops ------------------------------------
// Altitude and speed are held through the craft's energy. Each error is
// turned into a rate demand by a time constant, and both demands are priced
// in one currency, degrees of flight path: a climb angle gamma banks height
// energy at the same rate an acceleration of g*sin(gamma) banks speed
// energy, so an acceleration in g times RadToDeg is its flight-path-degree
// equivalent. The sum of the demands less the sum of the measured rates is
// the total-energy error, the throttle's business; the difference is the
// balance error -- energy in the wrong store -- and is pitch's. A craft high
// and slow has energy errors that cancel in the sum: the throttle holds
// still and pitch alone trades the height back into speed.
// Every value below is unflown.
local tau_alt is 5.    // s to close an altitude error at the commanded climb
                       // rate. The flown cascade closed 100 m in roughly
                       // 20 s end to end; 5 s of setpoint lag sits inside it.
local tau_spd is 5.    // s, the same role for speed.
local gamma_clamp is 10.  // deg, steepest flight path the setpoint layer may
                          // demand either way. Kinematic, not structural: it
                          // caps the height-rate demand whatever the speed.
local acc_clamp is 0.3.   // g, largest speed-rate demand either way; about
                          // 17 deg in flight-path currency.
// energy_pid: flight-path degrees of total-energy error -> thrust correction
// in units of the craft's weight (g). Feedforward-1 is 1/RadToDeg = 0.0175
// g/deg -- a degree of flight path costs that much thrust over weight -- and
// kp sits under it so the integral, not overshoot, closes the last of an
// error. Its output clamps are set every tick to the thrust range the
// throttle can actually reach, which is what arms PIDLoop's anti-windup.
local energy_pid is pidloop(0.01, 0.002, 0, -1, 1).
// balance_pid: flight-path degrees of balance error -> pitch deviation from
// the load-factor datum, in degrees. Feedforward-1 is kp 1 -- a degree of
// missing flight path is a degree of missing pitch at constant angle of
// attack -- and kp sits under it for the same reason.
local balance_pid is pidloop(0.7, 0.05, 0, -pitch_range, pitch_range).
// The demands are clamped above, but the measured rates enter the balance
// error unclamped, so a real upset -- or an engagement away from trim --
// hands the pitch channel an arbitrarily large error it corrects at full
// authority: autopilot_41769.csv engaged climbing at gamma 14.5 deg while
// bleeding 0.33 g, read errB -41, commanded -26 deg of pitch inside a
// second, stalled the wing at -21 deg aoa and departed. Clamping the error
// itself bounds the response to any upset at kp times this many degrees of
// pitch, trading recovery speed for never commanding the stall. Unflown.
local balance_err_clamp is 15.
// The pitch setpoint -- datum and correction together -- is clamped within
// this many degrees of angle of attack of the measured flight path, so no
// outer-loop demand, right or wrong, can command the wing past stall. Both
// witnessed departures let go at |aoa| of 21-22 deg (autopilot_41769.csv,
// autopilot_43026.csv), so 15 leaves the inner loop overshoot margin; the
// largest legitimate demand on record, trim aoa grown by the n_max load
// factor, is about 15 at bank_max, where the clamp binding is honest
// physics. Unflown.
local aoa_clamp_ is 15.
// The setpoint may walk no faster than the full balance authority over one
// outer time constant: the demands close errors over tau_alt and tau_spd, so
// a setpoint sprinting faster feeds the inner loop steps, not guidance.
// autopilot_43886.csv witnessed the need: errB rail flips stepped the
// setpoint edge to edge at the log's own period, sustaining the tumble it
// was measuring. Unflown.
local setpoint_slew is pitch_range / tau_spd.   // deg/s

// --- state row ------------------------------------------------------------
// One row of state per second, rendered two ways from one list of values so
// the console and the CSV cannot drift apart: the CSV joins the list, the
// console prints it down the screen a value to a line. Nothing scrolls, so
// what is on the screen is the current state rather than a history of it.
//
// gcmd and acmd are the TECS rate demands, both in flight-path degrees: the
// climb angle that closes the altitude error in tau_alt and the degree
// equivalent of the acceleration that closes the speed error in tau_spd,
// each clamped, gcmd further capped by the income limiter.
// gamma is the measured flight path, the velocity vector's angle above the
// horizon (v_vert = tas * sin(gamma)); acc is the measured filtered
// acceleration in the same degree currency. inc is income_max, the
// flight-path-degree income the craft can earn at full throttle: the
// measured income plus the throttle headroom. gcmd sitting at inc - acmd
// with thr railed is the limiter binding, not a demand being met.
// errE = (gcmd+acmd)-(gamma+acc) is the total-energy error the throttle is
// working; errB is the difference of the same pairs, the balance error
// pitch is working. errE and errB near zero with err and sperr nonzero
// means the demands are clamped, not ignored.
// cmd is the pitch attitude pitch_pid is asked to hold: aoa_at_engage grown
// by the live turn load factor (1/cos(bank), capped at n_max) plus
// balance_pid's deviation, walked at setpoint_slew and clamped within
// aoa_clamp_ of the demanded and then the measured flight path, so cmd may
// pin at whichever window edge binds; pitch is what the airframe is
// actually holding --
// cmd tracking pitch means the inner loop is delivering what it was asked,
// cmd lagging pitch means it cannot. aoa is pitch minus gamma, the nose's
// angle off the velocity vector in the vertical plane, signed because a
// stall limit needs a sign.
// bankcmd is the bank command roll_pid is asked to hold (negated at the
// setpoint), after the turn-direction latch and the wings-level recovery
// override have had their say; bank is bank_angle(), what the airframe is
// actually holding; ail is the aileron holding it.
// beta is sideslip, the angle between the nose and the relative wind in the
// horizontal plane -- positive means the wind is from the right. A settled
// turn with a standing bankcmd-bank gap and a matching ail answers whether
// that demand is adverse yaw (beta nonzero, same sign as ail -- the fix is
// a yaw channel) or a genuine standing bank error (beta near zero -- the
// fix is roll_ki). This script never writes
// ship:control:yaw.
// hdgerr is the signed error to the active waypoint's bearing
// (heading_error()). wp is the route index being sought, 0-based; it holds
// at route:length once the route is flown and nothing is being sought. dist
// is ground_distance() to that waypoint, 0 once the route is flown.
// sperr is target_spd less the surface speed being held -- redundant with
// acmd until acmd clamps. thr is the throttle the vessel is running, the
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
local col_names is list("t", "alt", "err", "gcmd", "acmd", "gamma", "acc",
                        "inc", "errE", "errB", "cmd", "pitch", "aoa",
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

// The energy errors need the craft's longitudinal acceleration, which kOS
// does not expose; it is measured as the change in surface speed per tick,
// low-passed because one physics tick of speed delta is quantization noise.
// acc_tau sits well under the outer time constants so the filter's lag is
// not the loop's lag. The filter starts at zero and fills within about
// acc_tau; the engagement transient that puts in the balance error sits
// inside balance_err_clamp. Unflown -- too fast chases turbulence, too slow
// is phase lag in the balance channel; this is where the first flight
// surprise is expected.
local acc_tau      is 1.   // s
local acc_g        is 0.   // filtered v-dot, in g
local acc_last_spd is ship:velocity:surface:mag.
local acc_last_t   is time:seconds.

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
// aoa_at_engage is what balance_pid's pitch deviation is added to -- both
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
    + "  tau_alt " + tau_alt + " s  tau_spd " + tau_spd + " s"
    + "  gamma_clamp " + gamma_clamp + " deg  acc_clamp " + acc_clamp + " g"
    + "  acc_tau " + acc_tau + " s"
    + "  balance_err_clamp " + balance_err_clamp + " deg"
    + "  aoa_clamp_ " + aoa_clamp_ + " deg"
    + "  setpoint_slew " + setpoint_slew + " deg/s"
    + "  waypoints " + route:length
    + "  afbw_released " + afbw_released
    + "  throttle_release_bound " + afbw_throttle_release_bound()
    + "  sas_was_on " + sas_was_on.
local gains is "# gains (kp ki kd)  hdg " + hdg_pid:kp + " " + hdg_pid:ki + " " + hdg_pid:kd
    + "  energy " + energy_pid:kp + " " + energy_pid:ki + " " + energy_pid:kd
    + "  balance " + balance_pid:kp + " " + balance_pid:ki + " " + balance_pid:kd
    + "  pitch " + pitch_pid:kp + " " + pitch_pid:ki + " " + pitch_pid:kd
    + "  roll " + roll_pid:kp + " " + roll_pid:ki + " " + roll_pid:kd
    + "  (pitch, roll kp kd divided by the row's warp)".
// balance_pid's clamp is pitch_range; hdg_pid's is +/-bank_max, fixed for
// the run. energy_pid's clamps are set each tick to the reachable thrust
// range, so the header cannot record them.
local limits is "# limits (min max)  hdg " + hdg_pid:minoutput + " " + hdg_pid:maxoutput
    + "  balance " + balance_pid:minoutput + " " + balance_pid:maxoutput.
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
local turn_dir  is 0.   // turn-direction latch: +1 or -1 while a
                        // near-astern waypoint holds one turn direction,
                        // 0 when released
local recovering is false.        // wings-level recovery latch
local pitch_sp  is pitch_angle(). // slewed pitch setpoint, starting at the
                                  // attitude the nose actually holds at
                                  // engagement
local sp_last   is time:seconds.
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
  // the negative of the bank wanted -- negate it back. energy_pid and
  // balance_pid below are fed their errors negated for the same reason.
  local bankcmd is hdg_pid:update(now, hdg_err).
  // roll_pid's setpoint is written below, after the turn-direction latch
  // and the wings-level override have had their say.

  // TECS. Rate demands from the errors, each clamped, both priced in
  // flight-path degrees; then the measured rates in the same currency.
  local speed is ship:velocity:surface:mag.
  if now > acc_last_t {
    local raw is (speed - acc_last_spd) / (now - acc_last_t) / constant:g0.
    set acc_g to acc_g + (raw - acc_g) * min(1, (now - acc_last_t) / acc_tau).
    set acc_last_spd to speed.
    set acc_last_t to now.
  }
  local vs_cmd is (target_alt - ship:altitude) / tau_alt.
  local gamma_cmd is arcsin(max(-1, min(1, vs_cmd / max(speed, 1)))).
  set gamma_cmd to max(-gamma_clamp, min(gamma_clamp, gamma_cmd)).
  local acmd is max(-acc_clamp, min(acc_clamp,
                    (target_spd - speed) / tau_spd / constant:g0))
               * constant:radtodeg.
  local gamma_ is angle_of_ascent().
  local acc_deg is acc_g * constant:radtodeg.
  // The demands must sum to an income the craft can earn. The achievable
  // income, in flight-path degrees, is the measured income plus the
  // throttle headroom: ship:control:mainthrottle here is last tick's
  // command, the setting the engines are running now -- the one that funded
  // acc_deg. Speed is served first and the climb demand gets the remainder,
  // so under a railed throttle the balance error settles near equilibrium
  // instead of pinning (autopilot_43301.csv's zoom-stall-dive cycle). The
  // descent floor holds: an unaffordable remainder stays in err_e with the
  // throttle already full.
  local twr is max(0.01, ship:availablethrust / (ship:mass * constant:g0)).
  local income_max is (gamma_ + acc_deg)
                     + (1 - ship:control:mainthrottle) * twr * constant:radtodeg.
  set gamma_cmd to max(-gamma_clamp, min(gamma_cmd, income_max - acmd)).
  // SIGN CHECK (TECS): high and slow at trim is a distribution problem, not
  // an energy problem -- err_e near 0, err_b < 0, the nose dropping to trade
  // the height back into speed. Low and slow is an energy problem: err_e >
  // 0, throttle above its datum, err_b near 0. If pitch runs the wrong way,
  // negate err_b where it reaches balance_pid, not the energy arithmetic.
  local err_e is (gamma_cmd + acmd) - (gamma_ + acc_deg).
  local err_b is (gamma_cmd - gamma_) - (acmd - acc_deg).
  set err_b to max(-balance_err_clamp, min(balance_err_clamp, err_b)).

  // A level turn is pulled, not just banked: holding altitude at bank angle
  // phi needs lift, and so angle of attack, grown by the load factor
  // 1/cos(phi). Scaling aoa_at_engage by the measured bank's load factor
  // supplies that pull as the bank develops, instead of leaving the balance
  // loop to find it after the altitude has sagged. The bank is capped at
  // bank_max so the factor never exceeds n_max whatever the airframe is
  // doing. balance_pid's output is a deviation from that datum, not an
  // absolute attitude, for the same reason thr_at_engage anchors the
  // throttle.
  local bank_  is bank_angle().
  local pitch_ is pitch_angle().
  local load_factor is 1 / cos(min(abs(bank_), bank_max)).
  local sp_raw is aoa_at_engage * load_factor
                  + balance_pid:update(now, -err_b).
  // The setpoint walks toward the assembly at setpoint_slew, then is clamped
  // into the AoA margin of the demanded flight path and, binding last, of
  // the measured one -- the wing's envelope outranks the demand's where the
  // windows are disjoint (autopilot_44067.csv rode a zoom to gamma 29
  // against gcmd 10 because the stall window alone ascends with the craft).
  // The clamp edges may still step the result: gamma is physics, and
  // gamma_cmd moves at the outer loops' pace.
  local dt_ is min(1, now - sp_last).
  set sp_last to now.
  set pitch_sp to pitch_sp + max(-setpoint_slew * dt_,
                                 min(setpoint_slew * dt_, sp_raw - pitch_sp)).
  set pitch_pid:setpoint to max(gamma_cmd - aoa_clamp_,
                            min(gamma_cmd + aoa_clamp_, pitch_sp)).
  set pitch_pid:setpoint to max(gamma_ - aoa_clamp_,
                            min(gamma_ + aoa_clamp_, pitch_pid:setpoint)).

  // A waypoint near dead astern flips hdg_err's sign sample to sample and
  // the bank command with it (autopilot_43026.csv rows 1-24, bankcmd
  // alternating +/-60): latch one turn direction and hold it until the
  // error is well inside the +/-180 wrap. The 120/90 gap is what prevents
  // re-latching chatter. Both thresholds unflown.
  if abs(hdg_err) > 120 and turn_dir = 0 {
    set turn_dir to choose 1 if hdg_err > 0 else -1.
  }
  if abs(hdg_err) < 90 { set turn_dir to 0. }
  if turn_dir <> 0 { set bankcmd to -turn_dir * bank_max. }
  // Wings level while the longitudinal state is outside anything worth
  // steering through: flight path beyond twice gamma_clamp (more than any
  // demand the setpoint layer can issue) or angle of attack beyond
  // aoa_clamp_ (wing near departure). Latched, releasing only well inside
  // both bounds -- a bound with no gap is a chattering relay, and
  // autopilot_43886.csv toggled bankcmd 0/-60 in consecutive rows as |aoa|
  // grazed the bound, a 60 deg roll-setpoint step per toggle. Release: the
  // steepest legitimately demandable path, and half the AoA clamp, since
  // recovery holds wings level, where legitimate aoa is the trim band.
  // Recovery outranks navigation, so this runs after the turn latch.
  // hdg_pid is P-only, so overriding its output winds nothing up. Entry
  // bounds witnessed by 43886; release values unflown.
  if abs(gamma_) > 2 * gamma_clamp or abs(pitch_ - gamma_) > aoa_clamp_ {
    set recovering to true.
  }
  if abs(gamma_) < gamma_clamp and abs(pitch_ - gamma_) < aoa_clamp_ / 2 {
    set recovering to false.
  }
  if recovering { set bankcmd to 0. }
  set roll_pid:setpoint to -bankcmd.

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
  // The energy correction is stated as thrust over weight (g); available
  // thrust at full throttle, read live, converts it to a throttle fraction.
  // That conversion is what lets one gain span engine counts, engine modes,
  // and thinning air -- ship:availablethrust tracks all three. The clamps
  // are set first, in the same units, so PIDLoop's anti-windup sees the real
  // rails; the correction rides on thr_at_engage because a loop captured at
  // zero error commands zero, not "hold what you have". twr is computed
  // above, where the income limiter also needs it.
  set energy_pid:minoutput to -thr_at_engage * twr.
  set energy_pid:maxoutput to (1 - thr_at_engage) * twr.
  local thrust_corr is energy_pid:update(now, -err_e).
  set ship:control:mainthrottle to thr_at_engage + thrust_corr / twr.

  // one state row a second, to the console and the log, for tuning feedback
  if now - last_note >= 1 {
    local beta is arcsin(vdot(ship:facing:starvector, ship:velocity:surface:normalized)).
    local row is list(round(now, 1),
                      round(ship:altitude, 1),
                      round(target_alt - ship:altitude, 1),
                      round(gamma_cmd, 2),
                      round(acmd, 2),
                      round(gamma_, 2),
                      round(acc_deg, 2),
                      round(income_max, 2),
                      round(err_e, 2),
                      round(err_b, 2),
                      round(pitch_pid:setpoint, 2),
                      round(pitch_, 2),
                      round(pitch_ - gamma_, 2),
                      round(elevator, 3),
                      round(bankcmd, 2),
                      round(bank_, 2),
                      round(aileron, 3),
                      round(beta, 2),
                      round(hdg_err, 1),
                      idx,
                      round(dist, 1),
                      round(target_spd - speed, 1),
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
