// flight_control.ks -- the aircraft control law: fly a heading error, an
// altitude target and a speed target through the surfaces and the throttle.
//
// The lateral chain is a classic cascade; the longitudinal pair is TECS,
// total energy control (notes/autopilot-envelope-design.md):
//
//   heading err -> bank cmd -> roll -> aileron
//
//   altitude err -> climb-rate demand \  sum  -> energy err  -> throttle
//                                      X
//   speed err    -> accel demand      / diff -> balance err -> pitch -> elevator
//
// Pitch cannot add energy -- it trades height for speed and back -- while
// the throttle changes the total. Wiring the two errors to the sum and the
// difference of the two demands is what keeps the loops from fighting each
// other through the airframe.
//
// Guidance -- deciding what the heading error and the two targets are --
// belongs to the script that loads this. It calls control_engage() once,
// the "tick" delegate once per pass of its own loop, "row" when it wants a
// log row, and "release" to hand the controls back:
//
//   local ctl is control_engage().
//   local control_tick is ctl["tick"].
//   control_tick:call(hdg_err, target_alt, vs_ff, target_spd, bank_limit, turn_hold).
//
// If the calling script exits without calling "release" -- an uncaught
// exception -- AFBW stays switched off and the raw axes stay at whatever
// they last held; recover from AFBW's own toolbar button.

@lazyglobal off.

runoncepath("aero").   // pitch_angle(), bank_angle(), angle_of_ascent(),
                       // dynamic_pressure()
runoncepath("afbw").   // afbw_release(), afbw_restore(), afbw_throttle_release_bound()

// Take the controls and return the control law as a lexicon:
//
//   "tick"       delegate, the control law for one pass; parameters below
//   "row"        delegate, returns the control columns' values for the last tick
//   "release"    delegate, hands the controls back to the pilot
//   "col_names"  the control columns' names, in "row"'s order
//   "header"     the '#' lines a flight is judged against: settings, gains, limits
//   "bank_max"   deg, the bank at which a level turn's lift demand is n_max
//
// The control law's state lives in this function's local variables, which
// the delegates go on reading and writing after it has returned.
function control_engage {
  // The control law is run once per pass of the caller's loop, and a pass
  // has to fit inside one physics tick or the surfaces are being commanded
  // from a state several ticks old. At kOS's default of 200 instructions a
  // tick a pass took 0.09 to 0.10 s, four or five ticks
  // (autopilot_17548321.csv, autoland_17548399.csv), which makes it about
  // a thousand instructions. 2000 leaves room for a caller's own guidance.
  // Flown at 2000 (autoland_17548781.csv): dt 0.02 s, and pitch within
  // 0.05 deg of its command at the median, at q 5.5 to 16. The prior
  // setting is put back at release.
  local control_ipu is 2000.
  local ipu_prior is config:ipu.
  set config:ipu to max(ipu_prior, control_ipu).

  // --- loops --------------------------------------------------------------
  // hdg_pid's gain is chosen with no flight behind the choice; one log shows
  // the time constant it gives (notes/autoland.md). pitch_pid and
  // roll_pid carry level_flight.ks's flown gains, ported together with the
  // aoa_at_engage datum they were validated against (see pitch_pid:setpoint
  // below); this cascade has since witnessed them across q 14-85
  // (autopilot_39445.csv through autopilot_41798.csv).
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

  // --- TECS: the longitudinal outer loops ----------------------------------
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
  // the load-factor datum, in degrees. A degree of pitch moves the balance
  // error by two degrees: at a fixed throttle the climb it adds is paid for
  // out of acceleration, and the error is the difference of the two. So kp
  // 0.5 would cancel an error outright, and kp sits under that so the
  // integral, not overshoot, closes the last of it; ki keeps kp / ki, the
  // integral time, at 14 s. Flown at 3400 m and 233 m/s, q 22
  // (autopilot_17548321.csv): settled pitch held within 0.04 deg of its
  // command with no oscillation. At kp 0.7, ki 0.05 the pitch command and
  // the pitch drove each other into a growing 8 s oscillation
  // (autopilot_17548273.csv; notes/autopilot-envelope-design.md).
  local balance_pid is pidloop(0.35, 0.025, 0, -pitch_range, pitch_range).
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

  // --- the control columns --------------------------------------------------
  // One row of state per call of "row", for the calling script to log and
  // show beside whatever columns of its own it adds.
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
  // setpoint), after the caller's turn hold and the wings-level recovery
  // override have had their say; bank is bank_angle(), what the airframe is
  // actually holding; ail is the aileron holding it.
  // beta is sideslip, the angle between the nose and the relative wind in the
  // horizontal plane -- positive means the wind is from the right. A settled
  // turn with a standing bankcmd-bank gap and a matching ail answers whether
  // that demand is adverse yaw (beta nonzero, same sign as ail -- the fix is
  // a yaw channel) or a genuine standing bank error (beta near zero -- the
  // fix is roll_ki). The control law never writes ship:control:yaw.
  // hdgerr is the signed heading error the caller handed in.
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
  // dt is the game time between one tick of the control law and the next,
  // seconds, averaged over the ticks since the previous row. One physics
  // tick times warp means the loop is keeping up with the game; more means
  // each pass is taking longer than a physics tick to compute. t is the
  // control law's own clock reading, taken after the caller's guidance has
  // run, so rows are a second apart to within a physics tick.
  local col_names is list("t", "alt", "err", "gcmd", "acmd", "gamma", "acc",
                          "inc", "errE", "errB", "cmd", "pitch", "aoa",
                          "elev", "bankcmd", "bank", "ail",
                          "beta", "hdgerr", "sperr", "thr", "cthr",
                          "tas", "q", "warp", "mass", "dt").

  // --- taking the controls --------------------------------------------------
  // Take the axes off AFBW before anything else: it wins the arbitration
  // against kOS, so a raw control command written while it holds an axis is
  // obeyed by nothing but the variable that reads it back.
  local afbw_released is afbw_release().

  // SAS holds an attitude of its own by writing the same axes the control
  // law writes, so the two fight, and SAS wins. Switched off for the run, and
  // handed back only if this call was what took it, so a pilot who had it
  // off keeps it off.
  local sas_was_on is sas.
  if sas_was_on { set sas to false. }

  local thr_at_engage is throttle.                    // hold present throttle
  // The angle of attack the aircraft is flying as the control law takes over,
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

  // Lines beginning '#' are the settings the flight is judged against.
  // thr_at_engage is what the throttle loop's correction is added to, and
  // aoa_at_engage is what balance_pid's pitch deviation is added to -- both
  // datums for the same reason: a loop captured at zero error commands zero,
  // not "hold what you have", so the datum supplies what the loop cannot.
  local settings is "# thr_at_engage " + round(thr_at_engage, 3)
      + "  aoa_at_engage " + round(aoa_at_engage, 2) + " deg"
      + "  pilotpitchtrim " + round(ship:control:pilotpitchtrim, 4)
      + "  n_max " + n_max
      + "  bank_max " + round(bank_max, 1) + " deg"
      + "  tau_alt " + tau_alt + " s  tau_spd " + tau_spd + " s"
      + "  gamma_clamp " + gamma_clamp + " deg  acc_clamp " + acc_clamp + " g"
      + "  acc_tau " + acc_tau + " s"
      + "  balance_err_clamp " + balance_err_clamp + " deg"
      + "  aoa_clamp_ " + aoa_clamp_ + " deg"
      + "  setpoint_slew " + setpoint_slew + " deg/s"
      + "  afbw_released " + afbw_released
      + "  throttle_release_bound " + afbw_throttle_release_bound()
      + "  sas_was_on " + sas_was_on
      + "  ipu " + config:ipu
      + "  ipu_prior " + ipu_prior.
  local gains is "# gains (kp ki kd)  hdg " + hdg_pid:kp + " " + hdg_pid:ki + " " + hdg_pid:kd
      + "  energy " + energy_pid:kp + " " + energy_pid:ki + " " + energy_pid:kd
      + "  balance " + balance_pid:kp + " " + balance_pid:ki + " " + balance_pid:kd
      + "  pitch " + pitch_pid:kp + " " + pitch_pid:ki + " " + pitch_pid:kd
      + "  roll " + roll_pid:kp + " " + roll_pid:ki + " " + roll_pid:kd
      + "  (pitch, roll kp kd divided by the row's warp)".
  // balance_pid's clamp is pitch_range. hdg_pid's is written every tick to
  // the caller's bank_limit; the value recorded here is the one it was built
  // with, +/-bank_max. energy_pid's clamps are set each tick to the reachable
  // thrust range, so the header cannot record them.
  local limits is "# limits (min max)  hdg " + hdg_pid:minoutput + " " + hdg_pid:maxoutput
      + "  balance " + balance_pid:minoutput + " " + balance_pid:maxoutput.

  // Let go of every axis before taking the ones the control law flies. The
  // raw control structure belongs to the vessel, not to the program, so an
  // axis keeps whatever value was last written into it -- including by a
  // previous run -- and kOS goes on applying that value to any script holding
  // raw control, whether or not this one writes the axis. Neutralize is what
  // releases an axis; leaving it alone does not, and writing zero to it is a
  // command, not a release.
  set ship:control:neutralize to true.

  // --- state the delegates share --------------------------------------------
  local started    is false.  // whether "tick" has run yet
  local recovering is false.  // wings-level recovery latch
  local pitch_sp   is 0.      // slewed pitch setpoint; the first tick starts
                              // it at the attitude the nose actually holds
  local sp_last    is 0.      // game time of the previous tick's slew
  local tick_count is 0.      // ticks since the last row
  local tick_since is 0.      // game time the tick_count window opened

  // What the last tick computed, kept for "row": "tick" assigns each with SET.
  local now             is 0.
  local last_hdg_err    is 0.
  local last_target_alt is 0.
  local last_target_spd is 0.
  local speed       is 0.
  local gamma_cmd   is 0.
  local acmd        is 0.
  local gamma_      is 0.
  local acc_deg     is 0.
  local income_max  is 0.
  local err_e       is 0.
  local err_b       is 0.
  local pitch_      is 0.
  local bank_       is 0.
  local bankcmd     is 0.
  local elevator    is 0.
  local aileron     is 0.
  local warp_       is 1.

  // --- the control law --------------------------------------------------------
  // One pass. What guidance hands in:
  //   hdg_err     deg, signed as heading_error() returns it: positive when
  //               the wanted heading is to the right of the nose
  //   target_alt  m above sea level
  //   vs_ff       m/s, the rate at which target_alt is itself moving; added
  //               to the climb-rate demand so a moving target is followed
  //               without a standing error. Zero for a fixed altitude.
  //   target_spd  m/s, surface speed
  //   bank_limit  deg, the largest bank the heading loop may command; must
  //               be above zero and no more than bank_max
  //   turn_hold   +1 or -1 to hold a turn at bank_limit in that direction of
  //               hdg_err whatever the heading loop says, 0 to let the
  //               heading loop decide
  //
  // SIGN CHECK (roll): this loop is already flown -- level_flight.ks runs the
  // identical bank_angle() -> roll_pid -> ship:control:roll pipeline. A wrong
  // sign here is positive feedback, not a wrong-way bank: the aircraft rolls
  // off continuously to the aileron stop instead of settling. If that
  // happens, negate roll_pid's output where it reaches ship:control:roll; not
  // bank_angle(), which other scripts have flown.
  // SIGN CHECK (heading): the aircraft should roll toward the wanted heading
  // and hdgerr should shrink within a second or two of engaging. If it grows
  // instead, the loop is feeding back positively and the run is over --
  // negate hdg_pid's output where it sets roll_pid:setpoint, not
  // heading_error().
  local tick_fn is {
    parameter hdg_err, target_alt, vs_ff, target_spd, bank_limit, turn_hold.

    set now to time:seconds.
    if started {
      set tick_count to tick_count + 1.
    } else {
      set pitch_sp to pitch_angle().
      set sp_last to now.
      set tick_since to now.
      set started to true.
    }
    set last_hdg_err to hdg_err.
    set last_target_alt to target_alt.
    set last_target_spd to target_spd.

    // outer loops -> inner setpoints. kOS's PIDLoop computes setpoint - input,
    // so hdg_pid, fed hdg_err as its input against a setpoint of zero, returns
    // the negative of the bank wanted -- negate it back. energy_pid and
    // balance_pid below are fed their errors negated for the same reason.
    set hdg_pid:minoutput to -bank_limit.
    set hdg_pid:maxoutput to bank_limit.
    set bankcmd to hdg_pid:update(now, hdg_err).
    // roll_pid's setpoint is written below, after the turn hold and the
    // wings-level override have had their say.

    // TECS. Rate demands from the errors, each clamped, both priced in
    // flight-path degrees; then the measured rates in the same currency.
    set speed to ship:velocity:surface:mag.
    if now > acc_last_t {
      local raw is (speed - acc_last_spd) / (now - acc_last_t) / constant:g0.
      set acc_g to acc_g + (raw - acc_g) * min(1, (now - acc_last_t) / acc_tau).
      set acc_last_spd to speed.
      set acc_last_t to now.
    }
    local vs_cmd is vs_ff + (target_alt - ship:altitude) / tau_alt.
    set gamma_cmd to arcsin(max(-1, min(1, vs_cmd / max(speed, 1)))).
    set gamma_cmd to max(-gamma_clamp, min(gamma_clamp, gamma_cmd)).
    set acmd to max(-acc_clamp, min(acc_clamp,
                    (target_spd - speed) / tau_spd / constant:g0))
                * constant:radtodeg.
    set gamma_ to angle_of_ascent().
    set acc_deg to acc_g * constant:radtodeg.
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
    set income_max to (gamma_ + acc_deg)
                      + (1 - ship:control:mainthrottle) * twr * constant:radtodeg.
    set gamma_cmd to max(-gamma_clamp, min(gamma_cmd, income_max - acmd)).
    // SIGN CHECK (TECS): high and slow at trim is a distribution problem, not
    // an energy problem -- err_e near 0, err_b < 0, the nose dropping to trade
    // the height back into speed. Low and slow is an energy problem: err_e >
    // 0, throttle above its datum, err_b near 0. If pitch runs the wrong way,
    // negate err_b where it reaches balance_pid, not the energy arithmetic.
    set err_e to (gamma_cmd + acmd) - (gamma_ + acc_deg).
    set err_b to (gamma_cmd - gamma_) - (acmd - acc_deg).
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
    set bank_  to bank_angle().
    set pitch_ to pitch_angle().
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

    // The caller's turn hold replaces the heading loop's bank command with a
    // turn at the limit in one direction.
    if turn_hold <> 0 { set bankcmd to -turn_hold * bank_limit. }
    // Wings level while the longitudinal state is outside anything worth
    // steering through: flight path beyond twice gamma_clamp (more than any
    // demand the setpoint layer can issue) or angle of attack beyond
    // aoa_clamp_ (wing near departure). Latched, releasing only well inside
    // both bounds -- a bound with no gap is a chattering relay, and
    // autopilot_43886.csv toggled bankcmd 0/-60 in consecutive rows as |aoa|
    // grazed the bound, a 60 deg roll-setpoint step per toggle. Release: the
    // steepest legitimately demandable path, and half the AoA clamp, since
    // recovery holds wings level, where legitimate aoa is the trim band.
    // Recovery outranks navigation, so this runs after the turn hold.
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
    set warp_ to max(1, kuniverse:timewarp:rate).
    set pitch_pid:kp to pitch_kp0 / warp_.
    set pitch_pid:kd to pitch_kd0 / warp_.
    set roll_pid:kp  to roll_kp0  / warp_.
    set roll_pid:kd  to roll_kd0  / warp_.
    set aileron  to roll_pid:update(now, bank_).
    set elevator to pitch_pid:update(now, pitch_).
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
  }.

  // The control columns for the last tick, in col_names' order. Called in
  // the same pass as the tick it reports, so the values read live here --
  // altitude, throttle, airspeed -- belong to the same instant.
  local row_fn is {
    local beta is arcsin(vdot(ship:facing:starvector, ship:velocity:surface:normalized)).
    local dt_mean is 0.
    if tick_count > 0 { set dt_mean to (now - tick_since) / tick_count. }
    set tick_count to 0.
    set tick_since to now.
    return list(round(now, 1),
                round(ship:altitude, 1),
                round(last_target_alt - ship:altitude, 1),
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
                round(last_hdg_err, 1),
                round(last_target_spd - speed, 1),
                round(throttle, 3),
                round(ship:control:mainthrottle, 3),
                round(ship:airspeed, 1),
                round(dynamic_pressure(), 2),
                round(warp_, 1),
                round(ship:mass, 5),
                round(dt_mean, 4)).
  }.

  // Hand the controls back to the pilot, with the throttle setting they
  // engaged at.
  local release_fn is {
    set ship:control:pitch to 0.
    set ship:control:roll  to 0.
    set ship:control:mainthrottle to 0.
    set ship:control:pilotmainthrottle to thr_at_engage.
    set ship:control:neutralize to true.
    afbw_restore(afbw_released).
    if sas_was_on { set sas to true. }
    set config:ipu to ipu_prior.
  }.

  return lexicon(
    "tick", tick_fn,
    "row", row_fn,
    "release", release_fn,
    "col_names", col_names,
    "header", list(settings, gains, limits),
    "bank_max", bank_max).
}
