// autoland.ks -- fly an approach to a runway: capture its extended
// centreline, meet the approach slope from below in level flight, descend
// along it to the gate height, and go around.
//
// This script is the guidance. Each pass it works out where the aircraft is
// relative to two lines -- the centreline over the ground and the slope
// above it -- and hands the control law in flight_control.ks a heading
// error, an altitude target and the rate that target is moving:
//
//   cross-track xtk --> course --> heading err  \
//   slope height    --> target_alt, vs_ff        >  flight_control.ks
//   approach speed  --> target_spd              /
//
// It does not land. Below the gate height it climbs back to the altitude it
// engaged at and holds the centreline there until the pilot takes the
// aircraft. It only descends inside the corridor either side of the
// centreline that has been surveyed: if the slope arrives while the
// aircraft is still outside it, the approach is missed and the altitude is
// held. Design and what is still unknown: notes/autoland.md.
//
// Engage on a rough final: short of the threshold, below the slope, above
// the gate height, pointed within 90 degrees of the runway heading.
// Otherwise the script says which of those failed and takes nothing.
//
// If this script exits without "released" on the status line -- an uncaught
// exception -- AFBW stays switched off and the raw axes stay at whatever
// they last held; recover from AFBW's own toolbar button.

@lazyglobal off.

// The threshold is the end of the runway the approach arrives over; the far
// point is anywhere further along the centreline, normally the other end.
// Defaults are the KSC runway's west and east ends, landing eastbound, as
// marked on the pavement in survey_runway_17549952.csv.
parameter thr_lat is -0.048561.
parameter thr_lng is -74.727906.
parameter far_lat is -0.049669.
parameter far_lng is -74.488871.
// Altitude of the runway at the threshold, metres above sea level. The
// default is not a runway: it is a line in clear air above one, so the
// whole approach can be flown with nothing under it. The KSC pavement
// itself is at 69.1 m at that end (same survey).
parameter h_thr is 3000.
// Speed to hold from engagement on, m/s. -1 holds the speed being flown at
// engagement.
parameter approach_spd is -1.

runoncepath("aero").            // heading_error()
runoncepath("flight_control").  // control_engage()

// --- tunables ---------------------------------------------------------------
// Every value below is unflown.
// slope: the approach slope, degrees below the horizontal. Inside 40 km and
// within the corridor, the steepest ground under the eastbound approach to
// KSC stands 2.25 deg above the threshold (survey_runway_17549952.csv).
// What else bounds the slope is in notes/autoland.md.
local slope is 3.
// tau_xtk: seconds in which the cross-track law closes an offset from the
// centreline, were the heading loop to answer instantly. The lookahead
// distance of the usual statement of this law is tau_xtk times groundspeed.
// It has to be several times the heading loop's own time constant, which
// is speed / (1.5 g): a bank of 1.5 deg per degree of heading error turns
// the aircraft at g tan(bank) / speed. autopilot_44341.csv shows 20 s at
// 285 m/s against the 19 s that gives. At 100 m/s it is 7 s, a third of
// tau_xtk; above about 150 m/s tau_xtk is no longer several times it. That
// holds while the bank command is under bank_limit, which at 1.5 deg per
// degree is a heading error under 20 deg; beyond it the turn is at a fixed
// rate.
local tau_xtk is 20.
// intercept: the largest angle to the centreline the course may take, deg.
local intercept is 30.
// bank_limit: the largest bank the heading loop may command on approach,
// deg. At 30 the load factor is 1.15 and the stall speed 7% above its
// wings-level value.
local bank_limit is 30.
// gate_height: height above the runway at which the descent ends, metres.
local gate_height is 60.
// corridor: how far either side of the centreline the ground has been
// surveyed, metres; the descent is flown only inside it. 2000 is the flank
// of survey_runway_17549952.csv, the survey the slope comment above reads
// its terrain angle from.
local corridor is 2000.

// --- runway geometry ----------------------------------------------------------
// Positions are unit vectors from the body's centre, built from latitude and
// longitude in axes fixed to the body: x through (0 N, 0 E), y through
// (0 N, 90 E), z through the north pole. Nothing here depends on how the
// game's own axes are turning.
function unit_at {
  parameter lat_, lng_.
  return v(cos(lat_) * cos(lng_), cos(lat_) * sin(lng_), sin(lat_)).
}

// The cross product written out, so that which way it points does not
// depend on the handedness of the game's vectors.
function cross3 {
  parameter a, b.
  return v(a:y * b:z - a:z * b:y,
           a:z * b:x - a:x * b:z,
           a:x * b:y - a:y * b:x).
}

// thr_hat points from the body's centre at the threshold. along is the
// horizontal direction there toward the far point: the landing direction.
// right is horizontal and to the right of it. The centreline is the great
// circle through thr_hat in the direction of along, and right is
// perpendicular to the whole of it.
local thr_hat is unit_at(thr_lat, thr_lng).
local far_hat is unit_at(far_lat, far_lng).
local along   is (far_hat - thr_hat * vdot(far_hat, thr_hat)):normalized.
local right   is cross3(along, thr_hat).
local radius  is body:radius.
local tan_slope is tan(slope).

// Where the aircraft is against the runway, from its latitude and longitude:
//   d        metres over the ground still to fly to the threshold, measured
//            along the centreline; negative once past it
//   xtk      metres off the centreline, positive to the right of the landing
//            direction
//   rwy_hdg  compass heading of the centreline abeam the aircraft, deg
// rwy_hdg is worked out where the aircraft is, not at the threshold, because
// a great circle's compass heading changes along it.
function runway_fix {
  local lat_ is ship:latitude.
  local lng_ is ship:longitude.
  local p is unit_at(lat_, lng_).
  // The angle from the threshold to the point on the centreline abeam the
  // aircraft, measured at the body's centre, positive in the landing
  // direction.
  local past is arctan2(vdot(p, along), vdot(p, thr_hat)).
  // The direction the centreline runs at that point.
  local tangent is along * cos(past) - thr_hat * sin(past).
  local north_ is v(-sin(lat_) * cos(lng_), -sin(lat_) * sin(lng_), cos(lat_)).
  local east_  is v(-sin(lng_), cos(lng_), 0).
  return lexicon(
    "d", -radius * constant:degtorad * past,
    "xtk", radius * constant:degtorad * arcsin(max(-1, min(1, vdot(p, right)))),
    "rwy_hdg", mod(arctan2(vdot(tangent, east_), vdot(tangent, north_)) + 360, 360)).
}

// --- display --------------------------------------------------------------------
// Screen rows the fixed display occupies: a status line, then one line per
// value below it.
local status_row  is 1.
local readout_top is 3.
local col_names   is list().   // filled in once the control law is engaged

// Values are right-aligned in a fixed-width field, which is what erases the
// tail of a number that has shrunk: 0.2 printed over -10.53 without it leaves
// 0.2.53 on the screen. There are more values than the terminal has rows, so
// they run down the screen and then start a second column beside the first.
function show_readout {
  parameter values.
  local per_column is max(1, terminal:height - readout_top - 1).
  local i is 0.
  until i >= values:length {
    print col_names[i]:padright(8) + ("" + values[i]):padleft(10)
        at (1 + 21 * floor(i / per_column), readout_top + mod(i, per_column)).
    set i to i + 1.
  }
}

// The loop never scrolls, so a message that would have been printed overwrites
// the status line instead.
function show_status {
  parameter text.
  print text:padright(terminal:width - 2) at (1, status_row).
}

// --- the approach -----------------------------------------------------------------
function fly_approach {
  // Refuse an engagement the approach cannot be flown from, before taking
  // anything.
  local fix is runway_fix().
  local href is h_thr + fix["d"] * tan_slope.
  if fix["d"] <= 0 {
    print "autoland: already past the threshold (" + round(-fix["d"]) + " m). Not engaged.".
    return.
  }
  if ship:altitude >= href {
    print "autoland: above the slope by " + round(ship:altitude - href)
        + " m; the slope is met from below. Not engaged.".
    return.
  }
  if ship:altitude - h_thr < gate_height {
    print "autoland: " + round(ship:altitude - h_thr) + " m above the runway's "
        + h_thr + " m, under the gate height. Not engaged.".
    return.
  }
  if abs(heading_error(fix["rwy_hdg"])) >= 90 {
    print "autoland: heading away from the runway heading "
        + round(fix["rwy_hdg"]) + ". Not engaged.".
    return.
  }

  // KSP's abort action group is a toggle, and the loop below ends when it
  // reads true, so one left set by an earlier run would end this run on its
  // first pass. Clear it and say so on the status line.
  local abort_note is "".
  if abort {
    set abort_note to "abort latch from an earlier run cleared.  ".
    set abort to false.
  }

  // Take the controls. The control law captures the throttle and angle of
  // attack being flown; this script captures the altitude to hold until the
  // slope comes down to it, and the speed.
  local ctl is control_engage().
  local control_tick    is ctl["tick"].
  local control_row     is ctl["row"].
  local control_release is ctl["release"].

  local alt_hold   is ship:altitude.
  local target_spd is approach_spd.
  if approach_spd < 0 { set target_spd to ship:velocity:surface:mag. }
  set gear to true.

  // --- state row ----------------------------------------------------------
  // The control law's columns come first and are described in
  // flight_control.ks. This script adds:
  // phase is INT while holding alt_hold and capturing the centreline, SLP
  // while descending the slope, GA once the descent has ended -- below the
  // gate height, past the threshold or outside the corridor -- and the
  // aircraft is climbing back to alt_hold. MISS is the slope having arrived
  // while the aircraft was still outside the corridor: alt_hold is held and
  // no descent is made.
  // d, xtk are runway_fix()'s. course is the compass heading the cross-track
  // law is asking for: the centreline's heading, turned toward the
  // centreline by up to the intercept angle.
  // href is the slope's altitude above sea level at this d; gsdev is the
  // aircraft's altitude less href, positive above the slope, whatever the
  // phase. hrwy is the aircraft's altitude less h_thr, its height above the
  // runway.
  set col_names to ctl["col_names"]:copy().
  col_names:add("phase").
  col_names:add("d").
  col_names:add("xtk").
  col_names:add("course").
  col_names:add("href").
  col_names:add("gsdev").
  col_names:add("hrwy").

  // Lines beginning '#' are the settings the flight is judged against: this
  // script's own, then the control law's.
  local settings is "# threshold " + thr_lat + " " + thr_lng
      + "  far " + far_lat + " " + far_lng
      + "  h_thr " + h_thr + " m ASL"
      + "  slope " + slope + " deg"
      + "  tau_xtk " + tau_xtk + " s"
      + "  intercept " + intercept + " deg"
      + "  bank_limit " + bank_limit + " deg"
      + "  gate_height " + gate_height + " m"
      + "  corridor " + corridor + " m"
      + "  alt_hold " + round(alt_hold) + " m ASL"
      + "  target_spd " + round(target_spd, 1) + " m/s"
      + "  rwy_hdg " + round(fix["rwy_hdg"], 2) + " deg"
      + "  d " + round(fix["d"]) + " m"
      + "  xtk " + round(fix["xtk"]) + " m".
  local flightlog is "autoland_" + round(time:seconds) + ".csv".
  log settings to flightlog.
  for line in ctl["header"] { log line to flightlog. }
  log col_names:join(",") to flightlog.

  clearscreen.
  print "autoland  " + round(target_spd) + " m/s  " + flightlog at (1, 0).
  show_status(abort_note + "abort (backspace) hands controls back.").

  // --- guidance loop --------------------------------------------------------
  // SIGN CHECK (cross-track): xtk should be positive with the centreline on
  // the aircraft's left, looking along the landing direction, and |xtk|
  // should shrink from engagement. If xtk has the wrong sign, the fault is
  // in right, above. If its sign is right and it grows, look at hdgerr:
  // shrinking means the course is being flown and is the wrong course, so
  // negate the arctan term where course is formed; growing means the
  // heading loop is not flying the course, which is flight_control.ks's
  // heading sign check.
  local phase     is "INT".
  local done      is false.
  local last_note is time:seconds.
  until done {
    local now is time:seconds.

    set fix to runway_fix().
    set href to h_thr + fix["d"] * tan_slope.
    local gsdev is ship:altitude - href.

    // LATERAL: aim off the centreline's heading toward the centreline, by an
    // angle that grows with the offset and stops at the intercept angle.
    // Right of the line steers left, so the angle is subtracted.
    local aim_off is max(-intercept, min(intercept,
        arctan(fix["xtk"] / max(1, tau_xtk * ship:groundspeed)))).
    local course is mod(fix["rwy_hdg"] - aim_off + 360, 360).
    local hdg_err is heading_error(course).

    // VERTICAL: which altitude to hold, and how fast that altitude is itself
    // moving. The slope is taken up only inside the surveyed corridor, and
    // left on going outside it.
    if phase = "INT" and gsdev >= 0 {
      if abs(fix["xtk"]) < corridor {
        set phase to "SLP".
        show_status("slope captured -- descending.").
      } else {
        set phase to "MISS".
        show_status("outside corridor at slope -- approach missed.").
      }
    }
    if phase = "SLP" and (ship:altitude - h_thr < gate_height or fix["d"] <= 0
                          or abs(fix["xtk"]) >= corridor) {
      set phase to "GA".
      show_status("descent ended -- going around.").
    }
    local target_alt is alt_hold.
    local vs_ff is 0.
    if phase = "SLP" {
      // On the slope the target descends at the slope's tangent times the
      // speed at which the aircraft is closing on the threshold, and handing
      // the control law that rate is what lets it follow the slope without
      // trailing above it. The closing speed is the part of the groundspeed
      // that lies along the centreline: the nose is hdg_err + aim_off
      // degrees off the centreline's heading.
      set target_alt to href.
      set vs_ff to -ship:groundspeed * cos(hdg_err + aim_off) * tan_slope.
    }

    control_tick:call(hdg_err, target_alt, vs_ff, target_spd, bank_limit, 0).

    // one state row a second, to the console and the log
    if now - last_note >= 1 {
      local row is control_row:call().
      row:add(phase).
      row:add(round(fix["d"])).
      row:add(round(fix["xtk"], 1)).
      row:add(round(course, 2)).
      row:add(round(href, 1)).
      row:add(round(gsdev, 1)).
      row:add(round(ship:altitude - h_thr, 1)).
      log row:join(",") to flightlog.
      show_readout(row).
      set last_note to now.
    }

    wait 0.
    if abort { set done to true. }
  }

  control_release:call().
  show_status("released -- controls handed back.").
}

fly_approach().
