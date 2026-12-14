// autoland.ks -- fly an approach to a runway from wherever the aircraft is
// and whatever it is doing: level off, go to a fix on the runway's extended
// centreline, line up, meet the approach slope from below in level flight,
// descend along it to the gate height, and go around.
//
//   run autoland.          to the runway, at the speed levelled off at
//   run autoland(100).     to the runway, at 100 m/s
//   run autoland(-1, -1).  the same approach to a line in clear air
// The speed is the aircraft's: nothing here knows its stall speed, so the
// speed asked for is the speed flown, and the fix is put far enough out to
// line up in at that speed. The aircraft is taken to the altitude the
// approach is flown from. Nothing about its state is refused.
//
// This script is the guidance. Each pass it works out where the aircraft is
// relative to the fix and to two lines -- the centreline over the ground and
// the slope above it -- and hands the control law in flight_control.ks a
// heading error, an altitude target and the rate that target is moving:
//
//   bearing to the fix, then
//   cross-track xtk --> course --> heading err  \
//   slope height    --> target_alt, vs_ff        >  flight_control.ks
//   approach speed  --> target_spd              /
//
// It does not land. Below the gate height it climbs back to the altitude it
// was holding and holds the centreline there until the pilot takes the
// aircraft. It only descends inside the corridor either side of the
// centreline that has been surveyed, and only where the slope can still
// be regained before the gate; an aircraft that passes the threshold
// without having taken up the slope has missed and holds its altitude. Design and what is still unknown: notes/autoland.md.
//
// Nothing here checks the ground under the path to the fix or the slope.
//
// If this script exits without "released" on the status line -- an uncaught
// exception -- AFBW stays switched off and the raw axes stay at whatever
// they last held; recover from AFBW's own toolbar button.

@lazyglobal off.

// Speed to hold once level, m/s. -1, or anything not above zero, holds the
// speed the aircraft levels off at.
parameter approach_spd is -1.
// Altitude of the runway at the threshold, metres above sea level. The
// default is the KSC pavement at its west end (survey_runway_17549952.csv).
// -1 is not a runway: it places a line in clear air so that the slope
// meets the altitude the aircraft levels off at virtual_capture metres
// short of the threshold, and the approach is flown with nothing under it.
parameter h_thr is 69.1.
// The threshold is the end of the runway the approach arrives over; the far
// point is anywhere further along the centreline, normally the other end.
// Defaults are the KSC runway's west and east ends, landing eastbound, as
// marked on the pavement in survey_runway_17549952.csv.
parameter thr_lat is -0.048561.
parameter thr_lng is -74.727906.
parameter far_lat is -0.049669.
parameter far_lng is -74.488871.

runoncepath("aero").            // heading_error(), ground_distance(),
                                // angle_of_ascent(), compass_heading()
runoncepath("flight_control").  // control_engage()

// --- tunables ---------------------------------------------------------------
// All but approach_alt, capture_min, capture_max and gear_dist have flown once, at
// 151 m/s and 6.7 km on a virtual runway (autoland_17548781.csv); what that
// flight showed of each is in notes/autoland.md. One flight at one
// condition.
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
// wings-level value. Flown at 295 m/s (autoland_17549015.csv): the turn it
// gave was 1.14 deg/s against the 1.12 of g tan(bank) / speed.
local bank_limit is 30.
// gate_height: height above the runway at which the descent ends, metres.
local gate_height is 60.
// corridor: how far either side of the centreline the ground has been
// surveyed, metres; the descent is flown only inside it. 2000 is the flank
// of survey_runway_17549952.csv, the survey the slope comment above reads
// its terrain angle from. The test against it is flown
// (autoland_17549015.csv).
local corridor is 2000.
// The fix stands on the extended centreline, far enough out that the
// aircraft has room to line up between it and the point where the slope
// arrives. Steering at it first means lining up always begins on the
// centreline, wherever the aircraft came from. The room is line_up_radii
// turn radii and line_up_taus of the cross-track law's time constants at
// the speed held: autoland_17548781.csv reached the fix 34 deg off the
// centreline's heading at 151 m/s and was within 50 m of the line 11 km
// later, and half a radius and three time constants make 11.1 km. An
// aircraft that reaches the fix heading away from the runway needs more
// than that and will line up late. fix_min is the nearest the fix is put
// and the distance that has flown; fix_max is the furthest, short of the
// range that stands across the eastbound centreline into KSC from 44 km
// (survey_runway_17548327.csv). line_up_radii, line_up_taus and fix_max
// are unflown.
local line_up_radii is 0.5.
local line_up_taus is 3.
local fix_min is 30000.
local fix_max is 38000.
// virtual_capture: for a virtual runway, how far short of the threshold the
// slope meets the altitude held, metres. It sets how long the descent is:
// 10 km of slope at 3 deg is 524 m of height.
local virtual_capture is 10000.
// virtual_floor: the lowest a virtual runway may be placed, metres above
// sea level. Inside 40 km of KSC and 5 km either side of the centreline the
// ground stays under 1362 m (survey_runway_17548327.csv). An aircraft that
// levels off too low for that climbs to where it is not.
local virtual_floor is 1500.
// approach_alt: for a real runway, the altitude held until the slope
// arrives, metres above sea level. It belongs to the runway and the
// direction, like the coordinates: under the eastbound centreline into KSC
// the ground inside the fix, 5 km either side, reaches 770 m
// (survey_runway_17548327.csv), and 1100 clears that by three times the
// 110 m the altitude wandered while slowing in autoland_17548781.csv. The
// slope meets it 19.7 km out. Unflown.
local approach_alt is 1100.
// capture_min, capture_max: the nearest and furthest from the threshold the
// slope may be met in level flight, metres, whatever approach_alt and the
// runway's altitude work out to. capture_min leaves 5 km of slope, 260 m
// of height, to be established on before the gate; capture_max leaves a
// third of the nearest fix's centreline to line up in. Unflown.
local capture_min is 5000.
local capture_max is fix_min * 2 / 3.
// gear_dist: how far from the threshold the gear is lowered, metres over
// the ground. The pilot's figure: down any earlier it is only drag. On a
// 3 deg slope 1 km out is 52 m up, so with the gate at 60 m the descent
// normally ends before the gear is reached; only an approach still above
// the slope at 1 km lowers it.
local gear_dist is 1000.
// level_within, level_for: the aircraft counts as level once its flight
// path has stayed within level_within degrees of the horizon for level_for
// seconds, and the approach is planned on the altitude and speed it then
// has.
// level_for is the altitude loop's own time constant, so the loop has had
// that long to act; at 1 deg and 170 m/s the vertical speed is 3 m/s.
local level_within is 1.
local level_for is 5.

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

// The point on the centreline dist metres short of the threshold, as a
// position on the ground.
function centreline_point {
  parameter dist.
  local angle is dist / radius * constant:radtodeg.
  local p is thr_hat * cos(angle) - along * sin(angle).
  return latlng(arcsin(max(-1, min(1, p:z))), arctan2(p:y, p:x)).
}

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
// Screen rows the fixed display occupies: a line saying where the approach
// has got to, a status line, then one line per value below it.
local title_row   is 0.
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
  // The approach as it will be flown from an altitude levelled off at and a
  // speed wanted:
  //   alt           the altitude to hold: for a real runway approach_alt,
  //                 kept inside what capture_min and capture_max allow; for
  //                 a virtual one alt_, or the lowest such a runway may be
  //                 flown from
  //   rwy_alt       the runway's altitude; for a virtual runway, placed so
  //                 the slope meets alt virtual_capture short of it
  //   capture_dist  how far short of the threshold the slope comes down to
  //                 alt
  //   spd           the speed to hold: the one wanted
  //   turn_radius   the radius of a turn at bank_limit and spd
  //   room          the centreline wanted between the fix and that point
  //                 to line up in at spd
  //   fix_dist      how far out the fix is put: capture_dist and room, but
  //                 no nearer than fix_min and no further than fix_max
  local plan_for is {
    parameter alt_, spd.
    local capture_ is virtual_capture.
    local rwy_alt_ is h_thr.
    local hold_ is alt_.
    if h_thr < 0 {
      set hold_ to max(alt_, virtual_floor + virtual_capture * tan_slope).
      set rwy_alt_ to hold_ - virtual_capture * tan_slope.
    } else {
      set capture_ to max(capture_min, min(capture_max, (approach_alt - h_thr) / tan_slope)).
      set hold_ to h_thr + capture_ * tan_slope.
    }
    local radius_ is spd ^ 2 / (constant:g0 * tan(bank_limit)).
    local room_ is line_up_radii * radius_ + line_up_taus * tau_xtk * spd.
    return lexicon(
      "alt", hold_,
      "rwy_alt", rwy_alt_,
      "capture_dist", capture_,
      "spd", spd,
      "turn_radius", radius_,
      "room", room_,
      "fix_dist", max(fix_min, min(fix_max, capture_ + room_))).
  }.

  // KSP's abort action group is a toggle, and the loop below ends when it
  // reads true, so one left set by an earlier run would end this run on its
  // first pass. Clear it and say so on the status line.
  local abort_note is "".
  if abort {
    set abort_note to "abort latch from an earlier run cleared.  ".
    set abort to false.
  }

  // Take the controls. The control law captures the throttle and angle of
  // attack being flown.
  local ctl is control_engage().
  local control_tick    is ctl["tick"].
  local control_row     is ctl["row"].
  local control_release is ctl["release"].

  // What the approach holds, and the runway and turn radius that go with
  // it. All are settled when the aircraft has levelled off; until then they
  // are only what they would be from where it is.
  local plan is plan_for:call(ship:altitude, ship:velocity:surface:mag).
  local alt_hold    is plan["alt"].
  local target_spd  is plan["spd"].
  local rwy_alt     is plan["rwy_alt"].
  local turn_radius is plan["turn_radius"].
  local fix_dist    is plan["fix_dist"].
  local fix_geo     is centreline_point(fix_dist).

  // --- state row ----------------------------------------------------------
  // The control law's columns come first and are described in
  // flight_control.ks. This script adds:
  // phase is LVL while levelling off, FIX while steering at the fix, INT
  // while holding alt_hold and capturing the centreline, SLP while
  // descending the slope, GA once the descent has ended -- below the gate
  // height, past the threshold or outside the corridor -- and the aircraft
  // is climbing back to alt_hold. MISS is the threshold having been passed
  // without the slope ever being taken up: alt_hold is held.
  // fixd is the distance over the ground to the fix, 0 before the aircraft
  // is level and once the fix is reached.
  // d, xtk are runway_fix()'s. course is the compass heading being asked
  // for: the heading held while levelling off, then the bearing of the fix,
  // and after it the centreline's heading turned toward the centreline by
  // up to the intercept angle.
  // href is the slope's altitude above sea level at this d; gsdev is the
  // aircraft's altitude less href, positive above the slope. hrwy is the
  // aircraft's altitude less the runway's, its height above the runway.
  // All three are 0 while levelling off, when a virtual runway has not yet
  // been placed.
  set col_names to ctl["col_names"]:copy().
  col_names:add("phase").
  col_names:add("fixd").
  col_names:add("d").
  col_names:add("xtk").
  col_names:add("course").
  col_names:add("href").
  col_names:add("gsdev").
  col_names:add("hrwy").

  // Lines beginning '#' are the settings the flight is judged against: this
  // script's own, then the control law's. A further '# level' line is
  // written among the rows when the aircraft has levelled off, with what
  // the approach was planned on.
  local pos is runway_fix().
  local settings is "# threshold " + thr_lat + " " + thr_lng
      + "  far " + far_lat + " " + far_lng
      + "  h_thr " + h_thr + " m ASL"
      + "  approach_spd " + approach_spd + " m/s"
      + "  slope " + slope + " deg"
      + "  tau_xtk " + tau_xtk + " s"
      + "  intercept " + intercept + " deg"
      + "  bank_limit " + bank_limit + " deg"
      + "  gate_height " + gate_height + " m"
      + "  corridor " + corridor + " m"
      + "  fix_min " + fix_min + " m"
      + "  fix_max " + fix_max + " m"
      + "  line_up_radii " + line_up_radii
      + "  line_up_taus " + line_up_taus
      + "  virtual_capture " + virtual_capture + " m"
      + "  virtual_floor " + virtual_floor + " m"
      + "  approach_alt " + approach_alt + " m"
      + "  capture_min " + capture_min + " m"
      + "  capture_max " + capture_max + " m"
      + "  gear_dist " + gear_dist + " m"
      + "  level_within " + level_within + " deg"
      + "  level_for " + level_for + " s"
      + "  gamma " + round(angle_of_ascent(), 2) + " deg"
      + "  rwy_hdg " + round(pos["rwy_hdg"], 2) + " deg"
      + "  d " + round(pos["d"]) + " m"
      + "  xtk " + round(pos["xtk"]) + " m".
  local flightlog is "autoland_" + round(time:seconds) + ".csv".
  log settings to flightlog.
  for line in ctl["header"] { log line to flightlog. }
  log col_names:join(",") to flightlog.

  clearscreen.
  show_status(abort_note + flightlog + "  backspace hands back.").

  // --- guidance loop --------------------------------------------------------
  // SIGN CHECK (cross-track): xtk should be positive with the centreline on
  // the aircraft's left, looking along the landing direction, and |xtk|
  // should shrink once the aircraft is lined up. If xtk has the wrong sign,
  // the fault is in right, above. If its sign is right and it grows, look
  // at hdgerr: shrinking means the course is being flown and is the wrong
  // course, so negate the arctan term where course is formed; growing means
  // the heading loop is not flying the course, which is flight_control.ks's
  // heading sign check. autoland_17549015.csv witnessed both signs right
  // with the centreline on the left.
  local phase       is "LVL".
  local done        is false.
  local last_note   is time:seconds.
  local level_since is time:seconds.  // when the flight path last left level
  local gear_lowered is false.  // whether this script put the gear down
  local turn_dir    is 0.   // turn-direction latch: +1 or -1 while a heading
                            // error near 180 deg holds one turn direction,
                            // 0 when released
  until done {
    local now is time:seconds.

    set pos to runway_fix().
    local fixd is 0.
    local course is 0.
    local hdg_err is 0.
    local aim_off is 0.

    // LEVEL OFF: wings level, and no altitude or speed to chase -- the
    // targets handed to the control law below are where the aircraft is, so
    // all it has to null is the rates. Once the flight path has stayed
    // level, plan the approach on the altitude and speed it has: hold them
    // if the approach can be flown from them, and otherwise the nearest
    // altitude and speed it can be flown from.
    if phase = "LVL" {
      set course to compass_heading().
      if abs(angle_of_ascent()) > level_within { set level_since to now. }
      if now - level_since >= level_for {
        local level_alt is ship:altitude.
        local wanted is approach_spd.
        if approach_spd <= 0 { set wanted to ship:velocity:surface:mag. }
        set plan to plan_for:call(level_alt, wanted).
        set alt_hold to plan["alt"].
        set target_spd to plan["spd"].
        set rwy_alt to plan["rwy_alt"].
        set turn_radius to plan["turn_radius"].
        set fix_dist to plan["fix_dist"].
        set fix_geo to centreline_point(fix_dist).
        set phase to "FIX".
        show_status("level -- fix " + round(fix_dist / 1000) + " km out, "
            + round(alt_hold) + " m, " + round(target_spd) + " m/s.").
        log "# level  level_alt " + round(level_alt) + " m ASL"
            + "  alt_hold " + round(alt_hold) + " m ASL"
            + "  target_spd " + round(target_spd, 1) + " m/s"
            + "  h_thr " + round(rwy_alt, 1) + " m ASL"
            + "  capture_dist " + round(plan["capture_dist"]) + " m"
            + "  turn_radius " + round(turn_radius) + " m"
            + "  room " + round(plan["room"]) + " m"
            + "  fix_dist " + round(fix_dist) + " m"
            + "  fix " + round(fix_geo:lat, 5) + " " + round(fix_geo:lng, 5) to flightlog.
      }
    }

    local href is rwy_alt + pos["d"] * tan_slope.
    local gsdev is ship:altitude - href.

    // TO THE FIX: steer at its bearing. It counts as reached within a turn
    // radius, so the turn onto the centreline begins about a radius early:
    // the radius of the speed being flown, if the aircraft has not yet
    // slowed to the one planned. It also counts as reached once it has
    // slipped more than 90 deg off the nose within four of the planned
    // radii -- an abeam pass the aircraft would otherwise circle back for --
    // but only below the slope, so that case never begins lining up with
    // the slope already overhead.
    if phase = "FIX" {
      set fixd to ground_distance(fix_geo).
      set course to fix_geo:heading.
      set hdg_err to heading_error(course).
      local radius_now is max(turn_radius,
          ship:groundspeed ^ 2 / (constant:g0 * tan(bank_limit))).
      if fixd < radius_now
         or (abs(hdg_err) > 90 and fixd < 4 * turn_radius and gsdev < 0) {
        set phase to "INT".
        set fixd to 0.
        set turn_dir to 0.
        show_status("fix reached -- lining up.").
      }
    }
    // ON THE CENTRELINE: aim off the centreline's heading toward the
    // centreline, by an angle that grows with the offset and stops at the
    // intercept angle. Right of the line steers left, so the angle is
    // subtracted.
    if phase <> "LVL" and phase <> "FIX" {
      set aim_off to max(-intercept, min(intercept,
          arctan(pos["xtk"] / max(1, tau_xtk * ship:groundspeed)))).
      set course to mod(pos["rwy_hdg"] - aim_off + 360, 360).
      set hdg_err to heading_error(course).
    }
    // A heading error near 180 deg flips sign sample to sample and the bank
    // command with it: latch one turn direction and hold it until the error
    // is well inside the wrap. Thresholds as in autopilot.ks, where
    // autopilot_17548273.csv flew them.
    if abs(hdg_err) > 120 and turn_dir = 0 {
      set turn_dir to choose 1 if hdg_err > 0 else -1.
    }
    if abs(hdg_err) < 90 { set turn_dir to 0. }

    // VERTICAL: which altitude to hold, and how fast that altitude is itself
    // moving. The slope is taken up only inside the surveyed corridor, and
    // left on going outside it.
    // The slope is taken up once it has come down to the aircraft, inside the
    // corridor. If the aircraft is above it -- not yet down to alt_hold, or
    // not yet inside the corridor, when it arrived -- it is taken up only
    // while a descent at twice the slope's angle would still regain it
    // before the gate, and never further out than the fix; otherwise the
    // aircraft stays level, and the approach is missed on passing the
    // threshold.
    if phase = "INT" and gsdev >= 0 and abs(pos["xtk"]) < corridor
       and pos["d"] <= fix_dist
       and gsdev <= (pos["d"] - gate_height / tan_slope)
                    * (tan(2 * slope) - tan_slope) {
      set phase to "SLP".
      show_status("slope captured -- descending.").
    }
    if phase = "INT" and pos["d"] <= 0 {
      set phase to "MISS".
      show_status("threshold passed off the slope -- approach missed.").
    }
    // The descent ends at the gate height, at the threshold, on leaving the
    // corridor, or -- close in -- on being more than the gate height above
    // the slope, where regaining it would mean arriving at the gate in a
    // steep descent.
    if phase = "SLP" and (ship:altitude - rwy_alt < gate_height or pos["d"] <= 0
                          or abs(pos["xtk"]) >= corridor
                          or (gsdev > gate_height and pos["d"] < capture_min)) {
      set phase to "GA".
      show_status("descent ended -- going around.").
      if gear_lowered {
        set gear to false.
        set gear_lowered to false.
      }
    }
    // Gear: down on the slope inside gear_dist, and back up on going around
    // if it was this script that lowered it.
    if phase = "SLP" and pos["d"] < gear_dist and not gear {
      set gear to true.
      set gear_lowered to true.
    }
    local target_alt is alt_hold.
    local vs_ff is 0.
    local spd_cmd is target_spd.
    if phase = "LVL" {
      set target_alt to ship:altitude.
      set spd_cmd to ship:velocity:surface:mag.
    }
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

    control_tick:call(hdg_err, target_alt, vs_ff, spd_cmd, bank_limit, turn_dir).

    // one state row a second, to the console and the log
    if now - last_note >= 1 {
      local levelling is phase = "LVL".
      local row is control_row:call().
      row:add(phase).
      row:add(round(fixd)).
      row:add(round(pos["d"])).
      row:add(round(pos["xtk"], 1)).
      row:add(round(course, 2)).
      row:add(choose 0 if levelling else round(href, 1)).
      row:add(choose 0 if levelling else round(gsdev, 1)).
      row:add(choose 0 if levelling else round(ship:altitude - rwy_alt, 1)).
      log row:join(",") to flightlog.
      show_readout(row).
      local where is "  path " + round(angle_of_ascent(), 1) + " deg".
      if not levelling {
        set where to "  fix " + round(fixd / 1000, 1)
            + "  rwy " + round(pos["d"] / 1000, 1) + " km"
            + "  off " + round(pos["xtk"]) + " m".
      }
      print (phase + where):padright(terminal:width - 2) at (1, title_row).
      set last_note to now.
    }

    wait 0.
    if abort { set done to true. }
  }

  control_release:call().
  show_status("released -- controls handed back.").
}

fly_approach().
