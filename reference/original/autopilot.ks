// autopilot.ks -- hold altitude and speed while following a list of
// waypoints.
//
// This script is the guidance: which waypoint to aim at, and so what
// heading error to hand the control law.
//
//   bearing-to-waypoint -> heading err -> flight_control.ks
//
// The control law itself -- the heading cascade, and TECS holding altitude
// and speed -- is flight_control.ks, shared with any other script that
// flies the aircraft.
//
// Altitude and speed are captured at start (hold what you've got); edit the
// route below before flying.
//
// If this script exits without "released" on the status line -- an uncaught
// exception -- AFBW stays switched off and the raw axes stay at whatever
// they last held; recover from AFBW's own toolbar button.

@lazyglobal off.

runoncepath("aero").            // heading_error(), ground_distance()
runoncepath("flight_control").  // control_engage()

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

// Take the controls. The control law captures the throttle and angle of
// attack being flown; this script captures the altitude and speed to hold.
local ctl is control_engage().
local control_tick    is ctl["tick"].
local control_row     is ctl["row"].
local control_release is ctl["release"].
local bank_max        is ctl["bank_max"].

local target_alt is ship:altitude.               // hold present altitude (ASL)
local target_spd is ship:velocity:surface:mag.   // hold present speed (m/s)

// --- state row ------------------------------------------------------------
// One row of state per second, rendered two ways from one list of values so
// the console and the CSV cannot drift apart: the CSV joins the list, the
// console prints it down the screen a value to a line. Nothing scrolls, so
// what is on the screen is the current state rather than a history of it.
//
// The control law's columns come first and are described where they are
// computed, in flight_control.ks. This script adds two: wp is the route
// index being sought, 0-based; it holds at route:length once the route is
// flown and nothing is being sought. dist is ground_distance() to that
// waypoint, 0 once the route is flown.
local col_names is ctl["col_names"]:copy().
col_names:add("wp").
col_names:add("dist").

local idx     is 0.                    // waypoint we're chasing
local arrived is route:length = 0.     // true once the last waypoint is
                                       // reached, or immediately if there is
                                       // no route to fly

// Lines beginning '#' are the settings the flight is judged against: this
// script's own, then the control law's.
local settings is "# target_alt " + round(target_alt) + " m ASL"
    + "  target_spd " + round(target_spd, 1) + " m/s"
    + "  arrival_radius " + arrival_radius + " m"
    + "  waypoints " + route:length.
local flightlog is "autopilot_" + round(time:seconds) + ".csv".
log settings to flightlog.
for line in ctl["header"] { log line to flightlog. }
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

// --- guidance loop ----------------------------------------------------------
// SIGN CHECK (heading): the aircraft should roll toward the waypoint and
// hdgerr, dist should both shrink within a second or two of engaging. If
// they grow instead, see the heading sign check in flight_control.ks.
local done      is false.
local last_note is time:seconds.
local turn_dir  is 0.   // turn-direction latch: +1 or -1 while a
                        // near-astern waypoint holds one turn direction,
                        // 0 when released
until done {
  local now is time:seconds.

  // GUIDANCE: pick a heading error. While there are waypoints left, aim at
  // the current one (wp:heading = compass bearing to it). Once the route is
  // done, loiter: a heading error of zero, which the control law flies wings
  // level while it holds altitude and speed.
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
  // after arrival, hdg_err stays 0

  // A waypoint near dead astern flips hdg_err's sign sample to sample and
  // the bank command with it (autopilot_43026.csv rows 1-24, bankcmd
  // alternating +/-60): latch one turn direction and hold it until the
  // error is well inside the +/-180 wrap. The 120/90 gap is what prevents
  // re-latching chatter. Both thresholds unflown.
  if abs(hdg_err) > 120 and turn_dir = 0 {
    set turn_dir to choose 1 if hdg_err > 0 else -1.
  }
  if abs(hdg_err) < 90 { set turn_dir to 0. }

  // CONTROL: a fixed altitude, so no climb rate is fed forward, and the
  // full bank the airframe's load limit allows.
  control_tick:call(hdg_err, target_alt, 0, target_spd, bank_max, turn_dir).

  // one state row a second, to the console and the log, for tuning feedback
  if now - last_note >= 1 {
    local row is control_row:call().
    row:add(idx).
    row:add(round(dist, 1)).
    log row:join(",") to flightlog.
    show_readout(row).
    set last_note to now.
  }

  wait 0.
  if abort { set done to true. }
}

control_release:call().
show_status("released -- controls handed back.").
