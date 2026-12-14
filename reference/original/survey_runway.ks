// survey_runway.ks -- measure a runway and the terrain under its approaches.
//
// Three marks taken with the craft parked on the pavement, then a profile
// that needs no particular position:
//
//   run survey_runway("a").        parked on the centreline at one end
//   run survey_runway("b").        parked on the centreline at the other
//   run survey_runway("edge").     parked at a pavement edge, anywhere along it
//   run survey_runway("profile").  terrain under both extended centrelines
//
// Marks are kept in runway.json between runs. The profile writes
// survey_runway_<t>.csv: the marks as '#' metadata, then one row per sample.
//
// s is distance along the ground from mark a toward mark b, metres. Negative
// s is the approach that lands over a toward b; s beyond the runway's length
// is the approach that lands over b toward a.
//
// All geometry is done on unit vectors built from latitude and longitude, in
// coordinates fixed to the body, so nothing here depends on where the craft
// is or on how the game's own axes are turning when a sample is taken.

@lazyglobal off.

parameter mode is "profile".
// How far beyond each end the profile reaches, metres.
parameter reach is 40000.
// Distance between samples along the track, metres.
parameter spacing is 250.
// How far either side of the centreline the two flanking sample lines run,
// metres: the profile reports the highest ground across that corridor, since
// an approach is not on the centreline until it has captured it.
parameter flank is 2000.

local marks_file is "runway.json".

// The point on a unit sphere at a latitude and longitude, degrees.
function unit_at {
  parameter lat_, lng_.
  return v(cos(lat_) * cos(lng_), cos(lat_) * sin(lng_), sin(lat_)).
}

function lat_of {
  parameter p.
  return arcsin(max(-1, min(1, p:z))).
}

function lng_of {
  parameter p.
  return arctan2(p:y, p:x).
}

// Terrain height above sea level under a point on the unit sphere, metres.
// Negative where the ground is below sea level.
function terrain_under {
  parameter p.
  return body:geopositionlatlng(lat_of(p), lng_of(p)):terrainheight.
}

// Compass bearing at the first point of the great circle toward the second,
// degrees, 0..360.
function initial_bearing {
  parameter lat1, lng1, lat2, lng2.
  local d_lng is lng2 - lng1.
  return mod(arctan2(sin(d_lng) * cos(lat2),
                     cos(lat1) * sin(lat2) - sin(lat1) * cos(lat2) * cos(d_lng))
             + 360, 360).
}

function load_marks {
  if exists(marks_file) { return readjson(marks_file). }
  return lexicon().
}

// Record where the craft is parked. surface is the altitude of the craft's
// lowest point, which parked is the altitude of the pavement; terrain is what
// kOS reports for the ground at the same spot. The two differ wherever the
// pavement is a structure standing on the terrain rather than the terrain
// itself. bottom_radar and core_radar are the two radar altitudes read while
// touching the pavement: near zero if radar altitude sees the pavement,
// near surface - terrain if it sees through to the ground beneath.
function take_mark {
  parameter name.
  if not (ship:status = "LANDED" or ship:status = "PRELAUNCH") {
    print "survey_runway: status is " + ship:status + "; park on the pavement first.".
    return.
  }
  local box is ship:bounds.
  local geo is ship:geoposition.
  local mark is lexicon(
    "lat", geo:lat,
    "lng", geo:lng,
    "surface", box:bottomalt,
    "terrain", geo:terrainheight,
    "bottom_radar", box:bottomaltradar,
    "core_radar", alt:radar,
    "gear", gear,
    "vessel", ship:name).
  local marks is load_marks().
  set marks[name] to mark.
  writejson(marks, marks_file).
  print "survey_runway: mark " + name + " recorded in " + marks_file + ".".
  print "  lat " + round(mark["lat"], 6) + "  lng " + round(mark["lng"], 6).
  print "  surface " + round(mark["surface"], 2) + " m ASL"
      + "  terrain " + round(mark["terrain"], 2) + " m ASL".
  print "  bottom_radar " + round(mark["bottom_radar"], 2) + " m"
      + "  core_radar " + round(mark["core_radar"], 2) + " m"
      + "  gear " + mark["gear"].
}

function mark_line {
  parameter name, mark.
  return "# mark " + name
      + "  lat " + round(mark["lat"], 6)
      + "  lng " + round(mark["lng"], 6)
      + "  surface " + round(mark["surface"], 2) + " m ASL"
      + "  terrain " + round(mark["terrain"], 2) + " m ASL"
      + "  bottom_radar " + round(mark["bottom_radar"], 2) + " m"
      + "  core_radar " + round(mark["core_radar"], 2) + " m"
      + "  gear " + mark["gear"]
      + "  vessel " + mark["vessel"].
}

function profile {
  local marks is load_marks().
  if not (marks:haskey("a") and marks:haskey("b")) {
    print "survey_runway: marks a and b are both needed before a profile.".
    return.
  }
  local mark_a is marks["a"].
  local mark_b is marks["b"].

  // a_hat points from the body's centre at mark a. along is the horizontal
  // direction at a toward b: what is left of b_hat once its component along
  // a_hat is taken away. The track is every point a_hat*cos(angle) +
  // along*sin(angle), and the angle is ground distance over body radius.
  // across is perpendicular to the whole track, so it points the same way
  // off the centreline at every sample.
  local a_hat  is unit_at(mark_a["lat"], mark_a["lng"]).
  local b_hat  is unit_at(mark_b["lat"], mark_b["lng"]).
  local along  is (b_hat - a_hat * vdot(b_hat, a_hat)):normalized.
  local across is vcrs(a_hat, along).

  local radius  is body:radius.
  local rwy_len is radius * constant:degtorad * vang(a_hat, b_hat).
  local hdg_ab  is initial_bearing(mark_a["lat"], mark_a["lng"],
                                   mark_b["lat"], mark_b["lng"]).
  local hdg_ba  is initial_bearing(mark_b["lat"], mark_b["lng"],
                                   mark_a["lat"], mark_a["lng"]).
  local flank_angle is flank / radius * constant:radtodeg.
  // Where the "plus" flank line sits abeam mark a, so the h_plus column can
  // be placed on the map; which side vcrs() puts it on is not assumed.
  local plus_at_a is a_hat * cos(flank_angle) + across * sin(flank_angle).

  local flightlog is "survey_runway_" + round(time:seconds) + ".csv".
  log "# body " + body:name + "  radius " + radius + " m" to flightlog.
  log mark_line("a", mark_a) to flightlog.
  log mark_line("b", mark_b) to flightlog.
  log "# runway  length " + round(rwy_len, 1) + " m"
      + "  heading a->b " + round(hdg_ab, 3) + " deg"
      + "  heading b->a " + round(hdg_ba, 3) + " deg"
      + "  surface b - a " + round(mark_b["surface"] - mark_a["surface"], 2) + " m" to flightlog.
  if marks:haskey("edge") {
    local mark_e is marks["edge"].
    local e_hat is unit_at(mark_e["lat"], mark_e["lng"]).
    // The edge mark's distance off the a-b centreline: the angle between
    // e_hat and the plane of the track, times the radius.
    local half_width is abs(radius * constant:degtorad
                            * arcsin(max(-1, min(1, vdot(e_hat, across))))).
    log mark_line("edge", mark_e) to flightlog.
    log "# half_width " + round(half_width, 2) + " m (edge mark's distance off the a-b line)" to flightlog.
  } else {
    log "# half_width not surveyed (no edge mark)" to flightlog.
  }
  log "# profile  reach " + reach + " m  spacing " + spacing + " m  flank " + flank + " m"
      + "  plus flank abeam a at lat " + round(lat_of(plus_at_a), 5)
      + " lng " + round(lng_of(plus_at_a), 5) to flightlog.
  // h, h_plus, h_minus: terrain under the centreline and the two flank
  // lines, metres ASL, negative below sea level. h_max: the highest of the
  // three, and never below sea level, since over water the sea is the
  // obstacle. ang: how far above the horizontal h_max stands when seen from
  // the pavement at the nearer runway end, degrees; an approach slope has to
  // be steeper than the largest ang on its side by whatever clearance is
  // wanted. Zero along the runway itself.
  log "s,lat,lng,h,h_plus,h_minus,h_max,ang" to flightlog.

  print "survey_runway: runway " + round(rwy_len) + " m, heading a->b "
      + round(hdg_ab, 2) + " deg; sampling to " + flightlog + ".".

  // Largest ang on each approach, and where it is.
  local worst_a is 0.
  local worst_a_s is 0.
  local worst_b is 0.
  local worst_b_s is 0.

  local s is -reach.
  until s > rwy_len + reach {
    local angle is s / radius * constant:radtodeg.
    local centre is a_hat * cos(angle) + along * sin(angle).
    local h       is terrain_under(centre).
    local h_plus  is terrain_under(centre * cos(flank_angle) + across * sin(flank_angle)).
    local h_minus is terrain_under(centre * cos(flank_angle) - across * sin(flank_angle)).
    local h_max   is max(0, max(h, max(h_plus, h_minus))).
    local ang is 0.
    if s < 0 {
      set ang to arctan2(h_max - mark_a["surface"], -s).
      if ang > worst_a { set worst_a to ang. set worst_a_s to s. }
    } else if s > rwy_len {
      set ang to arctan2(h_max - mark_b["surface"], s - rwy_len).
      if ang > worst_b { set worst_b to ang. set worst_b_s to s. }
    }
    log list(round(s), round(lat_of(centre), 5), round(lng_of(centre), 5),
             round(h, 1), round(h_plus, 1), round(h_minus, 1),
             round(h_max, 1), round(ang, 3)):join(",") to flightlog.
    set s to s + spacing.
  }

  local over_a is "# approach over a (toward b): steepest terrain angle "
      + round(worst_a, 3) + " deg at s " + round(worst_a_s) + " m".
  local over_b is "# approach over b (toward a): steepest terrain angle "
      + round(worst_b, 3) + " deg at s " + round(worst_b_s) + " m".
  log over_a to flightlog.
  log over_b to flightlog.
  print over_a.
  print over_b.
  print "survey_runway: done.".
}

if mode = "profile" {
  profile().
} else if mode = "a" or mode = "b" or mode = "edge" {
  take_mark(mode).
} else {
  print "survey_runway: mode is a, b, edge or profile; got " + mode + ".".
}
