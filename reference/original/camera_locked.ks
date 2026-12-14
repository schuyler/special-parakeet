// Lock the stock camera behind and above the active vessel.
// Requires the KOS-StockCamera addon. Distance must be set or heading/pitch
// have no visible effect, since the camera stays at whatever distance LOCKED
// mode was left at. HEADING/PITCH zero-reference unverified against a live
// camera.

parameter distance_ is 30.
parameter heading_ is 180.
parameter pitch_ is 15.

local cam is addons:camera:flightcamera.
set cam:mode to "LOCKED".
set cam:distance to distance_.
set cam:heading to heading_.
set cam:pitch to pitch_.
