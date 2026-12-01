(Tram: three probes trip at three heights (inputs 5, 6, 7 at Z <= -3, -4, -2), {tram:1} computes the rotation)
(from them, moves then run rotated, {tram:null} reports it, {tram:0} resets it.)
;@switch 5 Z <= -3
;@switch 6 Z <= -4
;@switch 7 Z <= -2
G21 G90 G0 Z0
{prbin:5}
G0 X0 Y0
G38.2 Z-10 F200
G0 Z0
{prbin:6}
G0 X50 Y0
G38.2 Z-10 F200
G0 Z0
{prbin:7}
G0 X0 Y50
G38.2 Z-10 F200
G0 Z0
{"tram":null}
{"tram":1}
{"tram":null}
G0 X10 Y10 Z-1
G1 X40 Y20 F500
{"tram":0}
{"tram":null}
G0 X0 Y0 Z0
