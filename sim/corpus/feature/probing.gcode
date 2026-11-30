(Probing Z: the probe trips at Z <= -3. G38.2 hits; G38.3 short of it misses quietly; G38.4 moves away from
the contact; a last G38.2 short of it misses and alarms, which kills the job through the feedhold exit.)
;@switch 5 Z <= -3
{prbin:5}
G21 G90 G0 Z0
G38.2 Z-10 F100
G0 Z0
G38.3 Z-2 F100
G0 Z-5
G38.4 Z0 F100
G0 Z0
G38.2 Z-2 F100
G0 Z0
