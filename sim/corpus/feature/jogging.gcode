(Jogging: {jogx:<position>} jogs X to a machine position along a ramp of up to 25 moves; then Y back past zero,)
(a jog in inches mode (the mode is restored after), a short jog, and Z after a G-code move.)
G21 G90
{"jogx":20}
{"jogy":-5}
G20
{"jogx":0}
G21
{"jogx":0.005}
G0 X5 Y5
{"jogz":-2}
G0 X0 Y0 Z0
