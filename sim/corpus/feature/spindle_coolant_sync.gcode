(Spindle and coolant commands synchronized with motion: on, speed change, reversal, off.)
G21 G90
S1000 M3
G1 X10 F600
M8
G1 Y10
S2000
G1 X0
M7
M4 S500
G1 Y0
M9
M5
G0 X5
M30
