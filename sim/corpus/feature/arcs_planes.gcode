(Arcs in all three planes, center (IJK) and radius (R) forms, CW and CCW, plus a helix.)
G21 G90 G0 X0 Y0 Z0 F800
G17
G2 X10 Y0 I5 J0
G3 X0 Y0 I-5 J0
G2 X5 Y5 R5
G3 X0 Y0 R5
G18
G2 X10 Z0 I5 K0
G3 X0 Z0 I-5 K0
G19
G2 Y10 Z0 J5 K0
G3 Y0 Z0 J-5 K0
G17
G2 X0 Y0 Z-5 I5 J0
G0 Z0
