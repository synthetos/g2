(Arc edge cases: every cm_arc_feed error, full circles with turns, negative R, helices limited by the linear axis,)
(inverse time and inch arcs, modal G2 continuation, and the zero-offset alarm last, cleared at the end.)
G21 G90 G17 G0 X0 Y0 Z0
G2 X10 Y0 I5 J0
F600
G2 X10 Y0 R0.05
G2 X0 Y0 R5
G2 Z1 R5
G90.1
G2 X10 Y0 I5
G2 X10 Y0 I5 J0
G91.1
G0 X0 Y0
G2 X0 Y0 I-5 J0 P-1
G2 X0 Y20 I0 J5
G2 X0 Y0 I5 J0 P1.5
G0 X0 Y0
G2 I5 J0 P2
G3 I5 J0
G2 X6 Y0 R-5
G3 X0 Y0 R5
G2 X0 Y0 Z20 I5 J0
G0 Z0
G18 G2 X10 Z0 Y5 I5 K0
G19 G3 Y0 Z0 X-3 J-2.5 K0
G17 G0 X0 Y0 Z0
G93 G2 X0 Y0 I-3 J0 F2
G94 F600
G20 G2 X0.2 Y0 I0.1 J0 F20
G21 F600
G0 X0 Y0
G2 X10 Y0 I5 J0
X0 Y0 I-5 J0
F500
G2 X0 Y0 I0 J0
{clear:n}
G0 X0 Y0
