(Offsets with values that are not exact in binary: G10 L1/L2/L10/L20, tool lengths, G54-G56, G92 and)
(its suspend/resume/reset, inch mode, and the A axis in radius mode. Checks the canonical machine's arithmetic.)
{aam:3}
{ara:7.3}
G21 G90 G17 F731
G10 L2 P2 X1.3 Y-2.7 Z0.11
G10 L1 P2 X0.37 Y-0.29 Z-1.11
G55
G1 X3.3 Y1.7
G43 H2
G1 Z0.3
G43.2 H2
G1 Z0.7 X2.9
G49
G92 X0.7 Y0.1 Z-0.3
G1 X1.1 Y-0.9
G91 G1 X0.13 Y-0.17 Z0.19
G90
G92.2
G1 X1.9
G92.3
G1 X2.3 A13.7
G10 L20 P3 X0.9 Y-1.3
G56
G1 X0.3 Y0.6
G10 L10 P3 Z0.55
G43 H3
G1 Z1.9
G20
G1 X0.37 Y-0.21 A0.53
G91 G1 X0.011 Z-0.013
G90 G21
G92.1
G49
G54
G1 X0 Y0 Z0 A0
M30
