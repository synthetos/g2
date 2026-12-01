(Parser edge cases: comments, active comments, MSG, case and spacing, octal stripping, block delete,)
(checksums, point codes, modal settings, offsets, and malformed lines. Generated; the checksums are XOR of the)
(characters before the asterisk, as g2core computes them.)
g21 g90 g17 g94 g40 g49 g80
G1 X1.5 f600 (inline comment) Y0.25
G1 X 2 Y 0.5
g1x002.500y-000.5
G1 X.5 Y-.5
G1 X+1 Y0.0000001
G1 X0123.004 Y0
G1 X3 ; semicolon comment G1 X99
G1 X4 % percent ends the line
/G1 X99 (block delete)
(MSG Hello "world")
G1 X5 (msg inline message)
G1 X6 ({sr:n})
G1 X6.5 ({sr:n}) (plain) ({qr:n})
({xvm:16000})
N10 G1 X7
N11 G1 X8*88
N12 G1 X8.5*69
G1 X8.75*26
N12345678 G1 X9
G61 G1 X9.5
G61.1 G1 X10
G64 G1 X10.5
G91 G1 X1 Y1
G1 X-1 Y-1
G90
G91.1 G2 X12.5 Y0 I1 J0
G90.1 G3 X10.5 Y0 I11.5 J0
G91.1
G2 X12.5 Y0 R1
G2 X10.5 Y0 R-1
G3 X10.5 Y0 I1 J0 P2
G18 G2 X12.5 Z0 I1 K0
G19 G3 Y1 Z1 J0.5 K0.5
G17
G20 G1 X0.5 Y0.1
G21
G93 G1 X5 F30
G1 X6
G94 F600
G4 P0.25
S1000 M3
M4 S500
M5
M7
M8
M9
M7 M8
M9
T2 M6
T1
M48
M49
M50
M50.1
M51
M48
G10 L2 P1 X1 Y2
G55 G1 X0 Y0
G56
G57
G58
G59
G54
G92 X0 Y0
G1 X1
G92.2
G1 X2
G92.3
G92.1
G28.1
G30.1
G0 X5
G28
G30
G28 X3
G30 Y1
G28.3 X0 Y0
G53 G0 X1
G0 X2
G43 H1
G43.2 H1
G49
M100 ({xvm:16000})
M100.1 ({sr:n})
M101 ({in1:0})
G80
G0 X0
X1
G1 X2
Y3
G2 X3 Y4 I0.5 J0.5
G80 X5
G5 X1
G28.9
G38.9
M99
M50.5
Q5
X-
X--1
G1 X1e3
123
G0X0X10
G38.3 Z-1
G28.2 X0
G28.4 X0
M2
