(Inverse-time feed (G93): F is moves per minute, so F60 = 1 s per move; then back to G94.)
G21 G90
G93
G1 X10 F60
G1 Y10 F120
G1 X0 Y0 F30
G2 X10 Y0 I5 J0 F60
G94
G1 X0 F600
