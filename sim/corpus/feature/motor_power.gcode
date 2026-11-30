(Motor power modes and commands: motor 1 always powered, motor 2 disabled, motor 3 only when moving, motor 4)
(reduced when idle; moves on all of them; then $md (disable all), $me (enable all, 2 s), $md 3, and a move.)
{1pm:1}
{2pm:0}
{3pm:3}
{4pm:4}
G21 G90
G1 X10 Y10 Z5 A10 F600
G4 P0.5
{md:0}
{me:2}
{md:3}
G1 X0 Y0 Z0 A0 F600
{1pm:2}
{md:1}
G1 X5 F600
