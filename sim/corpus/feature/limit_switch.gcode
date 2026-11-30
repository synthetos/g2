(Limit switch: input 2 is a limit (action 9) closing at X >= 50 during a move to X100; limits enabled.)
;@switch 2 X >= 50
{di2ac:9}
{lim:1}
G21 G90
G1 X100 F1000
G1 Y20
