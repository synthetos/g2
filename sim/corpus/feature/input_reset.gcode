(Input action RESET: input 4 (action 8) closes at X >= 10 during a move; the firmware resets.)
;@switch 4 X >= 10
{di4ac:8}
G21 G90
G1 X40 F1000
G0 X0
