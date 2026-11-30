(Input action SHUTDOWN: input 4 (action 6) closes at X >= 40 during a move; G-code is refused until a clear.)
;@switch 4 X >= 40
{di4ac:6}
G21 G90
G1 X100 F1000
G1 Y20
{"stat":null}
{"clear":null}
{"stat":null}
G1 Y10 F1000
