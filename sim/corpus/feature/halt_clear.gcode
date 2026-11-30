(HALT input (action 3) at X >= 30, then {clear:n} and a move: g2core accepts it and reports running, but
the halt stopped the DDA timer for good, so no step is generated, and a job kill can't recover (finding 23).)
;@switch 3 X >= 30
{di3ac:3}
G21 G90
G1 X100 F1000
;@4000 {clear:n}
;@4100 G1 Y20 F1000
;@6000 
;@end 8000
