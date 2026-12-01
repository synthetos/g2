(Feedhold, then queue flush: ! at 1.5 s, % at 2.5 s drops the queued moves; motion continues after ;@resume.)
G21 G90 G17
G1 X100 F1000
G1 Y50
G1 X0
;@resume
G0 X0 Y0
;@1500 !
;@2500 %
