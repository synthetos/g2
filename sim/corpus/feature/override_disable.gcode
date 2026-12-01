(Attempt M49 mid-move, read master flag, then restore factor explicitly; exposes ignored master flag.)
G21 G90 G94
{fro:0.5}
G1 X20 F600
G1 X30
G1 X40
;@1000 M49
;@1100 {m48:n}
;@2000 {fro:1}
;@2100 {fro:n}
