(Homing X: a switch 20 mm below the start position; search, latch, zero backoff, then move.)
;@switch 1 X <= -20
{xhi:1}
{xhd:0}
{xsv:500}
{xlv:100}
{xlb:2}
{xzb:1}
{xtn:0}
{xtm:100}
G21 G90
G28.2 X0
G0 X10
G1 X20 F600
