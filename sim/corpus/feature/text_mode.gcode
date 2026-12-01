(Text mode: $ej=0 switches replies to text. Prompts, single values, groups and uber groups, sets, errors,)
(messages, inches, status reports while moving and on request, the help screens; $ej=1 switches back.)
$ej=0
$
$xvm
$x
$1
$sys
$sr
$xvm=15000
$xvm
$nope
$xvm=abc
$fv=2
G0 X1
G1 X2 F600
?
G20
$xvm
$x
$1
?
G21
(msg Hello text)
G1 X3 Y-1
M3 S1000
M5
$m
$q
$o
$di
$do
$$
$tv=0
G0 X0
$xvm
$tv=1
$sv=2
G0 X1
$sv=1
$1pm=2
$me
$md
$1
H
$h
$ej=1
{"xvm":null}
