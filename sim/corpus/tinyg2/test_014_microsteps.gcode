(source: TinyG2 tests/test_014_microsteps.h, array test_microsteps)
(MSG**** Microstep Test [v1] ****)
G00 G17 G21 G40 G49 G80 G90
g0x0y0z0
{"1mi":1}
{"2mi":1}
{"3mi":1}
{"4mi":1}
g0 x10
{"1mi":2}
x0
{"1mi":4}
x10
{"1mi":8}
x0
g0 y10
{"2mi":2}
y0
{"2mi":4}
y10
{"2mi":8}
y0
g0 z10
{"3mi":2}
z0
{"3mi":4}
z10
{"3mi":8}
z0
g0 a10
{"4mi":2}
a0
{"4mi":4}
a10
{"4mi":8}
a0
m2
