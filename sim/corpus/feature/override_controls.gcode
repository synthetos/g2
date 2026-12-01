(Read-back distinguishes implemented factors from parsed no-op M50/M50.1 and broken enable setters.)
G21 G90 G94
M49
{m48:n}
M48
{m48:n}
M50 P0.5
{fro:n}
M50 P0
{froe:n}
M50.1 P0.5
{tro:n}
M50.1 P0
{troe:n}
{froe:0}
{troe:0}
{m48:0}
{fro:0.5}
{tro:0.5}
G1 X5 F600
G0 X0
