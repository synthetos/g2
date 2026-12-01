## Motion problem and expected behavior

What happens now, and what should happen after this change?

## Reproducer

- Does an existing program under `sim/corpus/` show the problem? Give its path.
- If not, which new corpus program does this PR add to demonstrate it?
- If no reproducer is possible, explain why and how the change was checked.

## Control

Which existing or newly added corpus program should be unaffected? Give its path
and explain what it controls for.

CI compares measured recordings and checks limits. These answers guide review;
CI derives coverage from source paths, corpus membership and recordings, not prose.
A motion-source change with no changed recording and no added program gets a
coverage note in the report.
