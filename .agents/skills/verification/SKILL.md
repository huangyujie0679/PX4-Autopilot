# Skill: Verification

## Trigger
Use when a change requires confidence beyond visual code inspection.

## Objective
Select the smallest verification set that can meaningfully falsify the implementation.

## Verification ladder
1. static reasoning / dimensional check;
2. unit test;
3. integration test;
4. compiler/type checker;
5. static analysis;
6. numerical test;
7. MATLAB simulation;
8. Simulink simulation;
9. SIL/SITL;
10. benchmark;
11. log comparison;
12. HIL / flight test under appropriate engineering controls.

Prefer regression tests that would have failed before the fix and pass after it.
