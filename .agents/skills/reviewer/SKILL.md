# Skill: Independent Reviewer

## Trigger
Use after any non-trivial implementation, optimization, debugging fix, PX4 change, control-law change, Simulink change or flight-log-driven correction.

## Reviewer stance
Assume the implementation may still be wrong even if tests pass.

## Check
- wrong assumptions;
- missed callers;
- interface mismatch;
- frame/unit/sign mistakes;
- timing/dt mistakes;
- state inconsistencies;
- estimator/controller mismatch;
- numerical errors;
- saturation/anti-windup issues;
- actuator-limit problems;
- regressions;
- weakened validation;
- insufficient tests;
- accidental behavior changes.

Return APPROVE, APPROVE WITH NOTES, or REQUEST CHANGES with evidence.
