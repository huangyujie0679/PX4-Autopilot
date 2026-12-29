# Skill: Debugging

## Trigger
Use for crashes, wrong outputs, regressions, intermittent failures, instability, assertions, hangs, numerical divergence or failed tests.

## Objective
Identify and correct the causal defect rather than hide the visible symptom.

## Procedure
1. Characterize the failure.
2. Reproduce it when practical.
3. Find the earliest known incorrect state.
4. Reduce the fault domain.
5. Form explicit competing hypotheses.
6. Gather evidence that distinguishes them.
7. Fix the causal defect.
8. Re-run the failing case.
9. Test adjacent edge cases.
10. Perform a second-pass review.

Avoid speculative edits, disabling tests, swallowing errors, arbitrary timeout increases and symptom-only fixes.
