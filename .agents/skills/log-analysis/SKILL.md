# Skill: Log Analysis

## Trigger
Use for runtime logs, traces, events, telemetry, performance logs, test logs and diagnostics.

## Objective
Reconstruct the causal sequence rather than summarize messages.

## Procedure
1. Normalize timestamps and ordering.
2. Identify phase boundaries, resets, mode changes and external events.
3. Find the first meaningful deviation.
4. Build a time window around it.
5. Correlate related signals/events.
6. Separate initiating events from downstream consequences.
7. Map events to source code, configuration and state transitions.
8. Generate competing hypotheses.
9. Seek evidence that falsifies each hypothesis.
10. Compare pre/post behavior after a fix when possible.

A late warning, saturation or reset may be a consequence rather than a cause.
