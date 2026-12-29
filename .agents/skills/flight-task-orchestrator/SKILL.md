# Skill: Flight Task Orchestrator

## Trigger
Use for non-trivial flight-control tasks spanning more than one of: flight dynamics, estimator, controller, PX4 code, MATLAB/Simulink, logs, parameters, actuator behavior, simulation, optimization or verification.

## Objective
Treat the request as a coupled flight-engineering problem rather than an isolated code edit.

## Causal chain
Build only the relevant portion:
plant → sensed state → estimator → setpoint generator → outer loop → inner loop → control allocation → actuator/propulsion → vehicle response → logs

## Check as relevant
- axes/frame convention;
- units;
- operating point;
- sample rates and scheduler timing;
- estimator latency;
- setpoint continuity;
- loop bandwidth;
- saturation;
- integrator behavior;
- actuator authority;
- allocation;
- gain scheduling;
- mode transitions;
- failsafe behavior;
- model/flight mismatch.

Before gain tuning, rule out unit, frame, timing, sign, estimator, saturation, actuator-authority and allocation errors.

## Verification
Prefer equation check → code-level test → MATLAB/Simulink → SIL/SITL → log comparison → HIL/flight only under appropriate engineering controls.
