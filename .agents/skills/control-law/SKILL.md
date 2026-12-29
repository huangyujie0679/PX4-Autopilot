# Skill: Control Law Design and Review

## Trigger
Use for controller design, tuning, stability, loop shaping, discretization, gain scheduling, feedforward, anti-windup or implementation review.

## Objective
Connect control-theory intent to executable implementation.

## Establish first
- control objective;
- plant/operating point;
- state and measurement definitions;
- actuator authority;
- sample rate and delay;
- architecture;
- target bandwidth;
- performance metric.

## Review dimensions
- sign and units;
- linearization assumptions;
- poles/zeros;
- stability and margins;
- bandwidth separation;
- feedforward;
- integrator and anti-windup;
- derivative filtering;
- saturation/rate limits;
- gain scheduling;
- discretization;
- estimator latency;
- actuator dynamics;
- robustness;
- transition behavior.

Do not tune gains to hide structural implementation faults.
