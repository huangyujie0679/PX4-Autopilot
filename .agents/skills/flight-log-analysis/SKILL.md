# Skill: Flight Log Analysis

## Trigger
Use for PX4 ULog, CSV exports, MATLAB timeseries, Simulink logsout, flight telemetry, actuator logs, estimator logs, controller states or mode events.

## Objective
Reconstruct the first causal deviation and connect it to vehicle dynamics and source code.

## Method
1. Identify arming/takeoff/mode/phase boundaries.
2. Establish a common time base.
3. Find the first signal that departs from nominal behavior.
4. Define pre-event and post-event windows.
5. Correlate command, estimated state, error, controller state, actuator output and vehicle response.
6. Separate initiating behavior from saturation/failsafe/reset consequences.
7. Map signals to PX4 topics, modules, parameters and source.
8. Compare against expected control-loop physics.
9. Generate and eliminate competing root-cause hypotheses.

## Compare after a fix
Use metrics such as tracking error, rate error, overshoot, settling time, integrator magnitude, saturation duration, control effort, estimator innovation and timing jitter.
