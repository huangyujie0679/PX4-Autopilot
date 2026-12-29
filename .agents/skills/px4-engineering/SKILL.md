# Skill: PX4 Engineering

## Trigger
Use for PX4 modules, parameters, uORB, scheduling, controllers, estimators, control allocation, SITL, failsafe logic or actuator paths.

## Objective
Make changes consistent with PX4 execution semantics and closed-loop behavior.

## Inspect as relevant
- module lifecycle;
- callback/update rate;
- uORB producer/consumer path;
- message timestamps;
- parameter declarations/defaults;
- estimator validity;
- control-mode flags;
- setpoint topics;
- frame/unit semantics;
- controller hierarchy;
- saturation and integrator reset;
- control allocation and actuator constraints;
- mode transitions and failsafe;
- SITL coverage.

For closed-loop behavior trace:
setpoint source → topic → controller update → state/error → controller output → allocation → actuator command.

Explicitly verify update frequency, dt source, timestamp age, callback cadence and delayed-state/setpoint use.
