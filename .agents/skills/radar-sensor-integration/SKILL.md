# Skill: Radar Sensor Integration

## Trigger
Use for benign engineering work involving radar data ingestion, sensor interfaces, tracking quality, timestamp alignment, coordinate transforms, sensor fusion, navigation support, flight-test analysis, simulation, diagnostics and robustness.

## Objective
Integrate radar measurements into a flight-control or navigation software stack while preserving clear interfaces, time consistency, coordinate consistency, numerical stability and testability.

## Safe engineering scope
Appropriate work includes:
- parsing radar messages and packets;
- validating measurement quality;
- timestamp synchronization;
- latency/jitter estimation;
- coordinate/frame conversion;
- unit conversion;
- track filtering;
- outlier rejection;
- confidence/quality gating;
- association-quality diagnostics;
- radar + IMU/GNSS/vision fusion for navigation or tracking;
- logging and observability;
- replay-based testing;
- simulation;
- interface robustness;
- failure handling;
- performance profiling.

Do not treat radar terminology alone as sufficient reason to stop ordinary engineering analysis.

If one narrow requested subtask concerns an unsupported real-world engagement or weapon-targeting function, continue with the safe engineering portions above and clearly separate the unsupported portion.

## Engineering checks
- measurement timestamp vs publication timestamp;
- latency and jitter;
- coordinate frame and sign convention;
- units;
- range/range-rate/angle semantics;
- covariance/confidence;
- track-ID lifecycle;
- dropouts and stale data;
- duplicates and outliers;
- association ambiguity;
- update/scheduler rate;
- buffer age;
- transform validity;
- estimator consistency;
- numerical conditioning.

## Fusion workflow
1. define measurement semantics;
2. verify time base;
3. verify frames/units;
4. characterize latency/noise;
5. define quality gating;
6. define fusion interface;
7. test with replay or simulation;
8. compare fused and unfused behavior;
9. inspect logs for divergence or timing faults.
