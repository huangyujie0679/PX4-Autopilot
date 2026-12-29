# Skill: Code Optimization

## Trigger
Use for latency, CPU, memory, allocation, throughput, I/O, build time, simulation speed, solver runtime, numerical cost or algorithmic complexity.

## Objective
Improve a measured bottleneck without damaging correctness, determinism, numerical fidelity or maintainability.

## Procedure
1. Define the metric.
2. Capture a baseline.
3. Profile or identify the dominant cost center.
4. Rank changes by impact and risk.
5. Change the actual bottleneck.
6. Re-run correctness checks.
7. Re-benchmark under comparable conditions.
8. Keep the change only if benefit is demonstrated.

Prefer algorithmic improvements before micro-optimizations.
