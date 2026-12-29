# ULog Causal Analysis

Recommended order:
1. arming/takeoff/mode transitions;
2. controller and estimator timing;
3. setpoints and estimated states;
4. error and controller internal state;
5. controller output;
6. allocation/output saturation;
7. estimator innovations/status;
8. battery/thrust authority when relevant;
9. first deviation mapped to source-code state transitions.

Ask whether saturation, integrator growth, estimator change, dt/timestamp anomaly or mode transition came first.
