# Radar Integration Reference

Check:
- sensor transport and message schema;
- measurement timestamp and host receipt timestamp;
- latency, jitter and update rate;
- frame and transform chain;
- units;
- confidence/covariance;
- track persistence;
- stale/dropout/outlier policy;
- buffer depth;
- replay support;
- logging fields;
- estimator/navigation handoff.

Prefer:
radar transport → decode → normalize units/frames → timestamp validation → quality gating → tracking/filtering → fusion/navigation interface → logging/verification.
