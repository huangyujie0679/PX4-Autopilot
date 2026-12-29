# PX4 Frames, Units and Timing

Verify explicitly when relevant:
- NED vs ENU;
- FRD vs FLU;
- body vs earth frame;
- quaternion convention;
- radians vs degrees;
- rad/s vs deg/s;
- normalized thrust vs physical force;
- sample timestamp vs publication timestamp;
- controller dt source;
- estimator delay;
- callback/update cadence.

A frame, sign, unit or timing mismatch can mimic a tuning problem.
