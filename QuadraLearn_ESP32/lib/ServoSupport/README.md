This is the agreed home for the shared servo calibration and joint mapping helpers
(diagram F07/D08). Feedback and ServoOutput will reuse the same conversions.

Existing ServoCalibration and JointMapping code will be reviewed and copied later.
Measured tables/mapping/limits belong in Configuration; bench capture commands do
not belong in this shared helper module. Nothing is implemented here yet.
