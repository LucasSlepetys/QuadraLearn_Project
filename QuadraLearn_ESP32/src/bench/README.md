This directory is reserved for the ESP32 calibration and bench application
(diagram F05). It will share the same libraries and configuration as normal operation.
Its entry point, test commands and build selection are not implemented yet.

PC interfaces live in the neighbouring `pc_tools/bench_ui` directory. Only the
firmware side of calibration and bench control belongs here. The normal robot
program must not run capture scripts or rehearsal sequences automatically.
