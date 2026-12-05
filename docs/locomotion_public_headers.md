# Locomotion public headers - first implementation stage

These are real C-compatible type definitions and function declarations, with
documentation for VS Code hover. They describe the approved interface. There are
no locomotion function bodies, hardware drivers, placeholder success results or
new physical settings in this stage.

The reference is [QuadraLearn - Locomotion Code Architecture V1](https://drive.google.com/file/d/1OZoEJ6eBuO32wNDOLFUqMpaiNgYB6fhc/view).
The header comments name the diagram's tab and box IDs. That diagram defines
responsibilities and contracts; it does not claim that runtime behaviour is built.

## Read these files in this order

Paths below are relative to `QuadraLearn_ESP32/`.

| File | What to look for | Diagram |
| --- | --- | --- |
| `lib/Locomotion/src/locomotion.h` | The nine public operations, plus initialize/update. Each comment explains inputs, permission, immediate reply and completion. | Tab 04 API01-API09; tab 03 A01/A08 |
| `lib/Locomotion/src/locomotion_types.h` | Commands, request results, states, operation progress, readiness, problems and the public status snapshot. | Tabs 05, 07, 08 |
| `lib/RobotTypes/src/robot_types.h` | Leg/joint indices, twelve mathematical angles, measurement quality/time. | R01-R02, I01 |
| `lib/Feedback/src/servo_feedback.h` | JointFeedbackSnapshot from a separate acquisition module. No new getter/acquisition API has been invented. | I02/I04, D06 |
| `lib/Imu/src/imu.h` | ImuSnapshot in robot-axis conventions; measurement acquisition remains separate from correction. | I03/I04, D06 |
| `lib/ServoOutput/src/servo_output.h` | The requested output action and its matching report, including each channel's state. | O01-O06, D05 |

`robot_geometry.h`, `servo_configuration.h`, `locomotion_settings.h` and
`hardware_settings.h` reserve the approved configuration owners (F06/D07).
Their fields/values remain to design. `LocomotionConfig` is an incomplete type:
it may be used in a pointer declaration but cannot be instantiated yet.

`Communication/src/communication.h` records the JSON boundary and reserves the
adapter interface (D02/R08). Its service functions and implementation come later.
`Kinematics` and `ServoSupport` contain responsibility notes until we review the
existing maths/conversion helpers for transfer.

## How application code will use this

An ESP32 caller includes `locomotion.h`. It constructs a command/context, calls
the corresponding public function and examines its `RequestResult`. The regular
application loop continues to call `locomotion_update` with shared sensor/output
snapshots; a command request does not advance gait time itself.

For example, after the functions have been implemented:

```c
#include "locomotion.h"

/* Inside a request handler; request_id and now_us come from its caller/clock. */
RequestContext request = { request_id, now_us };
MotionCommand motion = { 0.05, 0.0 };  /* Example request, not robot configuration. */
RequestResult reply = locomotion_set_motion(&request, &motion);

/* A reader gets a copy; changing this copy does not command the robot. */
LocomotionStatus status;
locomotion_get_status(&status);
```

`reply.accepted` answers admission/storage. `status` answers what is happening.
`set_motion` does not grant Start. For a finite action, inspect its original
request ID and `status.command[CMD_PREPARE]` (or the relevant command slot).
Check `status.leg[LEG_FR].valid` before interpreting its planned phase. Status is
not measured odometry or contact detection.

The example is illustrative, not an executable programme. Headers let code be
compiled against the declarations; linking an executable that calls them requires
their future definitions. No dummy implementations are supplied.

The C headers work in both C and C++. The `extern "C"` guard preserves C linkage
when implementations are later written in `.cpp`. No classes, dynamic allocation
or hardware/framework headers are introduced into this public layer.

## Startup and build locations

`src/robot/` and `src/bench/` are reserved with short application notes. The
generated `src/main.cpp` and `platformio.ini` are unchanged. We have not created
two competing entry points or chosen the future build filters yet.

The normal application will prime snapshots before command handling and serialize
all calls, as described in tab 03 and `src/robot/README.md`. The bench application
will reuse the same shared libraries/configuration. PC tools stay outside the
ESP32 project in `pc_tools/`; no Python tools are added in this step.

## Check the headers

In a PowerShell terminal opened in `QuadraLearn_ESP32`, run:

```powershell
.\test\check_public_headers.ps1
```

From the overall project root instead:

```powershell
.\QuadraLearn_ESP32\test\check_public_headers.ps1
```

The script finds GCC/G++ on PATH or the existing MSYS2 installation. Different
compiler paths can be supplied with `-CCompiler` and `-CppCompiler`.
It checks each header by itself, repeated inclusion, and all headers together in
C11/C++11. It does not link, run a test executable, upload firmware or touch PWM.
A pass establishes header consistency, not working walking/calibration/hardware.

## Still to design and implement

- Configuration records and the new robot's measured settings.
- Feedback, IMU, ServoOutput and Communication service functions.
- The application entry points, scheduling and selected PlatformIO builds.
- The private locomotion coordinator and reuse of the walking maths/helpers.
- JSON encoding/decoding and the PC interfaces.

Review each part in the diagram before implementing it. Keep the nine public
contracts stable unless we explicitly agree on a change.
