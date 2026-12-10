# QuadraLearn AI project handover

This file gives a new AI chat the final project context needed to explain, debug and extend QuadraLearn. It contains shareable technical information, approved behaviour and confirmed limitations. It does not contain a conversation transcript or personal discussion.

## 1. Instructions for the receiving AI

When this file is first supplied, give the reader a short introduction along these lines, then address their actual request:

> It is highly recommended to read the handover diagrams first. Start with tabs 00–03 to understand the project and the robot’s operating sequence. Follow tab 13 to set up the project, then run the example explained in tab 12. Use the other tabs as references when you need their APIs or begin implementing a module. You can ask me to explain the diagrams or code, help debug a problem, or plan and add new functionality using this handover and the project files you provide.

Give this introduction once, not before every answer. Uploading the handover alone is a request for context, not permission to change files, upload firmware or move the robot.

Working approach:

- Explain behaviour, file responsibilities, inputs, outputs and checks in plain language. The team should not need to understand every implementation line.
- Inspect the relevant current source before proposing a patch. This file describes a specific baseline and may become outdated. If repository or diagram access is unavailable, say so and request only the files needed for the task.
- Keep implemented behaviour, operator observations and proposed additions distinct. Report a discrepancy between code and an agreed requirement instead of silently choosing one.
- Preserve the working crawl, calibration, installed endpoints, existing benches and user edits unless the requested change requires otherwise. Do not remove checks just to make a test run.
- Use the established small C-style functions, structs/enums and short comments. Explain substantial new behaviour/interfaces and keep the diagrams aligned with approved changes. Folder examples below are recommendations for consistency, not a requirement to redesign teammates’ work.
- Keep hardware activation separate from host tests and build checks. Do not claim a physical test passed from a compilation, simulated test or successful PWM submission.

## 2. Baseline and references

- Repository: <https://github.com/LucasSlepetys/QuadraLearn_Project>
- Reviewed code: branch `main`, commit `96d71de3125375b12412c67ed235f5d02dc2f3bb` — **Project handover**. The working tree was clean before this documentation was added.
- Review date: **10 December 2026**.
- Main diagram: [Project HandOver.drawio](https://drive.google.com/file/d/1j4sbLqfFZtZiaS2vIMN58Jv4BUpZZV8X/view), reviewed revision modified `2026-12-10T18:12:45.570Z`.
- Paths in this document are relative to the repository root. Unless a full path is shown, firmware library paths start at `QuadraLearn_ESP32/lib/`.

The diagram explains intended use; current headers and implementation establish exact names and implemented behaviour. A new AI needs access to the repository or relevant attached files to verify or edit code. This document does not itself grant GitHub or Drive access.

Diagram tabs:

| Tabs | Purpose |
|---|---|
| 00–01 | Project map and interface-independent operating sequence |
| 02–03 | Prepare/stand and walk/pause/stop, using Python examples |
| 04–05 | Repair/endpoint capture; command results and recovery |
| 06 | Communication and runtime ownership |
| 07–10 | Feedback, IMU, Kinematics and Locomotion public APIs |
| 11–12 | JSON/new handlers; terminal example |
| 13–14 | Setup/run; adding team modules |

Red in the project map means **normally leave implementation unchanged**, not “do not call this module.” Python methods and ESP32 C functions are different entry points into the same robot behaviour.

## 3. What works and what remains open

**Implemented:** supported preparation from measured joint angles; floor confirmation; grounded posture changes; repeating crawl with support shifting; forward/backward travel, turning in place and combined travel/turning; zero-motion pause; explicit Stop with nominal-footprint return; fault reporting/recovery; servo feedback; robot-frame IMU; shared FK/IK/transforms; calibrated PWM output; production UART requests, replies and status; reusable Python client and terminal example.

**Current operating decisions:**

- Crawl is the supported gait. `GAIT_TROT` and the wire value `"trot"` are recognized, but selection returns `LOCO_UNSUPPORTED_GAIT`. Trot is deferred; do not restore an older experimental trot implementation as part of unrelated work.
- Motion input is signed forward velocity plus yaw rate. Negative velocity means backward. There is no sideways-velocity input.
- IMU acquisition and the correction infrastructure remain active, but the committed roll/pitch **P, I and D gains are all zero**. This produces no PID tilt correction from a fresh initialization; required IMU health checks still apply. Do not equate zero gains with removal of the IMU requirement.
- External joint feedback establishes the initial measured pose. After that capture, bad feedback is warning-only for locomotion; it is not used to close a trajectory-following loop. Other consumers choose their own validity policy.
- Ordinary faults never intentionally disable PWM. They report the problem and hold or perform a feasible landing. Explicit operator `disable_pwm` is separate.
- Calls to shared modules are serialized in the application loop; the APIs do not promise arbitrary concurrent callers.

**Operator-observed baseline:** crawl, forward/backward movement and turning worked in physical tests. The operator reported at least ten minutes of operation with zero PID gains after correcting a power-supply current limit. That is a useful diagnostic precedent, not a guarantee of duration, balance, temperature or performance with different loads/settings. No new physical test was performed to create this handover.

**Not provided by this baseline:** a complete Luna acquisition/handler, camera processing, mapping/navigation/web application, measured world-position odometry, foot-contact/load sensors, validated dynamic trot, or a separately designed fully standalone ESP32 control-ownership policy. The Python terminal example needs terminal input; a later Pi server can import the same client without a terminal UI.

## 4. File ownership and the running application

```text
QuadraLearn_Project/
  QuadraLearn_ESP32/
    platformio.ini
    src/robot/
      main.cpp               entry point and snapshot copies
      robot_runtime.h/.cpp   existing service coordination
      team.h/.cpp            team integration point; currently empty
    src/bench/               isolated tests and calibration applications
    lib/
      Configuration/src/     physical/configuration data and motion settings
      RobotTypes/src/        shared IDs and measurement records
      Feedback/src/          ADC acquisition and measured joint snapshots
      Imu/src/               BNO085 acquisition and robot-frame conversion
      Kinematics/src/        pure FK, IK and coordinate transforms
      ServoSupport/src/     interpolation and joint-angle mapping
      ServoOutput/src/      calibrated PWM instructions and output reports
      Locomotion/src/        public commands, controller and gait planning
      Communication/src/    UART transport, router and JSON adapters
    test/ai_validation/      optional host/mock checks, not robot operation
  raspberry_pi/
    terminal_example.py     small working controller example
    quadralearn_client/
      robot_client.py       public Python API, worker, heartbeat and status
      robot_link.py         serial framing and request/reply matching
    requirements.txt
    tests/ai_validation/    mock client checks
  pc_tools/                 existing desktop benches and robot UIs
  docs/                     project documentation
```

`main.cpp` does this:

```cpp
// setup(): once
robot_runtime_initialize();

// loop(): every pass
robot_runtime_update();
servo_feedback_get_snapshot(&feedback);
imu_get_snapshot(&imu);
locomotion_get_status(&walking);
team_update(&feedback, &imu, &walking);
```

Initialization prepares configuration, initializes ServoOutput with PWM disabled, starts Feedback and IMU, opens the controller link, then initializes Locomotion and the router. It does not Prepare or Start automatically.

Each runtime pass advances Feedback, IMU, UART transport and the router; checks heartbeat; copies sensor/output records; advances Locomotion; submits any output instruction; services ServoOutput; and pumps UART again. `locomotion_update()` calculates instructions but does not directly read sensors or write PWM registers. The runtime passes instructions/reports between Locomotion and ServoOutput.

`ServoOutput/src/internal/servo_pwm.cpp` uses ESP32-S3 **MCPWM hardware**, twelve outputs on six shared 50 Hz timers. Hardware repeats pulses between application updates; software changes their targets. A delayed main loop is not by itself proof that PWM disappeared. Enable preloads a pulse while the signal is LOW and waits for it to latch; explicit shutdown prevents new rising edges and finishes active pulses. Preserve the shared-timer ownership and these transitions.

`team_update()` receives:

```cpp
void team_update(const JointFeedbackSnapshot *feedback,
                 const ImuSnapshot *imu,
                 const LocomotionStatus *walking);
```

Use the supplied copies during this call. They are refreshed on the next loop pass; editing a separate copy commands nothing. Do not retain them as an immutable historical record without making your own copy. A command issued from `team_update()` does not update the already-passed `walking` copy; observe a later pass or explicitly retrieve a new status copy when needed.

Return promptly. Do not reinitialize existing services, call `robot_runtime_update()` recursively, wait in a loop for a movement, or introduce long sensor reads/network waits. Feedback takes at most one synchronous ADC conversion per update and returns between samples. IMU setup/acquisition/recovery is a bounded cooperative state machine. Locomotion control is scheduled at 20 ms in this baseline; slower application work can cause stale inputs, UART backlog or timing faults.

**Heartbeat still applies to direct C calls.** The current runtime enforces the PC/Pi controller link even when `team.cpp` issues a command directly. A headless ESP32-only mode needs an explicit control-ownership design; bypassing the router alone does not remove this policy. Choose one owner of motion decisions rather than letting Pi and ESP32 logic compete.

## 5. Units, snapshots and shared maths

Body frame **B** is fixed at the chassis centre defined in `robot_geometry.cpp`: `+x` forward, `+y` robot-left, `+z` up. It is not the footprint centre or centre of mass. Public model units are metres, radians, radians/second and ESP32 microseconds. Physical servo calibration angles are degrees; PWM values are pulse widths/duty values. Keep those distinct.

Positive roll raises the left side; positive pitch lowers the front; positive yaw turns left when level. Joint order is hip roll, hip pitch, relative knee pitch. Leg order is FL, FR, RL, RR. `*_NONE` and `*_COUNT` are not array indices.

### Feedback and IMU

| Read | Exact C fields | Python reply fields |
|---|---|---|
| Joint angle | `feedback->joint[LEG_FL][JOINT_HIP_PITCH]` | `reply['data']['joint']['FL']['hip_pitch']` |
| Body orientation | `imu->roll`, `imu->pitch`, `imu->yaw` | `reply['data']['roll']`, etc. |
| Angular velocity | `imu->gyro.xyz_rad_s[0..2]` | `reply['data']['gyro']['xyz_rad_s']` |
| IMU reference identity | `imu->reference_epoch` | `reply['data']['reference_epoch']` |

An `AngleMeasurement` contains `value_rad`, `quality`, `sampled_at_us`. Only use a needed reading after checking quality, finite value and age. A getter copies cached data: it does not acquire a new sample, refresh its timestamp or clear transition flags.

```cpp
#include <math.h>
#include "esp_timer.h"

const AngleMeasurement *m = &feedback->joint[LEG_FL][JOINT_HIP_PITCH];
uint64_t now = (uint64_t)esp_timer_get_time();
uint64_t max_age_us = 250000; // Example consumer policy, not a universal rule.
bool usable = m->quality == MEASUREMENT_VALID && isfinite(m->value_rad)
    && m->sampled_at_us <= now && now - m->sampled_at_us <= max_age_us;
```

Feedback's twelve samples are not simultaneous; its averaged timestamp represents the contributing sample window. Failed readings may retain a previous value/time with invalid quality. Initial averaging requires a full window. Diagnostic getters are `servo_feedback_get_diagnostics()` and `imu_get_diagnostics()`.

The BNO085 uses **Game Rotation Vector and calibrated gyro**, without magnetic heading correction. The shared IMU module already applies mounting rotation before Euler extraction; consumers must not swap the axes again. Gyro is body-axis angular velocity, not generally the derivative of each Euler angle. Orientation and gyro arrive independently. Check each stream required by your algorithm. Game yaw drifts and is not compass north; a changed `reference_epoch` invalidates assumptions of continuous yaw across sensor recovery. Accuracy 0–3 is a sensor indicator, not an angle-error bound.

On UART, quality strings are `VALID`, `UNAVAILABLE`, `READ_ERROR`, `CONVERSION_ERROR`, `INVALID_VALUE`. `age_us` is calculated on the ESP32 when encoding sensor replies; account for later transport/cache delay. Never subtract an ESP32 timestamp from a Pi clock. A successful read reply can contain invalid measurements or retained numbers: check the quality and age.

### FK, IK and transforms

These are stateless calculations with no initialization, sensor acquisition or motor action:

```cpp
double q[JOINT_COUNT]; // Fill from three individually checked measurements.
double foot_B[3];
int ok = leg_foot_position(&ROBOT_GEOMETRY.leg[LEG_FL], q, foot_B);
// ok == 1: foot BALL CENTRE in B, metres. Failure leaves output unchanged.
```

- `leg_forward_kinematics(..., LegPointsBody *out)` returns `H`, `P`, `K`, `F`: hip-roll origin, hip-pitch origin, knee and ball centre, all in B.
- `leg_inverse_kinematics(geometry, foot_center_body_m, out_joint_angles_rad)` uses the fixed model branch. It does not enforce installed servo limits or send PWM.
- FK returns **1 for success**. IK and transforms return **`KINEMATICS_OK == 0`**. Do not confuse their success conventions.
- Other IK/transform results: `KINEMATICS_INVALID_INPUT`, `KINEMATICS_INVALID_GEOMETRY`, `KINEMATICS_UNREACHABLE`, `KINEMATICS_SINGULAR`, `KINEMATICS_NUMERICAL_ERROR`.
- `body_rotation_matrix(yaw, pitch, roll, R_WB)` builds `R_WB = Rz(yaw) Ry(pitch) Rx(roll)`.
- `point_body_to_world()` and `point_world_to_body()` express the same point: `X_W = b_W + R_WB X_B`. The caller supplies body position; IMU orientation does not measure translation.
- `foot_bottom_to_center_world()` adds the ball radius along world +z. Ordinary frame transforms do not add a radius.

The planner stores foot **bottoms** in its planned world frame W. FK returns ball **centres** in B. Neither planned body travel nor stance/swing flags constitute measured odometry or contact sensing.

## 6. Locomotion commands and operation tracking

Public declarations are in `Locomotion/src/locomotion.h`; records/enums are in `locomotion_types.h`. Initialization and update hooks already belong to the runtime. Team code normally uses the nine operations below.

All command functions take `const RequestContext *r` and return `RequestResult`, except `locomotion_get_status()`, which fills an output record and returns `void`.

```cpp
// Inside an application decision/event, not unconditionally every loop:
RequestContext r = {next_id++, (uint64_t)esp_timer_get_time()};
MotionCommand motion = {0.01, 0.0}; // forward_m_s, yaw_rate_rad_s
RequestResult reply = locomotion_set_motion(&r, &motion);
// Check reply.accepted and reply.code. next_id is the caller's uint32_t counter.
```

Allocate a new ID for each new request; use ESP32 time, not elapsed dt or Pi time. Coordinate IDs if multiple sources are introduced. IDs correlate results; they do not deduplicate repeated requests.

| C operation | Extra input | Behaviour and allowed use |
|---|---|---|
| `locomotion_prepare(&r)` | None | Body supported, feet clear, PWM off. Requires all 12 initial feedback angles fresh, valid and inside usable limits. Holds the measured start, then smoothly reaches configured stance. Ends in `STATE_WAITING_FOR_FLOOR`. |
| `locomotion_confirm_on_floor(&r)` | None | Only after Prepare and operator placement on the flat floor. Records placement; leaves Start off. It does not detect contact. Missing IMU can latch a hold even though placement was recorded. |
| `locomotion_set_posture(&r, &p)` | `PostureCommand {height_m, roll_rad, pitch_rad}` | Before Prepare or grounded with Start off and stopping finished. Height is chassis-origin height. Smooth grounded adjustment; a new valid target can supersede an adjustment. |
| `locomotion_select_gait(&r, GAIT_CRAWL)` | Gait value | Before preparation or grounded with Start off in an allowed standing state. Trot is rejected. |
| `locomotion_set_motion(&r, &m)` | `MotionCommand {forward_m_s, yaw_rate_rad_s}` | Stores the latest complete signed pair. During walking, accepted changes update upcoming steps without replacing an airborne target. Alone it does not grant Start. |
| `locomotion_start(&r)` | None | Requires readiness, completed preparation/floor confirmation, finished posture transition, healthy required inputs/output, and no stopping/blocking fault. Early Start is rejected, not queued. |
| `locomotion_stop(&r)` | None | Floor-confirmed states only. Clears Start, lands, then returns feet to the nominal footprint one at a time; skips feet already close enough. A new Start is required afterward. |
| `locomotion_disable_pwm(&r)` | Explicit operator action | Available in any state. Interrupts operations without first landing. Completes after output shutdown acknowledgement; invalidates preparation/floor confirmation. Support the body first. It disables signals, not the servo power supply. |
| `locomotion_get_status(&s)` | Caller-owned `LocomotionStatus` | Copies status only. In `team_update`, `walking` already points to the supplied status copy. |

**Two stops:** both motion inputs zero means finish landing and hold the reached footprint, with Start still active. A later nonzero command resumes automatically; one received during landing waits for landing to finish. Explicit Stop returns nominal and leaves Start off. Motion requests during/after explicit Stop may be stored, but cannot restart movement. Posture/gait changes require Start off; zero-motion pause alone is insufficient.

**Acceptance, completion and health are separate:**

- `reply.accepted == false`: rejected; previously accepted movement may still continue. Read `code`, `leg`, `joint`, and angle bounds only when `has_angle_details` is true.
- `accepted == true`: accepted or already in the requested condition. Finite movement may still be running.
- Match `walking->command[CMD_PREPARE].latest` or `.last_finished` by command and request ID. `OP_COMPLETED` means the planned operation completed, not proof of physical balance. Other results are `OP_NONE`, `OP_IN_PROGRESS`, `OP_FAILED`, `OP_INTERRUPTED`, `OP_SUPERSEDED`.
- Handle `LOCO_ALREADY_ACTIVE`, `LOCO_ALREADY_STOPPING`, `LOCO_ALREADY_STOPPED`, `LOCO_ALREADY_DISABLED` as repeat-state replies; do not assume they create a new operation with the new request ID.
- `problem[code].active` is current health; `.response` reports continuing, landing-to-hold or holding targets. These are data fields, not functions. `readiness_reason[code]` explains blocked Start. `last_fault` is retained history.

Useful status fields: `state`, `pwm_state`, `prepared`, `floor_confirmed`, `start_active`, `ready_for_start`, `requested_motion`, `applied_motion`. `STATE_STANDING` alone does not imply Start is off. Applied motion is a planned rate, not measured speed.

For each `leg[LEG_FR]`, inspect `valid`, `phase`, `lift_off`, `touchdown`, `transition_count`. Deduplicate repeated observations using `boot_id` and `update_seq`; getters do not clear flags. These transitions describe the plan. A new `boot_id` resets the context for IDs/counters.

## 7. Pi communication and the Python client

The normal path is:

```text
Pi application -> RobotClient method/request -> RobotLink -> UART
 -> communication.cpp (bytes and complete lines)
 -> request_router.cpp (parse once, validate, select module)
 -> internal/locomotion_protocol.cpp or sensor_protocol.cpp
 -> public C API
 -> reply returned through router/transport -> matching Python call returns
```

Movement itself advances in later runtime passes. A handler does not run the walking loop. Local ESP32 modules call the C API directly without JSON.

`RobotClient.connect()` opens the link, reads `system/get_info`, establishes heartbeat and reads status. It never automatically prepares, starts or resumes. Its worker owns UART, maintains heartbeat while the application waits/types, matches reply IDs/modules and caches asynchronous locomotion status. Only one application request may await a reply at a time. Reuse one client instance and serialize requests; do not add another serial reader.

```python
from quadralearn_client import RobotClient

robot = RobotClient('/dev/ttyUSB0')  # Use the actual port; Windows may use COM8.
robot.connect()
reply = robot.get_imu()
if reply['accepted']:
    roll = reply['data']['roll']  # Check quality, finite/non-null value and age.

status, seconds_since_received = robot.latest_status()  # Cached copy; no request.
# robot.get_status() instead requests a current status reply.
```

The application can call `prepare()`, `confirm_on_floor()`, `set_motion(v, yaw_rate)`, `start()`, `stop()`, `disable_pwm()`, `get_feedback()`, `get_imu()`, `get_foot_positions(leg=None, max_age_us=250000)`. Each returns the reply dictionary; check `accepted` and `code`. Do not treat this list as an automatic movement script: follow the operator sequence.

For an accepted finite operation, e.g. Prepare, use `robot.wait_for_completion('prepare', reply['id'])`. It keeps heartbeat running, matches operation records and raises for failure/interruption/supersession. Do not wait on a rejected or `ALREADY_*` reply. A wait timeout does not cancel the operation. Read status before choosing the next action.

`robot.close()` closes the link; it does not Stop or disable PWM. The terminal example’s `quit` path first requests/waits for normal Stop when on the floor. Unexpected disconnect follows firmware link-loss policy. Requests are not retried automatically after timeout/reconnection.

### Wire contract

One JSON object per line, newline terminated. This example is the actual single-line structure:

```json
{"version":1,"type":"request","id":123,"module":"locomotion","command":"set_motion","params":{"forward_m_s":0.01,"yaw_rate_rad_s":0.0}}
```

Exactly these six top-level fields; `params` is an object, `{}` if empty. `id` is an unsigned 32-bit integer; version is 1. Module/command names select the service and operation. Parameter sets are validated; malformed JSON, duplicate keys, wrong formats, unsupported versions and unknown routes are rejected with `COMM_*`. Use finite numbers and documented units. Python adds the envelope, ID and newline.

```json
{"version":1,"type":"reply","id":123,"module":"locomotion","accepted":true,"code":"LOCO_OK"}
```

Replies retain the request ID/module. Sensor reads add `data`; `get_status` adds `status`; `system/get_info` adds `info`; some rejections add `details`. Automatic status uses `type:"status"`, `module:"locomotion"`, `status:{...}` and **no request ID**. `COMM_*` concerns protocol/routing; `LOCO_*` concerns locomotion admission/operation.

Routes already available:

| Module/command | Parameters |
|---|---|
| `locomotion/prepare`, `confirm_on_floor`, `start`, `stop`, `disable_pwm`, `get_status` | `{}` |
| `locomotion/set_motion` | `forward_m_s`, `yaw_rate_rad_s` |
| `locomotion/set_posture` | `height_m`, `roll_rad`, `pitch_rad` |
| `locomotion/select_gait` | `gait: "crawl"` |
| `system/get_info`, `system/heartbeat` | `{}` |
| `feedback/get_snapshot`, `imu/get_snapshot` | `{}` |
| `kinematics/get_foot_positions` | Positive integer `max_age_us`; optional `leg`: `"FL"`, `"FR"`, `"RL"`, `"RR"` |

For feet, check `reply['data']['feet']['FL']['valid']` and `code`, then use `position_m` (`x`, `y`, `z`). Position is a ball centre in B. One accepted request can contain invalid feet.

The link is currently 115200 baud. Request capacity is 1024 bytes including newline; firmware TX storage is 6144 bytes. Keep payloads small and bounded; do not send camera images here. Heartbeat interval is 250 ms, loss timeout 1.5 s, and automatic status period 200 ms. The client learns timing from firmware. Replies take priority over automatic status. Never insert arbitrary debug prints into this JSON stream.

## 8. Settings and motion internals worth knowing

| Authoritative file under `Configuration/src/` | Owns |
|---|---|
| `robot_geometry.h/.cpp` | Body/leg geometry, CAD references, CoM estimate and sensor locations/mounting |
| `servo_configuration.h/.cpp` | Per-servo calibration tables, mapping preparation, clearances and S14 correction |
| `installed_endpoints.h/.cpp` | Captured HOME/OTHER voltages and servo identities |
| `hardware_settings.h/.cpp` | Feedback/PWM pin maps, ADC settings, IMU UART/report settings |
| `locomotion_settings.h/.cpp` | Initial posture, nominal footprint, crawl/support settings, rates, IMU controller settings |
| `communication_settings.h/.cpp` | Controller-link baud and timing |

Do not duplicate robot settings in a new UI/module. The committed baseline has a **150 mm chassis-origin height**, feet 35 mm behind their hip-roll origins and 20 mm outward, support margin 25 mm plus allowance, and foot lift 20 mm. These are current settings, not universal hardware limits. In particular, body-origin height is not hip-roll height.

This reviewed crawl branch **does contain `MOTION_SPEED_MULTIPLIER = 8.0`**. It scales travel/foot/shift speeds and timing in `locomotion_settings_prepare()`. The commanded joint cap is `min(BASE_JOINT_SPEED_DEG_S * multiplier, MAX_JOINT_SPEED_DEG_S)`; currently 240°/s. A command cap is not a measured motor capability. Segment durations, acceleration ramps, reach/limit checks, preview work and physical load can limit achieved speed. Do not import settings assumptions from the deferred trot branch.

Locomotion internals are under `Locomotion/src/internal/`: `standing_posture`, `posture_controller`, `attitude_correction`, `support_shift`, `support_step`, `crawl_plan`, `crawl_controller`. Crawl order is FR → RR → FL → RL. The planner uses estimated CoM and the three supporting feet to select body translation before lifting one foot. It performs bounded sampled lookahead and live target checks. Forward/yaw changes affect upcoming plans; an airborne target remains fixed. No check proves actual contact, friction, structural stiffness or motor torque.

Geometry uses a fixed CAD CoM estimate for the reference pose; total measured mass is currently `NAN`. Camera/Luna locations are CAD reference points, not calibrated optical origins. Luna’s stored point belongs to one pan pose; a moving-sensor transform remains to implement. Chassis bounds are a drawing envelope, not a complete collision model.

Calibration details to preserve:

- HOME/OTHER are installed mechanical reference labels, not necessarily minimum/maximum servo angle or mathematical zero. Mapping derives direction from the calibrated endpoints and CAD references.
- Clearances are separate from captured voltages: 5° at both ends, except hip-roll HOME uses 10°.
- S14 currently uses **0 V feedback offset and +200 µs PWM offset**, applied through the shared configuration/conversion functions. Do not add the pulse offset a second time in a handler or UI.
- The actual calibration table data live in `Configuration/src/servo_configuration.cpp`. `ServoSupport/src/servo_calibration.cpp` implements interpolation/validation; it is not where replacement-motor table data are stored. Some older diagram/header wording is stale.
- Feedback GPIO19/20 are already assigned; do not switch to native USB or reuse pins without checking the hardware map. IMU uses UART2, RX39/TX38, 3 Mbps, reset `-1`, with PS1 high/PS0 low. Its settings are shared with the bench.

## 9. Debugging and recovery

First establish the exact firmware environment, commit/local edits, matching Python version, last accepted request, current status and active problem. Preserve an observation export or small request/reply/status trace before resetting. Avoid a blind rewrite based solely on a symptom.

| Symptom/result | Inspect and respond |
|---|---|
| Request rejected | Inspect `accepted`, `code` and details. Correct inputs/state. Rejection does not necessarily stop previous valid work. |
| Start unavailable | Inspect `ready_for_start` and every readiness reason; complete Prepare/floor confirmation/posture/Stop as required. Do not repeatedly send Start hoping it queues. |
| Reach/limit/rate rejection | Inspect the named joint, mathematical angle/bounds, current posture and trajectory. Compare active settings and flashed environment. Request a feasible target; do not clamp or bypass checks. |
| Stale IMU or lost controller link | Restore healthy streams/heartbeat. Fresh data alone does not resume motion. Use the explicit recovery appropriate to the held state. |
| Held crawl pose | With healthy inputs/output, request Stop to check/attempt landing and nominal return. The recovery path can fail; a raised foot may remain held. Support the body if needed. |
| Standing-only link/IMU hold | A fresh `set_posture` can recover when all feet are planned down, the pose is known, outputs are healthy and no other blocking fault remains. |
| Interrupted supported Prepare | Support the robot, explicitly Disable PWM, then perform a fresh Prepare. Reconnection is not recovery. |
| Output fault or real pose differs from the held model | Inspect the physical state and per-channel output report before further motion. Output acknowledgement is not proof of arrival or torque. |
| UI still shows an old error | Separate retained `last_fault`/UI history from active `problem` slots and readiness. Inspect request/operation IDs. |
| Servo goes limp while UI continues | Separate actual PWM signal, supply voltage/current under load, connector integrity and motor response. Software cannot measure rail voltage/torque here. Current limiting previously caused this symptom; do not assume every recurrence has the same cause. |
| Timing/backlog after adding a module | Check blocking work, service gaps, preview budget, UART backlog and sensor ages. Remove waits from the cooperative loop; do not hide the timing fault by deleting checks. |

After recovery, wait for the matching operation to finish, inspect readiness and then issue a fresh Start if wanted. After an ESP32 reboot, old boot-scoped IDs/counters cannot be reused as completion evidence.

Useful diagnostics: `servo_feedback_get_diagnostics()`, `imu_get_diagnostics()`, `servo_output_get_report()`, `locomotion_get_status()`, and `system/get_info`. The legacy application label `robot_preparation` in `get_info` does not mean walking is absent; inspect `stage`, capabilities and the selected firmware environment.

Do not automatically disable PWM on an ordinary error. Also do not treat a universal 1500 µs pulse as a safe installed neutral for every servo: the installed range and calibration are joint-specific. A real hardware problem may require the operator to support the robot and remove electrical power; a software hold is not a physical guarantee.

## 10. Adding a module without disturbing the existing services

1. **Choose the processor and owner.** Short local sensor/control work fits an ESP32 service. Camera processing, mapping, navigation and a web server may live on the Pi. Keep one owner of movement decisions.
2. **Define the public contract first.** Inputs, units/frame, snapshot fields, validity/freshness, initialization, bounded update and getter. Keep hardware acquisition separate from requests for data.
3. **Create service files**, e.g. `QuadraLearn_ESP32/lib/Luna/src/luna.h/.cpp`, with private helpers in `internal/` only if needed. Add settings under Configuration. These Luna names are an extension example, not existing APIs.
4. **Integrate once.** Initialize the new service once, then advance it in short steps from the agreed application integration point, commonly `team_update()`. Existing services continue to be owned by `robot_runtime`. Consume the supplied sensor/status copies and call locomotion on decisions/events, not every pass. Avoid raw PWM calls from application logic.
5. **Add UART support only if needed.** A module used solely inside ESP32 needs no JSON handler. A camera processed entirely on the Pi needs no ESP32 camera handler merely to exist in the project.
6. **For a new ESP32 read route**, follow `Communication/src/internal/sensor_protocol.h/.cpp`. Validate command/params, call the public cached getter, and create a small `data` payload with explicit units, quality and timestamps/age.
7. **Register production routing once** in `request_router.cpp` before the optional extension fallback. Reuse `protocol_reply_create()` and `retain_reply()`, preserve request ID/module and advertise the route in `system/get_info`. Keep trial-only commands in the application extension; do not hide a production sensor behind a test environment.
8. **Call it with the existing client:** `robot.request('luna', 'get_snapshot')`. No new serial parser is needed. Until implemented, this returns `COMM_UNKNOWN_MODULE`. A named Python wrapper is optional.

The existing sensor adapter returns `NULL` on successful handling and an owned `cJSON *data` through its output argument; errors return a `COMM_*` string. The router attaches that object to the reply, encodes/queues it and frees the reply tree. Follow the actual ownership pattern; do not double-delete an attached object. Return `COMM_UNKNOWN_COMMAND` or `COMM_BAD_PARAMS` for invalid requests, and an encoding/allocation error when needed.

Handlers must not read UART, wait for a fresh measurement, loop until walking completes or advance another module’s controller. Getters copy cached data; updates do acquisition. For unavailable measurements, publish truthful quality and do not invent valid zeros. Existing records can retain an old numeric value marked invalid, so consumers must check quality regardless of number presence.

For a Pi application, import `RobotClient` from `quadralearn_client`, connect once, send requests sequentially and inspect replies/status. Long robot operations are asynchronous even though each Python request waits for its immediate reply. A new server/event loop should account for those blocking Python calls, using an application worker if needed. Do not issue competing concurrent client calls.

Before merging a new service into walking, test its valid/invalid/unavailable-data paths, route errors, ownership, payload bounds and update time. Recheck that runtime, heartbeat and sensor servicing remain responsive.

Check GPIO, UART and PWM peripheral ownership before adding hardware. In particular, a Luna pan-servo driver must not reinitialize a timer already driving the legs. All six MCPWM timers in the current leg driver are owned; select a separate suitable resource and unassigned pin as part of the new module’s design.

## 11. Setup, example and optional repair tools

From a repository checkout, use VS Code/PlatformIO for `QuadraLearn_ESP32`. Select **environment `robot` explicitly**. The configured default is `feedback_capture`, which generates no PWM and cannot walk. `esp32-s3-devkitc-1` is an alias for the normal robot application; `crawl_test` adds the finite-attempt test adapter.

```sh
git clone https://github.com/LucasSlepetys/QuadraLearn_Project.git
cd QuadraLearn_Project
```

Windows PowerShell, from the repository root:

```powershell
py -3 -m venv .venv
./.venv/Scripts/python.exe -m pip install -r raspberry_pi/requirements.txt
# In a PlatformIO terminal, when an upload is intended:
pio run -d QuadraLearn_ESP32 -e robot -t upload
./.venv/Scripts/python.exe raspberry_pi/terminal_example.py COM8
```

Pi/Linux equivalent, using the actual serial device:

```sh
python3 -m venv .venv
.venv/bin/python -m pip install -r raspberry_pi/requirements.txt
.venv/bin/python raspberry_pi/terminal_example.py /dev/ttyUSB0
```

Current Python dependency is `pyserial==3.5`. The exercised connection is the board’s USB-to-UART bridge. Pi USB serial uses the same protocol; direct GPIO UART wiring/pin selection and Pi serial configuration remain a separate integration task. Only one UI/client/Serial Monitor may own the port. No Conda environment is required.

First example session: read `status`, `imu`, `feedback`, `feet`; support the body and send `prepare`; wait for `STATE_WAITING_FOR_FLOOR`; physically place it on the flat floor; send `floor`; inspect readiness; send `motion 0.01 0` and `start`. Change motion while walking if desired. `zero` pauses at reached contacts; `stop` returns nominal; `quit` performs the example’s orderly exit. These are terminal commands, not ESP32 function names.

For a repaired/reinstalled leg, follow tab 04. A replacement servo first needs its own calibration table, then installed HOME/OTHER capture. Export the captured endpoint table before reset; RAM capture/JSON backup is not automatic installation into firmware. Preserve unchanged joints, update `installed_endpoints.cpp`, rebuild and verify with the leg viewer before normal movement.

```powershell
./.venv/Scripts/python.exe -m pip install -r pc_tools/bench_ui/requirements_visualization.txt
# Upload leg_visualization for this UI:
./.venv/Scripts/python.exe pc_tools/bench_ui/leg_visualization_ui.py
# Upload feedback_capture for this UI:
./.venv/Scripts/python.exe pc_tools/bench_ui/feedback_capture_ui.py
```

Both named repair/visualization environments produce no PWM. Other benches, such as `servo_test`, deliberately can generate PWM. Upload `robot` again before returning to the production terminal client. Do not change calibration/bench UI behaviour as a side effect of a new feature.

## 12. Verification and source map for future work

For a documentation-only change, check names/paths and leave firmware untouched. For code changes, choose checks relevant to the affected module, then build the normal robot environment. Existing host checks live under `QuadraLearn_ESP32/test/ai_validation/`; these are optional AI validation tools, not application code.

Examples from the repository root:

```powershell
pio run -d QuadraLearn_ESP32 -e robot
python raspberry_pi/tests/ai_validation/ai_test_client.py
powershell -File QuadraLearn_ESP32/test/ai_validation/ai_test_preparation.ps1
powershell -File QuadraLearn_ESP32/test/ai_validation/ai_test_crawl.ps1
```

The Python test uses a mock serial port. C++ PowerShell scripts are host/mock tests and expect a Windows C++ compiler plus local cJSON/framework files; inspect their parameters/dependencies on a new machine. Other targeted runners cover Feedback, IMU, mapping, Kinematics and ServoOutput. A successful build/test does not authorize or certify physical operation. Upload and staged robot tests are separate actions requiring the physical setup and operator.

When diagnosing a behaviour, start at the corresponding source:

| Question | Read first |
|---|---|
| What gets called every loop? | `src/robot/main.cpp`, `robot_runtime.cpp`, `team.cpp` |
| What commands/records can a teammate use? | `Locomotion/src/locomotion.h`, `locomotion_types.h`; public module headers |
| Why was a command rejected or a hold latched? | `Locomotion/src/locomotion.cpp`, active status and matching request/operation |
| How are crawl targets, support and return generated? | `Locomotion/src/internal/crawl_controller.cpp`, `crawl_plan.cpp`, `support_shift.cpp`, `support_step.cpp` |
| How do measured angles become pulses or FK points? | Configuration, ServoSupport, ServoOutput and Kinematics; preserve their separate responsibilities |
| How does a Pi request reach a C function? | `Communication/src/request_router.cpp`, `internal/locomotion_protocol.cpp`, `internal/sensor_protocol.cpp`, `protocol_reply.cpp` |
| Why did the Python call wait, timeout or return this payload? | `raspberry_pi/quadralearn_client/robot_client.py`, `robot_link.py`, `terminal_example.py` |

For every future change, report the changed behaviour, files touched, checks performed and any remaining physical verification. Keep this handover and the relevant diagram pages synchronized with actual approved behaviour; do not rewrite unrelated pages or revive superseded experiments.
