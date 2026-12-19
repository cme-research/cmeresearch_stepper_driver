# cmeresearch_stepper_driver

ROS 2 (Jazzy) driver for the [TinkerForge Silent Stepper Bricklet 2.0](https://www.tinkerforge.com/en/doc/Hardware/Bricklets/Silent_Stepper_V2.html).
One `stepper_driver_node` runs per motor; it talks to `brickd` over TCP. Two modes
(`control_mode`):

- **`velocity`** (default) — wheels under `cmexa_base`: continuous-drive velocity
  control with the bricklet's own acceleration / deceleration ramps.
- **`position`** — stand-alone actuators (lift, turntable, flap, ...): moves by / to
  a number of microsteps via the `move_steps` action, see
  [Position mode](#position-mode-stand-alone-actuators).

```
twist_mux ─▶ mecanum controller ─▶ cmexa_base (ros2_control)
                                       │ TinkerStepperCommand  ▲ TinkerStepperFeedback
                                       ▼ (wheel rad/s)         │ (signed microsteps/s)
                              stepper_driver_node ×4 ──TCP──▶ brickd ──▶ bricklet ×4
```

## Interfaces

| Name | Type | Description |
|------|------|-------------|
| `drive_input` (sub, velocity mode) | `cmeresearch_msgs/TinkerStepperCommand` | Wheel velocity `velocity` [rad/s] |
| `move_steps` (action, position mode) | `cmeresearch_msgs/action/MoveSteps` | Move by / to microsteps |
| `zero_position` (service, position mode) | `std_srvs/srv/Trigger` | Define the current position as 0 |
| `robot_state_topic` (sub, default `/robot_state`) | `cmeresearch_msgs/RobotState` | Software e-stop and heartbeat, see [Software e-stop](#software-e-stop-velocity-mode) |
| `drive_output` (pub, `feedback_rate`, 50 Hz) | `cmeresearch_msgs/TinkerStepperFeedback` | See below |
| `state` (pub, latched, on change) | `std_msgs/String` | See [Driver states](#driver-states) |

Feedback fields:

- `wheel_velocity` — **signed wheel angular velocity in rad/s** (REP 103), in the
  command direction convention (`mirror_direction` already undone). Use this one:
  `wheel_velocity = current_velocity × 2π / (steps_per_revolution × step_resolution × gear_ratio)`.
- `current_velocity` — the same as **signed microsteps/s on the motor shaft**, for
  diagnostics, also in the command direction convention. The bricklet only
  reports a magnitude; the sign is taken from the direction the step counter
  moves, so it stays correct while the motor decelerates through a reversal.
  Both are **0 whenever the data is not live** (not connected, bricklet not
  configured, or no data for `feedback_timeout`), so odometry never integrates
  a frozen value.
- `current_position`, `remaining_steps` — raw bricklet step counters (motor frame, not mirrored).
  In `hw_simulation` the position is integrated from the commanded velocity.
- `input_voltage` [mV], `current_consumption` [mA].
- `header.frame_id` — `wheel_name`.

## Driver states

`state` is latched and published whenever it changes:

| State | Meaning |
|-------|---------|
| `connecting` | brickd not reached yet, or the bricklet at `brick_position` not configured yet. Retried every `connect_retry_ms`. |
| `initialized` | Bricklet configured and streaming data — ready to drive. |
| `low_voltage` | Supply below `under_voltage_mv`. The node only reports it; `cmeresearch_robot_state` triggers the emergency stop. |
| `idle` | Ready again after a low-voltage phase (the driver stage is re-armed on the next command). |
| `disconnected` | Was ready, but brickd/bricklet is gone or no data for `feedback_timeout`. Reconnects automatically; then back to `initialized`. `cmeresearch_robot_state` triggers an emergency stop; after a reset it waits until the driver is `initialized` again. |
| `error` | Invalid parameters (node exits) or the bricklet rejected the configuration (retried after the next reconnect / bricklet reset). |

`cmeresearch_robot_state` treats `initialized` and `idle` as ready, so the robot
only leaves its initialising state once all four bricklets are actually configured.

## Parameters

All parameters are read once at start-up and are **read-only** — `ros2 param set`
is rejected; change them in the launch / parameter file and restart the node.
Values are validated against the bricklet API ranges; invalid values put the
node into `error` and make it exit instead of being truncated silently.

| Parameter | Default | Description |
|-----------|---------|-------------|
| `bricklet_host` / `bricklet_port` | `localhost` / `4223` | brickd address |
| `brick_position` | `a` | Bricklet port letter on the brick (`a`–`h`, case-insensitive) |
| `step_resolution` | `8` | Microsteps per full step: 1, 2, 4, …, 256 |
| `interpolation` | `true` | 256-microstep interpolation |
| `steps_per_revolution` | `200` | Full steps per motor revolution |
| `gear_ratio` | `1.0` | Motor revolutions per wheel revolution (> 0) |
| `mirror_direction` | `false` | Invert for motors mounted the other way round |
| `max_step_vel` | `1000` | Velocity cap [microsteps/s], 1–65535 |
| `acceleration` / `deceleration` | `1000` | Ramps [steps/s²], 0–65535 |
| `wheel_name` | `wheel` | Used in logs and as feedback `frame_id` |
| `hw_simulation` | `false` | No hardware: feedback echoes the commanded velocity / simulates moves |
| `control_mode` | `velocity` | `velocity` (wheels, `drive_input`) or `position` (actuators, `move_steps`) |
| `command_timeout` | `0.5` | Velocity mode: stop the wheel if no command arrives for this long [s]; `0` disables |
| `robot_state_topic` | `/robot_state` | `RobotState` topic. Velocity mode: full brake and ignore commands during `emergency_stop` or heartbeat loss; position mode: abort moves while `emergency_stop`. Empty disables both |
| `state_timeout` | `1.0` | Velocity mode: full brake and ignore commands if no robot state arrives for this long [s]; counted from node start until the first message; `0` disables the heartbeat check (e-stop still works) |
| `feedback_rate` | `50.0` | `drive_output` publish rate [Hz], > 0 |
| `feedback_timeout` | `0.5` | Bricklet data older than this counts as lost [s] (data arrives every 100 ms) |
| `connect_retry_ms` | `1000` | Wait between attempts to reach brickd [ms] |
| `standstill_current`, `motor_run_current` | `200`, `800` | [mA]; `standstill_current` ≤ `motor_run_current` |
| `standstill_delay_time`, `power_down_time` | `300`, `5000` | [ms] |
| `stealth_threshold`, `coolstep_threshold`, `classic_threshold` | `400`, `500`, `600` | Chopper thresholds; should satisfy stealth < coolstep < classic (warning otherwise) |
| `high_velocity_chopper_mode` | `false` | |
| `freewheel_mode` | `0` | Standstill behaviour when `standstill_current` is 0: 0 normal, 1 freewheel, 2/3 coil short LS/HS |
| `under_voltage_mv` | `17000` | Supply level that triggers `low_voltage` |
| `under_voltage_hysteresis_mv` | `500` | `low_voltage` clears at threshold + hysteresis |

`config/cmexaiii.yaml` contains the full CMEXAIII configuration as a parameter file,
`config/actuator_example.yaml` an actuator in position mode.

### Must match `cmexa_base`

`cmexa_base` reads the feedback as `wheel_velocity` (rad/s, computed here), so
odometry uses this driver's geometry. It still normalises wheel commands with
its own copy of the drive geometry (ros2_control hardware parameters in
`cmeresearch_description`, e.g. `urdf/cmexaiii/robot_properties.urdf.xacro`).
Keep the values identical on both sides, otherwise the normalisation limit
does not match the real `max_step_vel` and fast combined motions are clipped
by the driver instead of scaled by `cmexa_base`:

| Stepper driver parameter | `cmexa_base` hardware parameter |
|--------------------------|---------------------------------|
| `steps_per_revolution` | `steps_per_revolution` |
| `step_resolution` | `step_resolution` |
| `gear_ratio` | `gear_ratio` |
| `max_step_vel` | `max_step_vel` (optional, enables wheel-speed normalisation) |

`cmeresearch_bringup`'s tests check that all wheels of one robot use the same
values; the cross-repo match is not checked automatically yet.

## Software e-stop (velocity mode)

> **This is a software stop.** It supplements a hardware emergency stop and is
> **not a safety function** in the sense of EN ISO 13849. It depends on ROS,
> brickd, the network and this node working; a hardware e-stop must cut the
> motor power independently of it.

The node subscribes `robot_state_topic` (`cmeresearch_msgs/RobotState`, reliable +
transient-local, depth 1; `sm_robot` publishes it as a 200 ms heartbeat). The
velocity path is blocked while either

- the latest robot state is `emergency_stop`, or
- no robot state was **received** for `state_timeout` (heartbeat loss; receive
  time on the steady clock, not `header.stamp`). Until the first message arrives,
  the timeout counts from node start, so a driver started without any state
  machine stops after `state_timeout` too.

On entering this condition the wheel stops **immediately with the bricklet's
active full brake** (`silent_stepper_v2_full_brake`, no deceleration ramp; can be
violent at speed) and the velocity setpoint is set to 0. Every `drive_input`
command is ignored until the condition clears; then the wheel stays still until
the next command arrives. In `hw_simulation` the simulated velocity drops to 0
the same way. Each transition is logged once: WARN on enter, INFO on leave.

With `state_timeout: 0` only `emergency_stop` brakes; with an empty
`robot_state_topic` the whole gate is off (e.g. bench tests without `sm_robot`).
In position mode the heartbeat is not used; `emergency_stop` aborts and refuses
moves (ramped stop, see below).

## Position mode (stand-alone actuators)

With `control_mode: position` the node drives an actuator to positions instead of
taking a velocity stream. There is no `drive_input` subscription and no command
watchdog — a move runs to its end on the bricklet (ramps from `acceleration` /
`deceleration`) unless it is canceled or aborted.

```bash
# define the current position as 0 (e.g. at the home / end stop)
ros2 service call /actuators/zero_position std_srvs/srv/Trigger
# absolute: to 16000 microsteps (= 10 motor revolutions at 200 x 8), max 3000 microsteps/s
ros2 action send_goal --feedback /actuators/move_steps cmeresearch_msgs/action/MoveSteps \
  "{mode: 1, steps: 16000, max_velocity: 3000}"
# relative: 800 microsteps back
ros2 action send_goal /actuators/move_steps cmeresearch_msgs/action/MoveSteps "{mode: 0, steps: -800}"
```

| Goal field | Meaning |
|------------|---------|
| `mode` | `RELATIVE` (0): move by `steps`; `ABSOLUTE` (1): move to position `steps` |
| `steps` | Microsteps on the motor shaft, actuator direction (`mirror_direction` applied). One motor revolution = `steps_per_revolution × step_resolution` |
| `max_velocity` | Microsteps/s for this move; `0` = `max_step_vel`, larger values are capped at `max_step_vel` |

Result: `success`, `final_position`, `message`. Feedback (20 Hz): `current_position`,
`remaining_steps` (signed, target − position), `current_velocity`.

Rules:

- **One move at a time:** a new goal is rejected while a move runs (cancel first).
- **Absolute moves need a reference:** call `zero_position` first. The reference is
  cleared whenever the bricklet is (re)configured, because a bricklet reset restarts
  its step counter at 0.
- **Aborted** (result `success: false`, reason in `message`) when the robot is in
  `emergency_stop` (also refused while it lasts), the driver is not ready / gets
  `disconnected`, the bricklet is reconfigured, or the supply voltage is low.
- **Cancel** ramps the motor down with the configured deceleration.
- The `drive_output` topic keeps reporting the raw motor-frame step counter; the
  action reports positions in the actuator frame.
- With `hw_simulation: true` moves are simulated at the requested velocity.

## Usage on the robots

The robot launch files in `cmeresearch_bringup` (e.g. `cmexaiii_hardware.launch.py`)
start one node per wheel, with one bricklet port per wheel and these remappings:

```python
Node(
    package='cmeresearch_stepper_driver',
    executable='stepper_driver_node',
    name='stepper_driver_left_stepper',
    remappings=[
        ('drive_input', '/cmexaiii/front_left/cmd_vel'),
        ('drive_output', '/cmexaiii/front_left/feedback'),
        ('state', '/cmexaiii/front_left/state')],
    parameters=[{'brick_position': 'a', 'wheel_name': 'front_left_wheel', ...}],
)
```

`brickd` must be reachable at `bricklet_host:bricklet_port`. On the Raspberry Pi it
runs in its own privileged container (`cmexa_brickd`, deployed by `cmexa_install`).
The node does not need brickd to be up first: it stays in `connecting` and retries.
For a single-wheel example see `launch/tinkerforge_drivers.launch.py`.

## Runtime behaviour

- **Connection:** attempts to reach brickd repeat every `connect_retry_ms` until it
  answers; afterwards the TinkerForge bindings reconnect automatically. A lost
  connection is detected (`disconnected`), and after every reconnect or bricklet
  reset the bricklet is fully re-configured.
- **Configuration** is sent with acknowledgement; a rejected value is logged and
  reported as `error`.
- **Software e-stop / heartbeat:** see [Software e-stop](#software-e-stop-velocity-mode).
- **Command watchdog:** the bricklet keeps driving at the last commanded speed
  (continuous-drive mode). If no command arrives for `command_timeout`, the node
  commands standstill and logs a warning. Commands normally arrive at the
  controller rate, so this only triggers when the controller stopped.
- **Feedback timeout:** without bricklet data for `feedback_timeout` the feedback
  velocity is 0 and the state `disconnected`.
- On (re)configuration the velocity setpoint is 0; the first non-zero command
  cycles the driver stage off/on and starts driving.
- After the supply recovers from under-voltage, the driver stage is re-armed on
  the next drive command and `idle` is published.
- A zero command ramps down without issuing a direction change; non-finite
  commands are ignored.
- On shutdown the motor is stopped and the driver stage disabled.

## Troubleshooting

| Symptom | Cause |
|---------|-------|
| `brickd at …:4223 not reachable (error -4), retrying …`, state `connecting` | brickd not running (yet) or wrong `bricklet_host` / `bricklet_port` |
| `invalid parameter: …`, state `error`, node exits 1 | Invalid value in the launch / parameter file |
| State stays `connecting`, no `Found SilentStepper V2 … at port x` log | No Silent Stepper 2.0 at that `brick_position` |
| `rejected the configuration (error …)`, state `error` | The bricklet refused a value (e.g. current above its limit) |
| `No velocity command for 0.50 s, stopping the wheel` | The controller (`cmexa_base` / `ros2_control_node`) stopped sending |
| `No robot state for 1.00 s: full brake, ignoring velocity commands` | `sm_robot` (`cmeresearch_robot_state`) not running / not reachable, or wrong `robot_state_topic`. Set `state_timeout: 0` for bench tests without it |
| `Emergency stop: full brake, ignoring velocity commands` | The robot is in `emergency_stop`; reset it (webapp or joystick) |
| State `disconnected` | brickd restarted / USB lost / bricklet unplugged; reconnects automatically |
| Wheel turns the wrong way | Flip `mirror_direction` for that wheel |
| Odometry too fast / slow | `steps_per_revolution`, `step_resolution` or `gear_ratio` of this driver do not match the real drive |
| `state` = `low_voltage` | Supply below `under_voltage_mv` |

## Code layout

| Path | Contents |
|------|----------|
| `src/stepper_driver_ros_wrapper.cpp` | ROS node: parameters, topics, states, command watchdog, `move_steps` action / `zero_position`, mirroring / gear ratio, `hw_simulation` |
| `src/tinkerforge_bricklet_stepper_driver.cpp` | `StepperDriver`: connection retries, enumeration, configuration, feedback / staleness, velocity and position commands — no ROS, no TinkerForge |
| `src/tinkerforge_io.cpp` | `BrickletIo` implementation on the TinkerForge bindings |
| `include/cmeresearch_stepper_driver/bricklet_io.hpp` | `BrickletIo` interface (seam used by the tests) |
| `include/cmeresearch_stepper_driver/stepper_config.hpp` | `StepperConfig`, `StepperFeedback`, parameter validation |
| `include/cmeresearch_stepper_driver/stop_gate.hpp` | `StopGate`: pure e-stop / heartbeat decision for the velocity path |
| `include/cmeresearch_stepper_driver/stepper_math.hpp` | Pure helpers (unit conversion, step-resolution register, direction, under-voltage hysteresis, command watchdog) |
| `src/tinkerforge/`, `include/tinkerforge/` | Vendored TinkerForge C bindings (`ip_connection`, `bricklet_silent_stepper_v2`; CC0, see `tfextern/license.txt`) |
| `config/cmexaiii.yaml` | Example parameter file (CMEXAIII) |
| `config/actuator_example.yaml` | Example actuator in position mode |
| `test/` | Unit and launch tests (below) |

## Build & test

```bash
colcon build --packages-select cmeresearch_stepper_driver
colcon test --packages-select cmeresearch_stepper_driver && colcon test-result --verbose
ros2 launch cmeresearch_stepper_driver tinkerforge_drivers.launch.py   # single-wheel example
```

Tests (no hardware needed):

- `test/test_stepper_math.cpp` (gtest) — step-resolution mapping, rad/s → microsteps/s
  conversion and clamping, direction from step-counter deltas, under-voltage
  hysteresis, command watchdog.
- `test/test_stop_gate.cpp` (gtest) — `StopGate`: e-stop blocks, leaving it allows
  again, heartbeat timeout blocks, timeout 0 disables, timeout counted from start
  until the first message.
- `test/test_stepper_driver.cpp` (gtest) — `StepperDriver` against a fake
  `BrickletIo`: parameter validation, connection retries, only the bricklet at
  `brick_position` is configured, rejected configuration → `error`, stale data and
  brickd disconnects report velocity 0, reconfiguration after reconnect, command
  path, full brake, under-voltage re-arm, shutdown; position moves (relative / absolute,
  reference, velocity cap, cancel, abort on disconnect / reconfiguration).
- `test/test_node_simulation.launch.py` (launch_testing) — runs the node with
  `hw_simulation`, mirroring and gear ratio 2: command → signed feedback, clamping,
  zero and NaN commands, command watchdog (stop after 0.5 s), integrated position,
  50 Hz feedback,
  read-only parameters, latched `initialized` state, and an invalid
  `step_resolution` making the node exit with code 1.
- `test/test_stop_gate.launch.py` (launch_testing) — velocity mode in `hw_simulation`:
  `emergency_stop` stops the wheel at once and blocks commands until it clears,
  heartbeat loss stops it after `state_timeout` despite commands, a node without
  any robot state stops after the timeout since start.
- `test/test_position_action.launch.py` (launch_testing) — position mode in
  `hw_simulation` through a real action client: relative move with feedback,
  absolute move only after `zero_position`, second goal rejected, cancel,
  emergency stop aborts and blocks moves until the robot state clears.

CI (`.github/workflows/build.yml`, `ros-tooling/action-ros-ci`) builds the package with
`cmeresearch_msgs` from `.ci.repos` (its `jazzy_dev` branch) and runs these tests on
every push and PR to `jazzy` / `jazzy_dev`. ament linters are excluded
(`ctest -LE linter`, `pytest -m "not linter"`), matching the other cme-research ROS
repos. The `cmexa_install` PR pipeline also runs them against the pinned workspace.

The real TinkerForge path (bricklet configuration, reconnects, under-voltage
recovery on real hardware) is not covered by CI — verify on a robot after driver
changes. See `CHANGELOG.rst` for the history.
