# opennav_following for ROS 2 Jazzy

`opennav_following` makes a ROS 2 robot follow a moving object, such as a person, a cart or another robot, while keeping a set distance from it. It is a backport of Nav2's following server, which exists upstream only on Nav2's development branch and never shipped for Jazzy. This version is rewritten to build and run on a stock ROS 2 Jazzy install. The README covers how the server works, how to build and run it, every parameter it reads, and exactly what differs from upstream.

## Contents

- [Overview](#overview)
- [How it works](#how-it-works)
- [Why a Jazzy backport](#why-a-jazzy-backport)
  - [Upstream origin](#upstream-origin)
  - [What changed](#what-changed)
  - [Search-rotation control law](#search-rotation-control-law)
  - [License and attribution](#license-and-attribution)
- [Building from source](#building-from-source)
  - [Prerequisites](#prerequisites)
  - [Build steps](#build-steps)
  - [Why there is no apt package](#why-there-is-no-apt-package)
- [Running the server](#running-the-server)
- [Interface](#interface)
  - [FollowObject action](#followobject-action)
  - [Topics](#topics)
- [Parameters](#parameters)
- [Testing](#testing)
- [Known limitations](#known-limitations)
- [Contributing](#contributing)

## Overview

The package provides one lifecycle node, `following_server`, which serves a `follow_object` action. A client sends a goal that says what to follow: either a topic where a detector publishes the object's pose as `geometry_msgs/PoseStamped`, or a TF frame attached to the object. The server drives the robot to a point `desired_distance` meters short of the object, stops there, and starts again whenever the object moves away.

Two pieces come unchanged from the `opennav_docking` package that Jazzy already ships. The approach uses the Docking Framework's control law, `opennav_docking::Controller`, and the detected pose is smoothed by `opennav_docking::PoseFilter`. The action type itself, `opennav_following/action/FollowObject`, is defined in this package, because Jazzy's `nav2_msgs` doesn't have it.

## How it works

Each goal runs the loop below until it succeeds, fails, or is cancelled.

```mermaid
flowchart TD
    A[Goal accepted] --> B{max_duration exceeded?}
    B -- Yes --> S[Succeed]
    B -- No --> C["Approach phase:<br/>track object, drive to target"]
    C -- target reached --> D[Stop and hold position]
    D --> E{static_object_timeout<br/>elapsed?}
    E -- Yes --> S
    E -- No --> B
    C -- detection or control failed --> F{Retries left?}
    F -- No --> X[Abort with error code]
    F -- Yes --> G{search_by_rotating?}
    G -- No --> B
    G -- Yes --> H[Rotate in place to search]
    H -- object found --> B
    H -- not found or timed out --> X
```

Start at the top and follow the arrows: every pass first checks `max_duration`, then runs an approach phase, and the result of that phase decides where the loop goes next. The "target reached" branch is normal following. The "detection or control failed" branch is what happens when the object is lost.

The approach phase is itself a loop that runs at `controller_frequency` (50 Hz by default). On each cycle it:

1. Reads the object pose, from the goal's topic or from TF, and passes it through the pose filter. When following a topic with `skip_orientation: true` (the default), the detected orientation is replaced by the direction from the robot to the object, because detector orientations are often noisy and make the control law oscillate.
2. Computes the target pose, `desired_distance` meters in front of the object, and checks whether the robot is within `linear_tolerance` and `angular_tolerance` of it. If so, the phase ends with "target reached".
3. Otherwise, hands the target to `Controller::computeVelocityCommand()` and publishes the result on `cmd_vel`. The controller actually aims at a point only `desired_distance - 0.25` m from the object; the 0.25 m offset is fixed in `approachObject()`. The control law gets jittery at the very end of its path, and this offset lets the robot reach the stopping tolerance before that happens.

A failed detection or a failed control step counts as one retry. With `max_retries: 3`, the fourth failure aborts the goal. Between retries the server either rotates in place to look for the object (`search_by_rotating: true`) or just tries to detect it again on the next cycle. If the search rotation sweeps both sides without seeing the object, or runs past `rotate_to_object_timeout`, the goal aborts with `FAILED_TO_CONTROL`. Cancelling a goal stops the robot and ends the goal at any point. Sending a new goal while one is running aborts both, as described in [Known limitations](#known-limitations).

## Why a Jazzy backport

### Upstream origin

`opennav_following` and the `FollowObject` action were written by Open Navigation LLC and Alberto J. Tudela Roldán. They live on the [`main`](https://github.com/ros-navigation/navigation2/tree/main/nav2_following) branch of `ros-navigation/navigation2` and are built on the `nav2_ros_common` abstraction (`nav2::LifecycleNode`, `nav2::SimpleActionServer` and so on), which was introduced after the Jazzy release branch was cut. So `opennav_following` never shipped for Jazzy, neither via `apt` nor in the `jazzy` branch source, and the `FollowObject` action doesn't exist in Jazzy's `nav2_msgs`.

This repository is an independent backport of that package. It keeps the same action fields and behavior but is rewritten against the `nav2_util`-based API that Jazzy's `nav2_util` and `opennav_docking` actually expose, and it is packaged to install standalone on Jazzy. It is not affiliated with or endorsed by Open Navigation LLC or `ros-navigation`, and it is not part of the official Jazzy release of `navigation2`. If upstream ever ships `opennav_following` for your ROS distro, use that version instead; this package exists to cover Jazzy in the meantime.

### What changed

| Area | Upstream (`main` branch) | This Jazzy port |
| --- | --- | --- |
| Node base class | `nav2::LifecycleNode` (`nav2_ros_common`) | `nav2_util::LifecycleNode` |
| Action server | `nav2::SimpleActionServer<T>` (`SharedPtr`) | `nav2_util::SimpleActionServer<T>` (`unique_ptr`) |
| Parameters | `nav2_util::ParameterHandler<T>` template plus a separate `ParameterHandler` class | Declared inline in `on_configure`, stored in plain member fields, with one `dynamicParametersCallback` (the same pattern `opennav_docking::DockingServer` used before `nav2_ros_common`) |
| Publishers and subscriptions | `nav2::Publisher`, `nav2::Subscription`, `nav2::qos::StandardTopicQoS` | `rclcpp_lifecycle::LifecyclePublisher`, `rclcpp::Subscription`, plain `rclcpp::QoS` |
| Action package | `nav2_msgs` ships `FollowObject.action` | This package ships its own [action/FollowObject.action](action/FollowObject.action) and generates `opennav_following::action::FollowObject`. Jazzy's `nav2_msgs` doesn't have this action, and this repository can't publish a modified `nav2_msgs` under the same name |
| Search-rotation control | `opennav_docking::Controller::computeRotateToHeadingCommand()` | Not available in Jazzy's `opennav_docking::Controller`, since it was added upstream after Jazzy. Replaced with a small acceleration-limited P controller inside [src/following_server.cpp](src/following_server.cpp), described in the next section |

### Search-rotation control law

When `search_by_rotating` is `true` and the object is lost, the server rotates in place to find it again. Upstream does this with `opennav_docking::Controller::computeRotateToHeadingCommand()`, a bang-bang, acceleration-limited controller with a Torricelli-style slow-down curve. That method was added to `opennav_docking::Controller` together with two new parameters (`controller.rotate_to_heading_angular_vel` and `controller.rotate_to_heading_max_angular_accel`), and it does not exist in Jazzy's `opennav_docking`. This was checked against both the `ros-jazzy-opennav-docking` 1.3.12 binary package and the 1.3.12 source tree. The port deliberately doesn't patch or rebuild `opennav_docking`, because it is a shared dependency already used in production by the docking station.

Instead, `FollowingServer::rotateToObject()` computes its own acceleration-limited proportional command on every cycle:

```text
desired = clamp(2.0 * angular_error, -rotate_angular_velocity, rotate_angular_velocity)
command = current + clamp(desired - current, -max_step, max_step)
max_step = rotate_angular_acceleration * dt,   dt = 1 / controller_frequency
```

Here `angular_error` is the remaining angle to the current search heading, and `current` is the robot's angular speed as averaged by `nav2_util::OdomSmoother` from `odom_topic`. Two parameters exist only in this port: `rotate_angular_velocity` (default `0.5` rad/s) and `rotate_angular_acceleration` (default `1.0` rad/s²). The search sweeps to `search_angle` on one side of the starting heading, then to the same angle on the other side. Since `search_by_rotating` defaults to `false`, none of this runs unless you turn it on.

### License and attribution

This package is a derivative work of `nav2_following/opennav_following` from [`ros-navigation/navigation2`](https://github.com/ros-navigation/navigation2) (`main` branch), Copyright (c) 2024 Open Navigation LLC and Alberto J. Tudela Roldán, licensed under [Apache-2.0](LICENSE). The original copyright notices are preserved at the top of every source file carried over from upstream. As the license requires, files changed for this port carry an extra note saying so. The [What changed](#what-changed) table lists exactly what was changed.

## Building from source

### Prerequisites

- Ubuntu 24.04 with ROS 2 Jazzy installed from the official `apt` packages.
- `colcon` and `rosdep`, with `sudo rosdep init` already run once on the machine.
- `git`.

No patched `nav2_msgs` and no overlay workspace are needed: the package builds against an unmodified Jazzy install.

### Build steps

```bash
source /opt/ros/jazzy/setup.bash
sudo apt install ros-jazzy-opennav-docking ros-jazzy-opennav-docking-core
mkdir -p ~/opennav_following_ws/src
cd ~/opennav_following_ws/src
git clone https://github.com/marcospontoexe/opennav_following.git
cd ..
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select opennav_following
source install/setup.bash
```

The first `apt install` brings in the two docking packages this one builds against. `rosdep install` then fills in any remaining dependency listed in [package.xml](package.xml). The build should end with `Summary: 1 package finished`.

To confirm the action type was generated, run:

```bash
ros2 interface show opennav_following/action/FollowObject
```

It should print the goal, result and feedback fields listed under [FollowObject action](#followobject-action).

### Why there is no apt package

This package is not distributed via `apt` or the official ROS package index, and there is no plan to submit it there. A release was attempted through the normal `rosdistro` process, but the Nav2 project maintainer closed the pull request. The reason given was that `opennav_*`-prefixed packages belong to the Nav2 project's own namespace, and independent releases under that prefix should be coordinated with the Nav2 team first ([ros/rosdistro#52776](https://github.com/ros/rosdistro/pull/52776)). Build it from source as shown above.

<!-- TODO: the commands in "Running the server" were written from the source code and have not been run end to end on a Jazzy machine yet. Run them once and delete this comment. -->

## Running the server

The server needs the same things any Nav2 controller needs from the robot: a TF tree from `fixed_frame` (default `odom`) to `base_frame` (default `base_link`), odometry on `odom_topic`, and something that consumes `cmd_vel`. It also needs a source for the object's position: a detector that publishes `geometry_msgs/PoseStamped` with current timestamps, or a TF frame that moves with the object.

1. Create a parameter file, for example `~/follow_params.yaml`. Adjust the frame and topic names to match your robot; the full list is under [Parameters](#parameters).

   ```yaml
   following_server:
     ros__parameters:
       base_frame: base_link
       fixed_frame: odom
       odom_topic: odom
       desired_distance: 1.0
       search_by_rotating: true
   ```

2. Start the node in one terminal (after `source ~/opennav_following_ws/install/setup.bash`):

   ```bash
   ros2 run opennav_following opennav_following_node --ros-args --params-file ~/follow_params.yaml
   ```

   The log shows `Creating following_server`. The node starts unconfigured, like every Nav2 lifecycle node.

3. Configure and activate it from a second terminal:

   ```bash
   ros2 lifecycle set /following_server configure
   ros2 lifecycle set /following_server activate
   ```

   Each command prints `Transitioning successful`, and the server logs `Configuring following_server` and then `Activating following_server`. In a full Nav2 bringup, add `following_server` to your lifecycle manager's `node_names` list instead of running these by hand.

4. Check that the action is available:

   ```bash
   ros2 action list -t
   ```

   The list should include `/follow_object [opennav_following/action/FollowObject]`.

5. Send a goal. This one follows poses published on `/person_pose`, with a `max_duration` of 60 seconds; replace the topic with the one your detector publishes:

   ```bash
   ros2 action send_goal --feedback /follow_object opennav_following/action/FollowObject "{pose_topic: /person_pose, max_duration: {sec: 60, nanosec: 0}}"
   ```

   To follow a TF frame instead, send `"{tracked_frame: person_link}"`, again with your own frame name. After `Goal accepted`, the feedback shows `state: 2` (`CONTROLLING`) while the robot moves and `state: 3` (`STOPPING`) while it holds its distance.

## Interface

### FollowObject action

The action server is called `follow_object` and uses the type `opennav_following/action/FollowObject`, defined in [action/FollowObject.action](action/FollowObject.action).

#### Goal

| Field | Type | Description |
| --- | --- | --- |
| `pose_topic` | `string` | Topic where the object's pose is published as `geometry_msgs/PoseStamped`. A pose older than `detection_timeout` counts as lost, so the publisher must stamp each pose with the current time. |
| `tracked_frame` | `string` | TF frame to follow instead of a topic. If both fields are set, `tracked_frame` wins and `pose_topic` is ignored. If both are empty, the goal aborts with `FAILED_TO_DETECT_OBJECT`. |
| `max_duration` | `builtin_interfaces/Duration` | Maximum time to run the action. `0` means no limit. When it runs out, the goal ends as succeeded. It isn't checked during an approach, see [Known limitations](#known-limitations). |

#### Result

| Field | Type | Description |
| --- | --- | --- |
| `total_elapsed_time` | `builtin_interfaces/Duration` | Total time spent on the goal. |
| `error_code` | `uint16` | `NONE=0`, `TF_ERROR=901` (transform error), `FAILED_TO_DETECT_OBJECT=902` (the object was lost and the retries ran out, or the goal named neither a topic nor a frame), `FAILED_TO_CONTROL=903` (the controller couldn't compute a command, or the search rotation failed), `UNKNOWN=999` (any other error). |
| `num_retries` | `uint16` | Number of retries used. |
| `error_msg` | `string` | Readable description of the error, if any. |

#### Feedback

| Field | Type | Description |
| --- | --- | --- |
| `state` | `uint16` | `CONTROLLING=2` (approaching the object), `STOPPING=3` (target reached, holding position) or `RETRY=4` (rotating to search). The action also defines `NONE=0` and `INITIAL_PERCEPTION=1`, but this server never publishes them. |
| `following_time` | `builtin_interfaces/Duration` | Time since the goal started. |
| `num_retries` | `uint16` | Retries used so far. |

### Topics

| Topic | Type | Direction | Purpose |
| --- | --- | --- | --- |
| `cmd_vel` | `geometry_msgs/Twist`, or `TwistStamped` when the node's `enable_stamped_cmd_vel` parameter is `true` (default `false`) | Published | Velocity commands, sent through `nav2_util::TwistPublisher`. |
| `filtered_dynamic_pose` | `geometry_msgs/PoseStamped` | Published | Object pose after the low-pass filter, in `fixed_frame`. Useful for checking what the server is tracking. |
| The goal's `pose_topic` | `geometry_msgs/PoseStamped` | Subscribed while a topic goal runs | Object detections. |
| `odom_topic` (default `odom`) | `nav_msgs/Odometry` | Subscribed | Current angular speed, used by the search rotation. |

## Parameters

All parameters belong to the `following_server` node.

| Parameter | Description | Type | Default |
| --- | --- | --- | --- |
| `controller_frequency` | Control loop frequency (Hz) | double | `50.0` |
| `detection_timeout` | Time (s) to wait for a fresh detection; an older pose counts as lost | double | `2.0` |
| `rotate_to_object_timeout` | Time (s) allowed for the whole search rotation | double | `10.0` |
| `static_object_timeout` | Time (s) after the robot first reaches the target before the goal succeeds. It is checked only while the robot is at the target; `<= 0` disables it | double | `-1.0` |
| `linear_tolerance` | Distance (m) to the target pose that counts as reached | double | `0.15` |
| `angular_tolerance` | Angle (rad) to the target pose that counts as reached | double | `0.15` |
| `max_retries` | Retries allowed before the goal aborts | int | `3` |
| `base_frame` | Robot base frame | string | `"base_link"` |
| `fixed_frame` | Frame used for control. Use a smooth odometry frame, not `map` | string | `"odom"` |
| `desired_distance` | Distance (m) to keep from the object | double | `1.0` |
| `skip_orientation` | Ignore the detected orientation and point the target toward the object instead. Applies only when following a topic | bool | `true` |
| `search_by_rotating` | Rotate in place to search for a lost object, instead of only retrying detection | bool | `false` |
| `search_angle` | Search sweep angle (rad) on each side of the current heading | double | π/2 (1.5708) |
| `transform_tolerance` | TF lookup tolerance (s) | double | `0.1` |
| `odom_topic` | Odometry topic read by `OdomSmoother` | string | `"odom"` |
| `odom_duration` | `OdomSmoother` averaging window (s) | double | `0.3` |
| `controller.use_collision_detection` | Must be `false`: the following server doesn't support collision detection, and `on_configure` fails if this is `true` | bool | `false` |
| `filter_coef` | Low-pass filter coefficient for the detected pose | double | `0.1` |
| `rotate_angular_velocity` | Maximum angular speed (rad/s) of the search rotation. Only in this port, see [Search-rotation control law](#search-rotation-control-law) | double | `0.5` |
| `rotate_angular_acceleration` | Maximum angular acceleration (rad/s²) of the search rotation. Only in this port | double | `1.0` |

The server also accepts every `controller.*` parameter of `opennav_docking::Controller`, which tune the approach control law. They are documented in the [Nav2 Docking README](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_docking/README.md).

Most parameters can be changed while the node runs, with `ros2 param set /following_server <name> <value>`. The exceptions are `max_retries`, `odom_topic`, `odom_duration`, `filter_coef` and `controller.use_collision_detection`, which are only read in `on_configure` and take effect after the node is cleaned up and configured again. Runtime changes are rejected when a value is negative (except `static_object_timeout`), or when `controller_frequency`, `detection_timeout` or `rotate_to_object_timeout` would be zero or less.

## Testing

The smoke tests start a `nav2_lifecycle_manager` node. It is a test dependency in [package.xml](package.xml), so the `rosdep install` from [Build steps](#build-steps) already installed it. Build and run the tests from the workspace:

```bash
cd ~/opennav_following_ws
colcon build --packages-select opennav_following
colcon test --packages-select opennav_following
colcon test-result --verbose
```

The tests are defined in [test/CMakeLists.txt](test/CMakeLists.txt):

| Test | Kind | What it checks |
| --- | --- | --- |
| `test_following_server_unit` | gtest, 7 test cases | Lifecycle transitions, mapping of exceptions to error codes, target-pose math, the goal-reached check, pose refinement, TF frame lookup and dynamic parameters |
| `test_following_server_topic` | Launch smoke test | Follows a pose topic; checks preemption and that the third goal succeeds at the right distance with no retries |
| `test_following_server_frame` | Launch smoke test | The same sequence, following a TF frame |
| `test_following_server_skip_pose` | Launch smoke test | A goal with neither a topic nor a frame, which must abort |
| `test_following_server_search` | Launch smoke test | The object stops being published once the robot is 0.75 m from its start, so the server has to search by rotating |

All four smoke tests run [test/test_following_server.py](test/test_following_server.py), selected by the `FOLLOWING_MODE` environment variable. The standard ament linters run as well.

## Known limitations

- **Smoke test flakiness may or may not be fixed.** The `topic`, `frame` and `search` smoke tests used to fail intermittently in constrained or virtualized environments. A TF extrapolation error on the first detection attempt sent the server into `rotateToObject()`, which aborted the goal instead of retrying. Commit [0b394d2](https://github.com/marcospontoexe/opennav_following/commit/0b394d2) fixed two bugs in that path, both also present upstream: the first TF lookup used an empty frame when no detection had arrived yet, and it used a timestamp that could be tens of seconds old. The smoke tests have not been re-run since that fix, so whether they are now reliable is not confirmed. `test_following_server_unit` and `test_following_server_skip_pose` never had this problem.
- **The unit test process crashes on exit.** All 7 test cases in `test_following_server_unit` pass, but the process segfaults during teardown after the `ErrorExceptions` case, which runs a real action client and server over DDS. The crash is isolated to the test binary: the `opennav_following_node` executable starts, goes through its lifecycle and shuts down with exit code `0` (verified manually). The root cause hasn't been found. The suspect is `rmw_fastrtps_cpp` teardown order interacting with the action type support generated in this package, rather than provided by `nav2_msgs`. As a result, `ctest` reports this test as failed even though every check passes. If you rely on it in CI, read the gtest XML output rather than the exit code.
- **A new goal doesn't cleanly replace a running one.** If a goal arrives while another is running, the server aborts both, and the new goal has to be sent again. The smoke tests, carried over from upstream, expect exactly this.
- **The search rotation behaves differently from upstream.** It is a simplified stand-in for `computeRotateToHeadingCommand()`, with the same purpose but a different response curve. See [Search-rotation control law](#search-rotation-control-law).
- **`max_duration` and `static_object_timeout` are only checked between approach phases.** While the robot is still approaching, neither limit is checked, so a goal whose object never stops moving can run past `max_duration`. The `static_object_timeout` clock starts the first time the robot reaches the target and is not reset when the object moves again.

## Contributing

Contributions are accepted under Apache-2.0, and each commit needs a `Signed-off-by` line (Developer Certificate of Origin). See [CONTRIBUTING.md](CONTRIBUTING.md) for the details. Changes that bring the package closer to upstream behavior, fix Jazzy-specific issues or add test coverage are welcome.
