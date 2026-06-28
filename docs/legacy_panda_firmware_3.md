# Running multipanda_ros2 on legacy Panda firmware 3.0.x (libfranka 0.7.1)

This branch makes `multipanda_ros2` build and run against **libfranka 0.7.1 / FCI
protocol version 3**, so it works with **Franka Emika Panda (FER) robots on system
firmware 3.0.x** that cannot be upgraded.

Upstream `multipanda_ros2` targets **libfranka 0.9.2** (FCI protocol 5, firmware
4.2.x), and the official `franka_ros2` dropped Panda support entirely (FR3 only,
libfranka ≥ 0.13). That leaves robots on firmware 3.0.x with **no ROS 2 path** out of
the box. This document is that path.

> **Status:** Verified end-to-end on a real Panda, firmware **3.0.3**, Ubuntu 22.04,
> ROS 2 Humble. Read-only state streaming and closed-loop **joint** motion control are
> confirmed on hardware. The Cartesian-velocity example controller is fixed and builds,
> but its live motion test is still pending. See [Verified status](#verified-status)
> and [Caveats](#caveats-and-limitations) for the honest details.

---

## The core problem

```
libfranka: Incompatible library version (server version: 3, library version: 10)
```

libfranka and the robot's FCI server must speak the **same** protocol version.

| Panda system version | libfranka version | FCI protocol ("library version") |
|---|---|---|
| **3.0.x** | **0.7.1** | **3** |
| 4.0.x | 0.8.0 | 4 |
| 4.2.x (upstream multipanda target) | 0.9.2 | 5 |
| ≥ 5.x (FR3) | ≥ 0.13.0 | 7–10+ |

The fix is to build `multipanda_ros2` against **libfranka 0.7.1 built from source**,
kept isolated from any system libfranka, and apply the small set of source patches in
this branch (libfranka 0.7.1 is missing a few struct fields and APIs that later
versions added).

---

## Prerequisites

- Ubuntu 22.04, ROS 2 Humble
- A real-time kernel if you intend to drive a real robot
- The robot's **FCI feature activated** in Desk (`https://<robot-ip>`)
- MuJoCo 3.2.0 (only needed because some packages have a build-time dependency; not
  needed to drive the real robot)

### Build libfranka 0.7.1 from source (isolated)

```bash
git clone --recursive https://github.com/frankaemika/libfranka.git
cd libfranka
git checkout 0.7.1
git submodule update --init --recursive
```

**GCC 11 (Ubuntu 22.04) needs two missing includes** — libfranka 0.7.1 predates the
stricter libstdc++ header hygiene and won't compile without them:

```bash
sed -i '1s/^/#include <stdexcept>\n/' src/control_types.cpp
sed -i '1s/^/#include <string>\n/'     include/franka/control_tools.h
```

Build and install into an **isolated prefix** (do not install system-wide — it would
collide with any other libfranka you have):

```bash
mkdir build && cd build
cmake -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTS=OFF \
      -DCMAKE_INSTALL_PREFIX=$HOME/Libraries/libfranka071 ..
cmake --build . -j
cmake --install .
```

Verify the robot link before touching ROS:

```bash
$HOME/Libraries/libfranka071/bin/communication_test <robot-ip>
# Must NOT print the "Incompatible library version" error.
```

### MuJoCo 3.2.0

Install MuJoCo 3.2.0 (prebuilt binary is fine) into e.g. `$HOME/Libraries/mujoco`.
The prebuilt binary ships no CMake config; pass its **root** directory via
`-DMUJOCO_DIR=` at build time (see below) — `mujoco_ros`'s own `Findmujoco.cmake`
discovers it from there.

---

## Build

Clone this branch recursively (to pull the `mujoco_ros_pkgs` submodule):

```bash
git clone --recursive -b libfranka-0.7.1 https://github.com/IR2099/multipanda_ros2.git src/multipanda_ros2
```

Use a **clean shell** so no system/other-workspace libfranka leaks onto the path:

```bash
source /opt/ros/humble/setup.bash
export CMAKE_PREFIX_PATH=$HOME/Libraries/libfranka071/lib/cmake:$HOME/Libraries/mujoco/lib/cmake:$CMAKE_PREFIX_PATH
export LD_LIBRARY_PATH=$HOME/Libraries/libfranka071/lib:$HOME/Libraries/mujoco/lib:$LD_LIBRARY_PATH
```

Build (MuJoCo packages first, then the franka packages — `franka_hardware` has a
build-time dependency on `mujoco_ros*`):

```bash
colcon build \
  --cmake-args \
    -DCMAKE_BUILD_TYPE=Release \
    -DFranka_DIR=$HOME/Libraries/libfranka071/lib/cmake/Franka \
    -DMUJOCO_DIR=$HOME/Libraries/mujoco
```

`franka_multi_mode_controller` is a directory of several packages; if you build a
selective set, reference the sub-packages individually: `multi_mode_control_msgs`,
`multi_mode_controller`, `multi_mode_controller_impl`, `panda_motion_generator_msgs`,
`panda_motion_generators`.

### Confirm the right libfranka is linked

```bash
ldd install/franka_hardware/lib/libfranka_hardware.so | grep franka
# Must resolve to  $HOME/Libraries/libfranka071/lib/libfranka.so.0.7
# Must NOT point at any system /opt/... libfranka.
```

(`libfranka_msgs` showing "not found" in a clean shell is normal — it resolves after
you `source install/setup.bash`.)

---

## Run

```bash
source install/setup.bash

# Read-only state, no motion (safe first test):
ros2 launch franka_bringup franka.launch.py robot_ip:=<robot-ip> load_gripper:=false use_rviz:=false

# Simulation, no robot needed:
ros2 launch franka_bringup franka_sim.launch.py
```

`arm_id` is fixed to `panda` for the single-arm launch.

---

## What was changed (and why)

Each change is small; the value is knowing the *complete* set. All changes are in the
main repository tree — the `mujoco_ros_pkgs` submodule is untouched.

### 1. libfranka 0.7.1 GCC 11 compile fix
Two missing `#include`s (`<stdexcept>`, `<string>`). Behaviour unchanged. (Applied to
libfranka itself, see above — not part of this repo.)

### 2. `F_T_NE` / `NE_T_EE` don't exist in libfranka 0.7.1
These `franka::RobotState` fields were added in 0.8.0. The nominal-end-effector (NE)
frame doesn't exist separately in 0.7.1 (NE == EE). Patched in two files:

- `franka_semantic_components/src/franka_robot_state.cpp`
- `franka_multi_mode_controller/multi_mode_controller/include/multi_mode_controller/utils/get_robot_state_msg.h`

Substitution: `F_T_NE → F_T_EE` (flange-to-EE, the only frame available) and
`NE_T_EE → identity`. For a standard Panda with **no custom NE offset** configured in
Desk (the default on firmware 3.x), this is correct. See [Caveats](#caveats-and-limitations).

### 3. Eigen 3.4 floating-point index regression
`franka_multi_mode_controller/.../redundancy_resolution.cpp` indexes with a `double`
`starting_index`. Eigen 3.4 (Ubuntu 22.04) returns an `IndexedView` proxy for a
floating-point index instead of silently truncating, so the arithmetic no longer
compiles. Fixed by casting the index expressions to `int` at each call site, which
restores the original integer-offset semantics exactly.

### 4. dqrobotics dependency removed
`panda_motion_generators` includes a Dual-Quaternion Cartesian generator that needs the
`dqrobotics` C++ library, which has no Ubuntu 22.04 (Jammy) package. The
`panda_dq_c1_cartesian_motion_generator` target was removed from that package's
`CMakeLists.txt`. It is self-contained — nothing in `franka_bringup`,
`franka_hardware`, or `multi_mode_controller_impl` depends on it. The poly-C2
joint/Cartesian generators are unaffected.

### 5. Cartesian example controller interface names
`franka_hardware` exports Cartesian command/state interfaces **with the `arm_id`
prefix** (`panda_ee_cartesian_velocity/...`), but
`franka_example_controllers/.../cartesian_velocity_example_controller.cpp` hardcoded
them **without** it, so `controller_manager` rejected the command-mode switch. Fixed by
prefixing every interface name with `arm_id_ + "_"` in both
`command_interface_configuration()` and `state_interface_configuration()`. The joint
example controllers were always correct (they already build prefixed names).

---

## Verified status

Tested on a real Panda, firmware **3.0.3**, FCI over Ethernet, Ubuntu 22.04 / Humble.

- **Connection & state:** `franka.launch.py` connects, the hardware interface
  initializes/configures/activates cleanly, and
  `/franka_robot_state_broadcaster/robot_state` (`franka_msgs/msg/FrankaState`) streams
  at ~30 Hz. `/franka/joint_states` reads the standard ready pose.
- **Joint motion (closed loop):** `joint_position_example_controller` runs a smooth
  `(1−cos)` profile on all 7 joints; the end-effector swept ~21 cm and returned to the
  exact start pose, controller deactivated cleanly, no reflex/errors.
- **Working motion controllers:** `joint_position`, `joint_velocity`, and the
  effort/torque examples.
- **Cartesian velocity:** code fixed and builds; **on-hardware activation/motion not
  yet verified**.

---

## Caveats and limitations

This is a focused compatibility branch, not an exhaustively validated release. Be
aware:

- **Tested on one robot / one firmware (3.0.3)** and a subset of controllers. Treat
  anything not listed under [Verified status](#verified-status) as untested.
- **`NE_T_EE → identity` is a real approximation.** If you configured a custom NE frame
  in Desk, the `ne_t_ee` field in `FrankaState` will be wrong (identity instead of the
  real offset). This is a state/logging issue, **not** a control issue, and does not
  affect robots using the default frame.
- **These patches intentionally break the build against libfranka 0.9.2.** They are not
  version-guarded; this branch is *only* for the 0.7.1 / firmware 3.x case. Do not merge
  it onto an 0.9.2 setup as-is.
- **MuJoCo simulation packages** beyond what `franka_sim.launch.py` needs were not the
  focus here; the target was the real robot.

---

## Credits

- Built on **[tenfoldpaper/multipanda_ros2](https://github.com/tenfoldpaper/multipanda_ros2)**
  (humble branch), itself forked from mcbed's port of `franka_ros2`.
- All packages remain under the Apache 2.0 license, following upstream.
- This branch only adds firmware-3.0.x / libfranka-0.7.1 compatibility on top of that
  work.
