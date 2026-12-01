# sdcr_assignment1 - Simulation and Control of the DISI UR5e cell

ROS 2 Humble + CoppeliaSim 4.10 infrastructure for the UR5e cell of the DISI IoT & Robotics lab: one xacro for the cell,
a CoppeliaSim scene with the same kinematics, a `ros2_control` hardware interface to the simulator (ZeroMQ remote API),
joint and Cartesian controllers, an RViz interactive marker and the validation tests of Assignment I (SDCR, AY 2026-27).
> **Status (2026-11-30):** cell xacro, CoppeliaSim scene, home pose and hardware interface (v1) done; the arm runs in
> CoppeliaSim through `ros2_control`. Connection timeout, controllers and tests are in progress - sections marked _TODO_.

## Overview and architecture

```mermaid
flowchart LR
  subgraph ROS2["ROS 2 Humble (Ubuntu 22.04 VM)"]
    YAML["config/initial_positions.yaml<br/>(home pose, single source)"]
    XACRO["urdf/cell.urdf.xacro<br/>+ cell.ros2_control.xacro"]
    RSP["robot_state_publisher"]
    CM["controller_manager<br/>(ros2_control_node)"]
    HW["hardware plugin<br/>sdcr_assignment1/CoppeliaSimSystem<br/>or mock_components/GenericSystem"]
    JSB["joint_state_broadcaster"]
    CTRL["joint / Cartesian / compliance<br/>controllers (TODO)"]
    RVIZ["RViz + interactive marker (TODO)"]
    YAML --> XACRO --> RSP
    XACRO --> CM --> HW
    CM --- JSB
    CM --- CTRL
    JSB -- /joint_states --> RSP -- /tf --> RVIZ
  end
  subgraph SIM["CoppeliaSim 4.10 (macOS host)"]
    SCENE["coppeliasim/scene.ttt<br/>MuJoCo engine"]
    IO["customization script sdcr_io<br/>(coppeliasim/sdcr_io.lua)"]
    IO --- SCENE
  end
  HW <-- "ZeroMQ remote API<br/>3 calls per cycle" --> IO
```

A ROS 2 command reaches the simulator like this: controller -> command interface of the hardware plugin -> in `write()`
one ZeroMQ call `sdcr_write(modes, targets)` to the scene script, which calls `sim.setJointTargetPosition` /
`sim.setJointTargetVelocity` for all joints -> `sim.step()` advances the physics by one step -> CoppeliaSim joints in
dynamic mode move. In `read()` one call `sdcr_read()` returns all joint positions, velocities and the SensONE wrench,
which `joint_state_broadcaster` publishes on `/joint_states`.

## Environment and external repositories

- Ubuntu 22.04 (aarch64, UTM VM), ROS 2 Humble.
- CoppeliaSim 4.10 EDU on the macOS host (arm64). The VM and the host share the workspace folder
  (`/Users/rvv/Desktop/cpp` on the host = `~/Desktop/mac_share` in the VM).
- External repositories (pinned in `.repos`, cloned next to this package in `ros2_ws/src/`):

| Repository                        | Branch | Commit                                   | Used for                                                    |
|-----------------------------------|--------|------------------------------------------|-------------------------------------------------------------|
| Universal_Robots_ROS2_Description | humble | 024dc7653059ccc73c6bccab82c0890270040ac0 | `ur_macro.xacro`, `config/ur5e/`                            |
| ros2_robotiq_gripper              | main   | a5e1405098166dd9bd63fd24b3c03173fc1cb984 | `robotiq_description` only (other packages `COLCON_IGNORE`) |
| bota_ft_sensor_driver             | main   | a064c9be230d96539ff8733d16f2e4068875d649 | `rokubimini_description` only                               |
| robot_support_description         | main   | 7479ef302fdd9694ca4700918dae7dad0c9b0d20 | table + overhead mount (`ur_table_description.urdf.xacro`)  |

## Install and build

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone git@github.com:rashevskiivv/sdcr-assignment1.git sdcr_assignment1
vcs import < sdcr_assignment1/.repos
# keep only the description packages of Robotiq and Bota
touch ros2_robotiq_gripper/robotiq_driver/COLCON_IGNORE \
      ros2_robotiq_gripper/robotiq_controllers/COLCON_IGNORE \
      ros2_robotiq_gripper/robotiq_hardware_tests/COLCON_IGNORE   # + the non-description Bota packages
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

New files in `config/`, `launch/`, `urdf/` are only visible after a `colcon build` (with `--symlink-install` existing
files are symlinks, new files need a build).

## Run

### Mock hardware (no simulator)

```bash
ros2 launch sdcr_assignment1 mock.launch.py
```

Starts `ros2_control_node` with `mock_components/GenericSystem`, `robot_state_publisher`, `joint_state_broadcaster` and
RViz. The arm appears in the home pose.

### With CoppeliaSim

1. Start CoppeliaSim on the host and open `coppeliasim/scene.ttt`. **Do not press Play**: the hardware plugin starts the
   simulation itself (stepped mode) after setting the home pose. If a simulation is already running (left over from a
   crashed run, or Play pressed), the plugin stops it, logs a warning and restarts from the home pose.
2. Optional, for speed: disable rendering in the CoppeliaSim Lua console:
   `sim.setBoolParam(sim.boolparam_display_enabled, false)` (back with `true`).
3. In the VM:

```bash
ros2 launch sdcr_assignment1 mock.launch.py use_mock_hardware:=false
```

Expected log: `Connected to CoppeliaSim at 192.168.64.1:23000 (7 joints, 1 sensors)` and
`Simulation started from the home pose (dt = 0.0100 s, lockstep on)`. Stopping the launch (Ctrl+C) stops the
simulation; CoppeliaSim restores the scene state saved in the `.ttt`.

The simulator address is the `host` parameter in `urdf/cell.ros2_control.xacro` (`192.168.64.1` = macOS host seen from
the UTM VM); change it for another setup.

The controller manager is started with `respawn=True, respawn_delay=3.0`: if it exits (CoppeliaSim not running yet,
see [Communication failure](#communication-failure), or a crash) it is restarted after 3 s and the spawners, which keep
waiting for the controller manager, then load the controllers. The launch therefore also works when CoppeliaSim is
started after it.

## CoppeliaSim scene

`coppeliasim/scene.ttt` was built once by hand; these steps are documented so it can be rebuilt.

1. Generate the URDF: `xacro urdf/cell.urdf.xacro > /tmp/cell.urdf`, `check_urdf /tmp/cell.urdf`.
2. CoppeliaSim runs on macOS without ROS, so `package://` paths cannot be resolved there. They were replaced with
   absolute host paths (`sed`) -> `urdf/cell_abs.urdf` (generated, machine-specific).
3. Modules › Importers › URDF importer, options: collision layer 9, joints layer 10, convex hull off, convex
   decomposition off, create visual links if none, **center model above ground off**, prepare model definition,
   alternate local respondable masks off, **enable position control of joints**.
4. The importer creates links without geometry as **static** cuboids; a static body between two dynamic ones cuts the
   dynamic chain. The 12 non-root empty links were set to **dynamic** by hand; the root `world_visual` stays static
   (when dynamic, the whole cell free-falls).
5. Physics engine: **MuJoCo**, time step 10 ms. Bullet 2.78 let the arm sag and the gripper + SensONE detach;
   Newton/Vortex plugins are not available in this build.
6. `table_link_respondable` is **not respondable**. Its collision mesh is non-convex; CoppeliaSim treats dynamic
   non-convex shapes as convex hulls, the hull enclosed the arm and jammed the joints. Consequence: the arm can pass
   through the table, so collision avoidance with the table relies on the home pose and on small test motions.
7. A non-threaded Lua **customization script** `sdcr_io` is attached to `/world_visual` (Add › Script › customization
   script › Non threaded › Lua); its content is `coppeliasim/sdcr_io.lua` (readable copy, keep both in sync). A
   customization script is used, not a simulation script, because it is loaded also while the simulation is stopped
   and the plugin calls `sdcr_init()` during `on_configure`.

Kinematic check scene vs URDF (all joints 0): TCP `tool0` (0.8272, −0.2429, 1.7272) in CoppeliaSim vs
`tf2_echo world tool0` (0.827, −0.243, 1.727); joint names, limits (e.g. `shoulder_lift` −360…+360°, 150 N·m, 180°/s;
gripper knuckle 0…45.837°) equal.

## Hardware interface

`sdcr_assignment1/CoppeliaSimSystem` (`src/coppeliasim_system.cpp`) is a `hardware_interface::SystemInterface` plugin
exported with pluginlib (`sdcr_assignment1_plugins.xml`). It talks to CoppeliaSim through the ZeroMQ remote API C++
client shipped with CoppeliaSim (`$COPPELIASIM_ROOT_DIR/programming/zmqRemoteApi/clients/cpp`, built as part of this
package).

**Interfaces.**

| Joint / sensor                                 | Command interfaces   | State interfaces                 |
|------------------------------------------------|----------------------|----------------------------------|
| 6 arm joints (`shoulder_pan_joint` … `wrist_3_joint`) | position, velocity   | position, velocity               |
| `gripper_robotiq_85_left_knuckle_joint`        | position             | position                         |
| `ft_sensor` (SensONE, frame `ft_wrench`)       | -                    | force.x/y/z [N], torque.x/y/z [N·m] |

The gripper's mimic joints are not listed: CoppeliaSim ignores `<mimic>` and they do not follow the actuated joint (not
required by the assignment). The wrench comes from the CoppeliaSim force sensor `mounting_to_wrench`, which the URDF
importer created from the fixed joint between the SensONE body and `ft_wrench`.

**Lifecycle.**

| Callback        | What it does                                                                                                  |
|-----------------|---------------------------------------------------------------------------------------------------------------|
| `on_init`       | parses `HardwareInfo`: validates the interface sets (arm {position, velocity}, gripper {position}), reads the home pose from `initial_value`, the joint paths (default `/world_visual/<joint>`) and the sensor path; no simulator access |
| `on_configure`  | connects (`host`, `port`), gets all object handles, calls `sdcr_init()` and checks that the script found 7 joints |
| `on_activate`   | stops a leftover running simulation (warning); sets the time step, then for every joint `sim.setJointPosition` + position target = home pose; switches to stepped mode and starts the simulation |
| `read()`        | one call `sdcr_read()` -> positions, velocities, wrench                                                       |
| `write()`       | applies pending mode changes, one call `sdcr_write(modes, targets)`, then `sim.step()`                       |
| `on_deactivate` | holds every joint at its measured position and stops the simulation                                           |

**Joint modes in the simulator.** Every joint is in CoppeliaSim *dynamic mode*. A joint claimed through `position` uses
the CoppeliaSim position controller (`jointdynctrl_position`, target = command); a joint claimed through `velocity` uses
the velocity controller (`jointdynctrl_velocity`). A joint that no controller claims is held in position mode at its last
measured position.

**Mode switching.** `prepare_command_mode_switch` computes the new mode of every joint from the current one, the
interfaces being stopped and the interfaces being started, and **rejects** the switch if: position and velocity are
requested for the same joint, a joint would be claimed in one mode while still claimed in the other, or velocity is
requested for the gripper. `perform_command_mode_switch` only commits the new modes and sets `position_command` to the
measured position and `velocity_command` to 0, so a newly started controller starts from "stay where you are" (no jump).
The CoppeliaSim mode itself is changed in the next `write()`: the ZeroMQ client is not thread-safe, so all simulator
calls stay in the `read()`/`write()` thread.

**Batched I/O.** Each remote call is a network round trip (VM <-> host). The first version called the simulator per joint
(~23 calls per cycle) and reached only **≈ 60 Hz** at a 100 Hz update rate. With one Lua function for all reads and one
for all writes (3 calls per cycle: read, write, step) it reaches **≈ 96 Hz with rendering disabled** and **≈ 93 Hz with
rendering enabled** (`ros2 topic hz /joint_states`, ~600-sample window).

**Update rate and timing assumptions.** Lockstep: one controller-manager cycle = one `sim.step()` = one physics step of
`time_step` = 0.01 s, matching `update_rate` = 100 Hz. Simulated time therefore advances exactly 10 ms per cycle; when a
cycle takes longer than 10 ms in wall time (measured rate ≈ 93-96 Hz) the simulation runs slightly slower than real time
(≈ 0.93-0.96×), while the controllers receive the measured wall-clock period. _TODO: discuss the effect on the
controllers._

**Connection and initialization errors.** The CoppeliaSim C++ client has no receive timeout (no socket options, the
result of `recv()` is ignored): a call to a simulator that is gone blocks forever. Therefore all ZeroMQ calls run in one
worker thread (`SimWorker`); `on_configure`, `on_activate`, `read()` and `write()` hand it a job and wait at most
`timeout` (hardware parameter, 1.0 s). Jobs receive copies of the data and return their result, so a call that returns
late cannot write into the plugin. On a timeout, an exception from the client, or `running = false` from `sdcr_read()`
(Stop pressed in CoppeliaSim), the plugin logs one `FATAL` message naming the cause and the address, and `read()` /
`write()` return `ERROR`; later calls fail at once without contacting the simulator. A worker blocked in `recv()`
cannot be joined; it is detached when the plugin is cleaned up.

## Controllers: selection and switching

All controllers are defined in `config/controllers.yaml` and spawned by the launch file.

| Controller | Type | Accepts | Claims | Why it fits | State after launch |
|------------|------|---------|--------|-------------|--------------------|
| `joint_state_broadcaster` | `joint_state_broadcaster/JointStateBroadcaster` | - | no command interfaces (reads all state interfaces) | publishes `/joint_states` (and the wrench values) for `robot_state_publisher`, RViz and the tests | active |
| (a) `joint_trajectory_controller` | `joint_trajectory_controller/JointTrajectoryController` | `control_msgs/action/FollowJointTrajectory` on `~/follow_joint_trajectory`, or `trajectory_msgs/JointTrajectory` on `~/joint_trajectory` | `<arm joint>/position` × 6 | interpolates (splines) between joint-space waypoints and sends a position every cycle; reports success / tolerance violations through the action result; holds the current position when activated (no jump) | active |
| (b) `forward_velocity_controller` | `forward_command_controller/ForwardCommandController` (`interface_name: velocity`) | `std_msgs/Float64MultiArray` on `~/commands` (6 values, rad/s, ARM order) | `<arm joint>/velocity` × 6 | simplest direct use of the velocity interfaces; tests the velocity path of the plugin | inactive |
| (c) `cartesian_compliance_controller` | FZI | _TODO_ | _TODO_ | _TODO_ | _TODO_ |

JTC tolerances (declared in `controllers.yaml`): path 0.1 rad, goal 0.01 rad, `goal_time` 1.0 s, stopped velocity
0.01 rad/s.

**Switching** (no simulation restart):

```bash
ros2 control list_controllers
ros2 control switch_controllers --deactivate joint_trajectory_controller --activate forward_velocity_controller
ros2 control switch_controllers --deactivate forward_velocity_controller --activate joint_trajectory_controller
```

(a) and (b) claim **different** interfaces of the **same** joints, so the controller manager alone would allow both to
be active at once. The hardware interface rejects it in `prepare_command_mode_switch`: activating
`forward_velocity_controller` while the JTC is active fails with
`Rejected: 'shoulder_pan_joint' is still in position mode; stop that controller first` and
`Could not switch controllers since prepare command mode switch was rejected` (tested 2026-12-01).

**Caution.** `ForwardCommandController` keeps applying the last command forever (no timeout). The scene has no
self-collision and the table is not respondable, so a forgotten velocity command drives the arm through itself or the
table (observed once). Velocity commands are therefore sent only by `scripts/run_test.py`, which bounds them in time
and always ends with zero.

## Validation

Tests are run with `scripts/run_test.py` while the launch is running with `use_mock_hardware:=false`. Each run records
`/joint_states` and the JTC state, writes `results/<test>_<date-time>/` (`joint_states.csv`, `controller_state.csv`,
`events.csv`, `summary.txt` with the numbers and the declared tolerance) and the plots are made with
`scripts/plot_test.py`. Run from the package folder so that the results land in the repository:

```bash
cd ~/ros2_ws/src/sdcr_assignment1
ros2 run sdcr_assignment1 run_test.py direct        # position step + time-bounded velocity command, one joint
ros2 run sdcr_assignment1 run_test.py trajectory    # home -> 3 configurations -> home through the JTC
ros2 run sdcr_assignment1 run_test.py switch        # JTC -> velocity controller -> JTC, measures motion at each switch
ros2 run sdcr_assignment1 run_test.py home          # back to the home pose (8 s)
ros2 run sdcr_assignment1 plot_test.py results/<folder>
```

The home pose used by the tests is read from `config/initial_positions.yaml` (single source).

### Startup and feedback

Procedure: open the scene in CoppeliaSim (simulation stopped), start the launch, then
`ros2 run sdcr_assignment1 run_test.py startup` (compares `/joint_states` with `config/initial_positions.yaml` and
reads `world -> tool0` from TF), `ros2 run tf2_tools view_frames` (full TF tree, `frames_*.pdf`), and in the CoppeliaSim
Lua console the same TCP position: `sim.getObjectPosition(sim.getObject('/world_visual/tool0_visual'), -1)`.
Declared tolerance: joints within 0.001 rad of the home pose; TCP positions in CoppeliaSim and TF within 1 mm.

Results (`results/startup_20261201_214114/`, real plugin, right after the launch):

| Quantity | Source | Value |
|----------|--------|-------|
| 6 arm joints | `/joint_states` − `initial_positions.yaml` | 0.000000 rad for every joint (max \|diff\| 0.000000) -> OK |
| `tool0` position | TF `world -> tool0` | (0.2533, 0.1448, 1.2940) m |
| `tool0` position | CoppeliaSim `sim.getObjectPosition(tool0_visual, -1)` | (0.253311, 0.144829, 1.293993) m -> difference < 0.1 mm |
| `tool0` orientation | TF | quaternion xyzw (1, 0, 0, 0) = gripper pointing down |
| Controllers | `list_controllers` | JSB active, JTC active, FVC inactive |

Full TF tree: `results/startup_20261201_214114/frames.pdf` (`ros2 run tf2_tools view_frames`): one tree from `world`
through `table_link`, `robot_mount`, the UR5e chain, `tool0`, the SensONE frames (`ft_mounting`, `ft_wrench`, `ft_imu`,
`ft_mech1-3`) to all Robotiq links; arm and gripper links are published by `robot_state_publisher` from
`/joint_states`, fixed links as static transforms. RViz shows the same pose (visually identical to CoppeliaSim).

Earlier check (mock hardware): with the home pose `(−60, −120, 140, −110, 90, −30)°`, `/joint_states` reports exactly the
values of `config/initial_positions.yaml`, and `tf2_echo world tool0` gives (0.253, 0.145, 1.294) m; CoppeliaSim shows
the same pose with `wrist_3_joint` at (0.2533, 0.1448, 1.2940) m.

### Direct joint commands

Procedure (`run_test.py direct`, default joint `elbow_joint`): position mode - the JTC moves the joint by +0.05 rad in
0.5 s (close to a step), holds 1.5 s, returns; velocity mode - switch to `forward_velocity_controller`, command
+0.05 rad/s for 1.0 s (re-sent at 20 Hz), then 0; switch back to the JTC and return. Declared tolerances: final
position error ≤ 0.01 rad; mean measured velocity within 10 % of the command (middle half of the window).

Results (`results/direct_20261201_211800/`, CoppeliaSim display off):

| Mode | Command | Measured | Within tolerance |
|------|---------|----------|------------------|
| Position | +0.0500 rad in 0.5 s | final error −0.00000 rad, overshoot 0.00000 rad, action SUCCESSFUL | yes |
| Velocity | +0.0500 rad/s for 1.00 s (wall time) | mean velocity +0.05000 rad/s (0.0 %); displacement +0.0345 rad (ideal 0.0500 rad) | yes (velocity) |

![elbow position](results/direct_20261201_211800/positions.png)

The displacement is smaller than v·T because T is wall time while the plant moves in simulated time: during the test
the control loop ran at ≈ 68 Hz (`/joint_states` rate in the CSV), each cycle advances the simulation by exactly 10 ms,
so 1.07 s of wall time were ≈ 0.69 s of simulated time (0.05 × 0.69 = 0.0345 rad). The joint reaches the commanded
velocity within one cycle (MuJoCo, 150 N·m motor). Limitation: the simulated joints track almost ideally; the test
shows that the command path works, not realistic robot dynamics.

### Joint trajectory

Procedure (`run_test.py trajectory`): from home through 3 configurations (offsets of ±0.15 rad / ±0.075 rad around
home, every joint moves) and back to home, 3 s per segment, zero velocity at every waypoint. Declared tolerances:
|desired − measured| ≤ 0.1 rad along the path, ≤ 0.01 rad at the end (the JTC constraints). Reported: action result,
max and RMS error per joint, final error.

Results (`results/trajectory_20261201_211821/`, 830 `controller_state` samples): action result **SUCCESSFUL**
(error_code 0).

| Joint | max \|err\| [rad] | RMS err [rad] | final err [rad] |
|-------|---------------|---------------|-----------------|
| shoulder_pan_joint  | 0.00637 | 0.00421 | −0.00015 |
| shoulder_lift_joint | 0.00319 | 0.00211 | −0.00008 |
| elbow_joint         | 0.00920 | 0.00394 | +0.00008 |
| wrist_1_joint       | 0.01226 | 0.00515 | −0.00015 |
| wrist_2_joint       | 0.00637 | 0.00421 | −0.00015 |
| wrist_3_joint       | 0.01226 | 0.00515 | −0.00015 |

All errors are below the declared 0.1 rad (path) and 0.01 rad (final). Max error 0.0123 rad = 0.70°.

![tracking](results/trajectory_20261201_211821/tracking.png)

Interpretation: the measured position is the desired position **delayed by 5 control cycles** (best cross-correlation
shift); after removing the delay the residual RMS is 0.0001-0.0003 rad. The error is therefore proportional to the
desired velocity, which is why joints with the same offset profile (pan/wrist_2, wrist_1/wrist_3) show identical
numbers. The delay comes from the CoppeliaSim joint position controller following the target. Limitation: a large and
fast move can exceed the 0.1 rad path tolerance - an 8 s move from a far-away pose was aborted by the JTC with
`State tolerances failed for joint 3: Position Error: -0.103077` (2026-12-01), as designed.

### Cartesian targets and marker

_TODO_

### Controller switching

Procedure (`run_test.py switch`): arm still under the JTC; switch to `forward_velocity_controller` (zero command), hold
2 s, switch back to the JTC, hold 2 s; controller states are listed after each switch. Declared tolerance: no
unintended motion, |q − q_before| ≤ 0.002 rad per joint during 2 s after each switch. Joint -> Cartesian -> joint:
_TODO with the Cartesian controller._ Rejection of an invalid combination: see
[Controllers](#controllers-selection-and-switching).

Results (`results/switch_20261201_211844/`):

| Switch | max \|q − q_before\| over the 6 joints, 2 s after the switch | Controller states afterwards |
|--------|------------------------------------------------------|------------------------------|
| JTC -> `forward_velocity_controller` | 0.00000 rad | FVC active, JTC inactive, JSB active |
| `forward_velocity_controller` -> JTC | 0.00000 rad | FVC inactive, JTC active, JSB active |

No unintended motion (tolerance 0.002 rad). Reason: on every switch the plugin sets the new controller's starting
command to "stay": `position_command` = measured position, `velocity_command` = 0
([Hardware interface](#hardware-interface)); the JTC also starts by holding its current state.

### Communication failure

| Case | Procedure | Result |
|------|-----------|--------|
| Stop pressed | Launch running (home pose, ≈ 98 Hz), press Stop in CoppeliaSim | One `FATAL ... read() failed: the simulation is no longer running (Stop pressed in CoppeliaSim?)`; the controller manager moves `asg1_cell` to **unconfigured**, all command interfaces **[unavailable]** (`ros2 control list_hardware_components`) -> no controller can send commands |
| Simulator quit **during motion** | `run_test.py trajectory` running, CoppeliaSim quit (⌘Q) ≈ 5 s into the trajectory (`results/trajectory_20261201_220244/`) | Last measured motion at t = 5.77 s; the control loop then waits the 1.0 s timeout (no `/joint_states` between 5.77 and 6.77 s) and the plugin logs `FATAL ... write() failed: no answer within 1000 ms`; the component goes **unconfigured**, interfaces **[unavailable]**. In Humble the controllers stay *active*: `joint_state_broadcaster` keeps publishing the **last (stale) values**, and the JTC, seeing the measured position frozen while the desired one advances, aborts the goal at t = 8.09 s with `Aborted due to path tolerance violation` (error_code −4, position error −0.1005 rad > 0.1 rad) - a second, independent detection. No command reaches the (gone) simulator. |
| Simulator quit | Launch running, quit CoppeliaSim (⌘Q) | After 1 s: one `FATAL ... write() failed: no answer within 1000 ms`; component **unconfigured**, interfaces **[unavailable]**; no freeze; Ctrl+C shuts the launch down without errors |
| Simulator not running at start | Start the launch with CoppeliaSim closed | After 1 s: `FATAL ... Cannot reach CoppeliaSim at 192.168.64.1:23000 ... no answer within 1000 ms`; Humble's `ControllerManager` then throws `Failed to set the initial state of the component : asg1_cell to active` and the process exits (SIGABRT from the uncaught exception, Humble behaviour) - no endless wait. The launch respawns the controller manager every 3 s, so it connects as soon as CoppeliaSim is up |

Detection time ≤ `timeout` (1.0 s) for a dead simulator, one cycle for a stopped simulation. Recovery requires
restarting CoppeliaSim and the launch. Limitations: during the timeout the control loop is blocked for 1.0 s (no
commands, no state updates); after the failure `/joint_states` (and RViz) show the last known pose, so the failure is
visible only in the log and in `ros2 control list_hardware_components`.

![failure during motion](results/trajectory_20261201_220244/positions.png)

### Repeatability

Procedure: stop the launch, close and reopen the scene in CoppeliaSim (no edits to sources or scene scripts), start the
launch again, run `run_test.py startup` and `run_test.py trajectory`, and compare with the first run. Declared
tolerance: the same home pose (≤ 0.001 rad) and trajectory errors within ±0.002 rad of the first run.

Results (second run after closing/reopening the scene and restarting the launch, no edits:
`results/startup_20261201_220158/`, `results/trajectory_20261201_220212/`):

| Quantity | Run 1 | Run 2 | \|Difference\| |
|----------|-------|-------|--------------|
| Home pose, max \|measured − YAML\| | 0.000000 rad | 0.000000 rad | 0 |
| TF `world -> tool0` | (0.2533, 0.1448, 1.2940) m | (0.2533, 0.1448, 1.2940) m | 0 |
| Trajectory action result | SUCCESSFUL | SUCCESSFUL | - |
| max err shoulder_pan / lift / elbow [rad] | 0.00637 / 0.00319 / 0.00920 | 0.00622 / 0.00311 / 0.00921 | ≤ 0.00015 |
| max err wrist_1 / 2 / 3 [rad] | 0.01226 / 0.00637 / 0.01226 | 0.01228 / 0.00622 / 0.01228 | ≤ 0.00015 |
| RMS err, all joints [rad] | 0.00211-0.00515 | 0.00209-0.00512 | ≤ 0.00004 |
| final err, all joints [rad] | ≤ 0.00015 | ≤ 0.00011 | ≤ 0.00004 |

Repeatable within the declared ±0.002 rad (differences ≤ 0.00015 rad, explained by the slightly different loop rate
between runs).

### Compliance experiment

_TODO_

## Design discussion

### Start configuration (home pose)

Home pose `(−60, −120, 140, −110, 90, −30)°` for `shoulder_pan … wrist_3` (gripper pointing down).

- **Why this pose.** The UR5e hangs upside down at z = 1.79 m; the tabletop is at z = 0.866 m, x ∈ [−0.52, 0.50],
  y ∈ [−0.35, 0.45] m. Forward kinematics over all collision meshes gives the lowest point (finger tips) at z = 1.110
  m - 24.4 cm above the table - with the fingers at (0.254, 0.145) m, at least 0.25 m from every table edge. Elbow
  (140°) and `wrist_2` (90°) are away from their singular values, and the wrist is not on the `shoulder_pan` axis
  (shoulder singularity). The usual UR pose `(−90, −90, 90, −90, 90, 0)°` was rejected: only 5.3 cm of clearance and the
  fingers 3 cm past the table edge. `wrist_3` = −30° aligns the fingers with the table axes.
- **Defined once.** `config/initial_positions.yaml` (radians) is the only place with these numbers. `cell.urdf.xacro`
  loads it with `xacro.load_yaml` (argument `initial_positions_file`) and writes each value into the `initial_value` of
  the joint's position state interface in `cell.ros2_control.xacro`.
- **Used by ROS 2.** The hardware plugin reads `initial_value` from its `HardwareInfo`; mock hardware already starts
  from it.
- **Used by CoppeliaSim.** In `on_activate`, with the simulation stopped, the plugin sets every joint's position and
  position target in the scene from the same `initial_value`s, then starts the simulation. The `.ttt` does not need to
  store the pose (CoppeliaSim restores the saved scene on Stop). Controllers start from the measured state -> no jump on
  activation.
- The vendor `<ros2_control>` blocks are disabled (`generate_ros2_control_tag="false"` for UR,
  `include_ros2_control="false"` for Robotiq): they load real-robot drivers.

### Package structure

| Path                            | Content                                                                                                                                                       |
|---------------------------------|---------------------------------------------------------------------------------------------------------------------------------------------------------------|
| `urdf/cell.urdf.xacro`          | the cell: table + overhead mount, UR5e, Bota SensONE on `tool0`, Robotiq 2F-85 on `ft_wrench`                                                                 |
| `urdf/cell.ros2_control.xacro`  | own `<ros2_control>` block: 6 arm joints (cmd/state position + velocity), gripper knuckle (position), SensONE wrench sensor; plugin switch mock / CoppeliaSim |
| `urdf/cell_abs.urdf`            | generated URDF with absolute mesh paths, used only for the CoppeliaSim import                                                                                 |
| `src/coppeliasim_system.cpp`, `include/sdcr_assignment1/coppeliasim_system.hpp` | hardware interface plugin `CoppeliaSimSystem` |
| `sdcr_assignment1_plugins.xml`  | pluginlib description of the plugin |
| `scripts/run_test.py`, `scripts/plot_test.py` | validation tests (record CSV + summary) and plots |
| `results/`                      | test results: CSV, `summary.txt`, PNG plots |
| `coppeliasim/sdcr_io.lua`       | readable copy of the scene's customization script (batched I/O) |
| `config/initial_positions.yaml` | home pose (single source)                                                                                                                                     |
| `config/controllers.yaml`       | controller manager update rate and controllers                                                                                                                |
| `launch/mock.launch.py`         | ROS side on mock hardware                                                                                                                                     |
| `coppeliasim/scene.ttt`         | CoppeliaSim scene (MuJoCo)                                                                                                                                    |
| `rviz/config.rviz`              | RViz configuration (fixed frame `world`)                                                                                                                      |

Dependencies: `ur_description`, `robotiq_description`, `rokubimini_description`, `robot_support_description`,
`ros2_control`, `ros2_controllers`, `xacro`, `robot_state_publisher`, `rviz2`; for the plugin `hardware_interface`,
`pluginlib`, `rclcpp`, `rclcpp_lifecycle` and the CoppeliaSim ZeroMQ C++ client (`COPPELIASIM_ROOT_DIR` must be set).

### Time step

**Single source: the launch argument `update_rate`** (default 100 Hz):

```bash
ros2 launch sdcr_assignment1 mock.launch.py use_mock_hardware:=false update_rate:=50   # example: 50 Hz, dt 0.02 s
```

The launch file passes it (1) to the controller manager as its `update_rate` parameter (it is deliberately not in
`controllers.yaml`) and (2) to the xacro, where `cell.ros2_control.xacro` derives the plugin parameter
`time_step = 1 / update_rate`. In `on_activate` the plugin writes `time_step` into CoppeliaSim
(`sim.floatparam_simulation_time_step`, only possible while the simulation is stopped) and logs it
(`Simulation started from the home pose (dt = 0.0100 s, lockstep on)`). In lockstep every controller-manager cycle
performs exactly one `sim.step()`, so the physics step equals the control period by construction.

**Why the plugin cannot read the update rate on Humble.** The controller manager's `update_rate` is a parameter of the
controller-manager node; the hardware plugin only receives `HardwareInfo` parsed from the URDF `<ros2_control>` tag. On
Humble `HardwareInfo` has no field for the read/write rate (`rw_rate` was added in later distributions, together with
per-component rates), and `read()`/`write()` get a period but not the configured rate. So the value has to reach the
plugin through the URDF - which is why it is generated from the same launch argument instead of being written twice.

Measured: the real-time factor in CoppeliaSim with display disabled was 17.7 at dt = 1 ms (free-running, without
ROS); with the plugin in lockstep the rate is limited by the ZeroMQ round trips, see [Frequencies](#frequencies).

### Frequencies

_TODO: per-controller rates._ Measured `/joint_states` rate at 100 Hz nominal: ≈ 96 Hz (display off) / ≈ 93 Hz
(display on) with batched I/O and nothing else running; ≈ 60 Hz with per-joint remote calls (see
[Hardware interface](#hardware-interface)); **≈ 68 Hz while a test node records** (two more 100 Hz subscriptions in
the VM). Consequence (measured in [Direct joint commands](#direct-joint-commands)): with lockstep the simulation
advances 10 ms per cycle, so at 68 Hz simulated time runs at ≈ 0.69× wall time - a velocity commanded for 1 s of wall
time moves the joint for only ≈ 0.69 s of simulated time.

## Added and reused

- **Own:** `cell.urdf.xacro` (composition of the four description packages, joint `tool0_to_ft_mounting`),
  `cell.ros2_control.xacro`, `initial_positions.yaml`, `controllers.yaml`, `mock.launch.py`, the CoppeliaSim scene
  setup, `sdcr_io.lua`.
- **Adapted:** `CoppeliaSimSystem` is based on the course tutorial plugin `bubble_rob_control::BubbleRobSystem`
  ("BubbleRob through ros2_control", Part 5). Kept: class/lifecycle skeleton, parameter parsing (`host`, `port`,
  `time_step`, `lockstep`), ZeroMQ client setup, lockstep stepping, pluginlib export, CMake integration of the client.
  New: arm + gripper interface validation, position/velocity command interfaces and mode switching
  (`prepare/perform_command_mode_switch`), home pose from `initial_value`, wrench sensor, batched I/O through the scene
  script, removal of angle unwrapping (arm joints are not cyclic).
- **Reused:** description packages listed above.

## AI use

_Draft - to be completed and checked by the author before submission._
Tool: Claude (Anthropic), chat, used with the instructor's agreement. Purposes: explaining xacro, TF, `ros2_control` and
CoppeliaSim importer behaviour; interpreting error messages and simulation behaviour; suggesting experiments (time step,
masses, physics engine); a forward-kinematics script to check the home-pose clearance; drafting the home-pose wiring
(`initial_positions.yaml`, `cell.ros2_control.xacro`, `mock.launch.py`); drafting `controllers.yaml`, the test
scripts `run_test.py` / `plot_test.py`; drafting the hardware interface plugin
(`coppeliasim_system.cpp/.hpp`, adapted from the tutorial plugin), the batched-I/O script `sdcr_io.lua`, and the
structure and content of this README; finding a use-after-free bug (`n = n[0]` on a JSON value). All design decisions were made, and all code was reviewed, built and tested, by the author.
