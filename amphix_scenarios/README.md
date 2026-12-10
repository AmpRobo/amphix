# amphix_scenarios

Example AmphiX scenarios with their meshes and textures, taken from [bvibhav/stonefish_bluerov2](https://github.com/bvibhav/stonefish_bluerov2) by Vibhav Bharti (Apache-2.0).

| Scenario | Contents |
|---|---|
| `bluerov2_tank.scn` | BlueROV2 in a wave tank (default) |
| `bluerov2_test.scn` | BlueROV2 test scene |
| `bluerov2_farm.scn` | BlueROV2 in a wind farm (uses `turbine1.scn`) |
| `bluerov2_turbine.scn` | BlueROV2 next to a wind turbine |
| `bluesim.scn` | BlueROV2 and BlueBoat together |
| `blueboat_sea.scn` | Sonobot surface vehicle at sea |
| `asr_sdm_test.scn` | asr_sdm screw-drive snake robot on dry ground |
| `asr_sdm_water.scn` | asr_sdm on a seabed 3 m below the surface |

`bluerov2.scn`, `blueboat.scn`, `sonobot.scn`, `turbine1.scn`, `turbine2.scn` and `asr_sdm.scn` are vehicle and object definitions included by the scenes above; they cannot be launched on their own.

## Usage

```bash
ros2 launch amphix_scenarios scenario.launch.py scenario:=bluerov2_tank.scn
```

Launch arguments: `scenario`, `simulation_rate`, `window_res_x`, `window_res_y`, `rendering_quality`.

Paths in the scenarios are resolved with `$(find amphix_scenarios)`, and mesh paths are relative to `data/`.

## Changes from the original

- `stonefish_bluerov2` package references were renamed to `amphix_scenarios`.
- The original launch files and the ArduSub SITL bridge (`ardusim_patch.py`) were not included; `scenario.launch.py` starts the AmphiX simulator only.
- Ported from the Stonefish v1.3 syntax to AmphiX (Stonefish 1.6):
  - Thrusters: `<specs thrust_coeff torque_coeff max_rpm inverted>` became `<specs max_setpoint inverted_setpoint normalized_setpoint>` with `max_setpoint` in rad/s, plus `<rotor_dynamics type="zero_order"/>` and a `fluid_dynamics` thrust model using the original coefficients. Setpoints stay normalized to [-1, 1].
  - The `ins` sensor in `bluerov2.scn` is commented out, because the 1.6 parser has no INS sensor. The `/bluerov2/INS` topic is no longer published.
  - `mtllib`/`usemtl` lines that pointed to missing `.mtl` files were commented out in 7 OBJ files under `data/`, because the 1.6 OBJ loader aborts on a missing material library.

All six top-level scenes load and run in `amphix_simulator`. The `*_nogpu` simulator cannot load them, because they contain cameras.

## asr_sdm

`asr_sdm.scn` and the OBJ meshes the simulator uses (visual meshes converted from the STLs, plus low-poly physical meshes under `meshes/physical/`) are generated at build time from the URDF in `data/asr_sdm/urdf/` (copied from `asr_sdm_robo`) and its STL meshes, by `tools/asr_sdm_urdf2scn.py`. They are not in the source tree: `colcon build` writes them to the build directory and installs them, so edit the URDF, STLs or script, not the generated files. The build needs `xacro`, `python3-numpy` and `python3-scipy`. The URDF and its STL meshes stay usable for RViz.

- 4 segments, 6 body joints and 8 screw rotors, with the URDF's masses, inertias, joint limits, efforts and velocities.
- Mass properties in the copied URDF were replaced (2026-12-09): 1.7 kg per segment (body + 2 rotors, split by cylinder volume) and 0.5 kg per joint group (A + cross + B, split 0.105:0.020:0.105), 8.3 kg in total. Inertias are those of solid uniform cylinders of each part's size; centres of mass are the original CAD values. `asr_sdm_robo` itself still has the old values.
- Command the joints with `sensor_msgs/JointState` on `/asr_sdm/servo_setpoints`: `position` for body joints, `velocity` for rotors. Joint names carry the robot prefix, e.g. `asr_sdm/joint_joint_unit_a__joint_unit_cross__0`. Joint states are published on `/asr_sdm/joint_states`; odometry and IMU on `/asr_sdm/odometry` and `/asr_sdm/imu`.
- Screw propulsion is not modelled: spinning rotors only interact with the ground through contact friction.
- In water it is stable since a fix to multibody link velocities in `amphix_core` (2026-12-10; before it, moving joints made the robot diverge). It sinks and rests on the seabed (8.3 kg mass, ~2.93 kg displaced seawater); with joints swinging ±0.8 rad and all rotors at full speed it crawls along the seabed at roughly 0.1 m/s. `asr_sdm_water.scn` starts it 2.5 m deep, above a seabed at 3 m; `asr_sdm_test.scn` has no ocean.
- The body servos are limited to 4 N·m (XM430-W350). With the current masses that is not enough to lift the rear of the body, so joints that bend against gravity stop short of their setpoint.

```bash
ros2 launch amphix_scenarios scenario.launch.py scenario:=asr_sdm_test.scn
```

```bash
ros2 launch amphix_scenarios scenario.launch.py scenario:=asr_sdm_water.scn
```

### Joints

Segments are numbered 0–3 from head to tail; segment 0 is fixed to `base_link`, head facing +X. Each segment has a body and two screw rotors (`continuous` joints about the segment's local z axis). Between consecutive segments sits a joint group A → Cross → B: A is fixed to the front segment, A→Cross and Cross→B are two servo-driven `revolute` joints with orthogonal axes (a universal joint), and B is fixed to the rear segment.

`/asr_sdm/joint_states` is a `sensor_msgs/JointState` with all 14 joints. For each one, `position` is the joint angle (rad; accumulated angle for rotors), `velocity` the measured angular velocity (rad/s, not the setpoint) and `effort` the motor torque (N·m). The arrays follow the actuator order in the generated `asr_sdm.scn`:

| Index | Joint (after the `asr_sdm/` prefix) | Meaning | Control |
|---|---|---|---|
| 0 | `joint_joint_unit_a__joint_unit_cross__0` | Segment 0–1, servo 1 (A→Cross) | position |
| 1 | `joint_joint_unit_cross__joint_unit_b__0` | Segment 0–1, servo 2 (Cross→B) | position |
| 2 | `joint_joint_unit_a__joint_unit_cross__1` | Segment 1–2, servo 1 | position |
| 3 | `joint_joint_unit_cross__joint_unit_b__1` | Segment 1–2, servo 2 | position |
| 4 | `joint_joint_unit_a__joint_unit_cross__2` | Segment 2–3, servo 1 | position |
| 5 | `joint_joint_unit_cross__joint_unit_b__2` | Segment 2–3, servo 2 | position |
| 6 | `joint_screwdrive_segment_0__screw_rotor_left_0__0` | Segment 0 (head), left rotor | velocity |
| 7 | `joint_screwdrive_segment_0__screw_rotor_right_0__0` | Segment 0 (head), right rotor | velocity |
| 8 | `joint_screwdrive_segment_0__screw_rotor_left_0__1` | Segment 1, left rotor | velocity |
| 9 | `joint_screwdrive_segment_0__screw_rotor_right_0__1` | Segment 1, right rotor | velocity |
| 10 | `joint_screwdrive_segment_0__screw_rotor_left_0__2` | Segment 2, left rotor | velocity |
| 11 | `joint_screwdrive_segment_0__screw_rotor_right_0__2` | Segment 2, right rotor | velocity |
| 12 | `joint_screwdrive_segment_0__screw_rotor_left_0__3` | Segment 3 (tail), left rotor | velocity |
| 13 | `joint_screwdrive_segment_0__screw_rotor_right_0__3` | Segment 3 (tail), right rotor | velocity |

The trailing `__N` is the segment (or joint group) index; the `segment_0`/`_0` in the middle of the names is left over from the CAD naming and is the same for every segment.

| Joints | Limits |
|---|---|
| Body servos (0–5), XM430-W350 | ±1 rad, 4 N·m, 4.82 rad/s |
| Screw rotors (6–13) | 20.94 rad/s (200 rpm), 0.1 N·m — placeholder values, no motor model yet |

Match joints by `name`, not by index: the order changes if the generator emits actuators in a different order. Which servo of a group is pitch and which is yaw depends on the `origin rpy` of the two revolute joints in the URDF and is not stated here.
