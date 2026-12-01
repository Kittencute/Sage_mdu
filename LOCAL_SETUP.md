# SAGE local setup

This is the operational setup guide: prerequisites, build, target selection, startup/shutdown, recording, and troubleshooting. Use [README.md](README.md) to learn how to operate the running robots (Foxglove, missions, teleoperation, e-stop, and target inspection). For a specific hardware or subsystem procedure, use the linked [specialist guides](#detailed-guides).

## Requirements

For simulation, use a Linux host with Docker Engine and Compose, GNU Make, Python 3 with PyYAML, and `vcs` from vcstool (or a compatible `vcs` command). Gazebo GUI use also needs a working desktop/display. For NVIDIA graphics, follow [NVIDIA setup](docs/NVIDIA_SETUP.md). The first build downloads third-party sources and creates large build artifacts; ensure sufficient disk space.

The VS Code development container is for editing and code tools. Run the stack commands on the host. For ROS commands that need the running fleet environment, use `make shell` rather than the dev-container terminal.

## Primary simulation run

The main integrated workflow uses `sim-elevation-pc`: Gazebo and the TerraScout stack run on this PC, while the Jetson runs the elevation-mapping/perception launcher separately. This target now opens the Gazebo GUI and leaves recording off by default. Configure the PC IP/interface and matching Jetson Zenoh settings first; see the [Jetson migration checklist](docs/TerraScout_Jetson_Migration_Checklist.md). From the repository root on the PC:

```sh
make list
make render TARGET=sim-elevation-pc
make build TARGET=sim-elevation-pc
make up TARGET=sim-elevation-pc
```

The build imports pinned third-party sources, builds ROS packages, runs package tests, and builds PX4 SITL. It does not launch the stack. `make up` renders the selected target, saves a run record, then starts the containers in the foreground. Keep it open to see logs. Stop with Ctrl+C and wait for shutdown, or run `make down TARGET=sim-elevation-pc` in a second terminal. In another terminal, SSH to the Jetson and start `~/terrascout-elevation-yolo/start-terrascout-perception.sh` as described below.

| Command | Purpose |
| --- | --- |
| `make list` | Show available targets |
| `make render TARGET=sim-elevation-pc` | Generate configuration without starting the stack |
| `make build TARGET=sim-elevation-pc` | Build and test the primary distributed simulation workspace |
| `make up TARGET=sim-elevation-pc` | Start Gazebo and the TerraScout fleet on this PC |
| `make logs TARGET=sim-elevation-pc` | Follow logs |
| `make shell TARGET=sim-elevation-pc SERVICE=unit-terrascout1` | Open a shell in the robot container |
| `make down TARGET=sim-elevation-pc` | Stop the fleet |

Use the same `TARGET` for related commands. Target definitions are in `src/fleet_config/fleet_config/targets.py`. Do not build physical and simulation modes into the same `build/` and `install/` directories; follow the build error's instructions before switching modes.

## Targets and operating a mission

`sim-elevation-pc` is the main integrated PC–Jetson simulation and needs the PC's current network settings; Gazebo GUI is enabled, recording is disabled. `sim` is the all-local simulation; `sim-record` enables recording for the all-local simulation. Select `sim-record` when you specifically need a bag; recording is not automatically enabled for `sim-elevation-pc`. Physical targets need hardware configuration and must not be treated as simulation targets. Check `make list` and `targets.py` for the current target list and options.

Start the stack, then open a second host terminal for the mission menu:

```sh
python3 src/terrascout_mission_tester/terrascout_menu.py
```

The menu sends preset routes, edits waypoints, sets or navigates Home, inspects mission state, manages keepouts, and suspends/resumes missions. Presets are in `src/terrascout_mission_tester/waypoints.json`; verify coordinates before sending. A client-started message is not proof of mission acceptance or success: check mission state and logs. Localization fault injection is for simulation only.

Connect Foxglove Studio to the address shown in the rendered target/run output. The local simulation commonly uses `ws://127.0.0.1:8765` for TerraScout. Use the generated layout under `.sage/render/<target>.<instance>/layouts/`.

## Record and process a mission

Recording is disabled in both `sim` and the primary `sim-elevation-pc`; choose `sim-record` for the all-local recording workflow, or explicitly configure recording for another target if that deployment requires it. Start the recording target with:

```sh
make build TARGET=sim-record
make up TARGET=sim-record
```

Run the mission, then stop normally so the recorder can write bag metadata. Recordings are under `.sage/run/<instance>/recordings/`; completed runs are archived under `runs/<run-id>/recordings/`.

Host-side processing needs generated ROS messages. Build this overlay once after cloning or changing `fleet_interfaces`:

```sh
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src/fleet_interfaces \
  --build-base build/host_interfaces \
  --install-base install/host_interfaces
```

Then process the newest completed bag:

```sh
source /opt/ros/jazzy/setup.bash
source install/host_interfaces/setup.bash
python3 src/terrascout_navigation/terrascout_navigation/scripts/process_mission_recording.py --headless
```

Pass `--bag /absolute/path/to/rosbag_directory` to select a bag explicitly; add `--show-trajectory` to open the trajectory plot. Do not source top-level `install/setup.bash` for host-side processing: it may contain container-only paths. Trajectory comparison measures relative drift after first-pose alignment, not absolute localization accuracy. Simulation scoring is not proof of physical performance.

## PC–Jetson and physical setup

For distributed simulation, configure the PC's current IP/interface and make the ROS domain and Zenoh endpoint agree with the Jetson. SSH administers the Jetson; Zenoh transports ROS data. Follow the [PC–Jetson migration checklist](docs/TerraScout_Jetson_Migration_Checklist.md) and verify addresses on the actual machines.

### SSH to the Jetson or physical NUC

SSH is for logging into a machine to inspect it or start/stop its local services. It is **not** the ROS topic transport: the configured Zenoh connection carries ROS data between machines. Run this from a terminal on a machine that can reach the robot network. For the current TerraScout Jetson perception setup:

```sh
ssh terrascout1@10.132.134.79
cd ~/terrascout-elevation-yolo
./start-terrascout-perception.sh
```

After connecting, those commands run on the Jetson. The IP, login, workspace, and script are specific to the current setup; verify them if the device or network changes. To check the Jetson's current address after logging in:

```sh
ip -4 addr
```

For distributed simulation, run `make render/build/up TARGET=sim-elevation-pc` on the simulation PC, not in the Jetson session. To SSH to the NUC, use `ssh <nuc-user>@<nuc-ip>` with the NUC's configured account and current network address; these vary by installation. For physical operation, see the [physical integration overview](docs/PHYSICAL_INTEGRATION_OVERVIEW.md) and [physical NUC–Jetson topic boundary](docs/PHYSICAL_NUC_JETSON_BOUNDARY.md). Do not copy the Jetson address as the NUC address.

For physical configuration, use the [physical integration overview](docs/PHYSICAL_INTEGRATION_OVERVIEW.md), [NUC–Jetson topic boundary](docs/PHYSICAL_NUC_JETSON_BOUNDARY.md), and the relevant component guides. Store site-specific configuration in the appropriate local site file; do not commit credentials. Physical operation requires hardware validation and approved safety procedures.

## Guides in `docs/`

This index links every Markdown guide currently in `docs/`. Use the setup-oriented guides for machine and hardware preparation; the subsystem references explain configuration and behavior when troubleshooting or modifying a component.

| Guide | When to use it |
| --- | --- |
| [NVIDIA setup](docs/NVIDIA_SETUP.md) | Configure NVIDIA drivers, Docker GPU support, or Gazebo graphics. |
| [Nav2 CPU fix](docs/NAV2_CPU_FIX.md) | Diagnose or work around MPPI compatibility on older CPUs. |
| [FAST-LIO2 URDF integration](docs/FASTLIO2_URDF_integration.md) | Derive LiDAR/IMU extrinsics from the robot description. |
| [LiDAR self-filtering](docs/URDF-Based_LiDAR_self_filtering.md) | Understand robot geometry and point-cloud filtering. |
| [GNSS alignment reference](docs/GNSS_ALIGNMENT_REFERENCE.md) | Configure or investigate GNSS/FAST-LIO2/Fixposition alignment, frames, and limits. |
| [TerraScout specification](docs/TerraScout_full_specification.md) | Look up TerraScout system and hardware specifications. |
| [Jetson migration checklist](docs/TerraScout_Jetson_Migration_Checklist.md) | Set up and verify distributed PC–Jetson simulation. |
| [Physical integration overview](docs/PHYSICAL_INTEGRATION_OVERVIEW.md) | Review physical architecture, limitations, and validation status. |
| [Physical NUC–Jetson boundary](docs/PHYSICAL_NUC_JETSON_BOUNDARY.md) | Check which ROS topics are exchanged between physical computers. |

### Component guides under `src/`

Some substantial features are documented beside their ROS packages rather than in `docs/`. These are useful component references, but verify their commands and status against current targets before following them; package-level guides may describe earlier project configurations.

| Guide | When to use it |
| --- | --- |
| [2D perception / YOLO package guide](src/s_perception_2d/README.md) | Camera image input, YOLO detector, detection topics, annotated images, logging, and testing workflows. |
| [YOLO model notes](src/s_perception_2d/models/README.md) | Model classes, training/evaluation metrics, and confidence filtering notes. |
| [2D perception source package](src/s_perception_2d/) | Package configuration, launch files, detector implementation, and tests. |
| [Mission tester package](src/terrascout_mission_tester/) | Mission menu, route presets, and mission evaluation tools. |

## Run records and troubleshooting

Each `make up` creates `runs/<timestamp>-<target>.<instance>/`, containing rendered configuration, source revision/changes, Compose output, and unit state/logs. The active run is linked under `.sage/run/<instance>/`.

- **Missing `install/setup.bash`:** build the selected target in this checkout before starting it.
- **GUI does not open:** check host display access, the target's GUI setting, and graphics configuration; see [NVIDIA setup](docs/NVIDIA_SETUP.md).
- **Build fails after switching physical/simulation modes:** do not mix install trees; follow the build error's clean/rebuild guidance.
- **Robot does not move or mission fails:** inspect mission state, controller/Collision Monitor logs, sensor freshness, and rendered configuration. Verify behavior in simulation before hardware use.

SAGE is fail-stop: if a required process exits, Compose stops the project. Processes are not automatically restarted.
