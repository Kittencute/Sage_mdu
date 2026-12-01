# SAGE

[![CI](https://github.com/SLaRCLabs/sage/actions/workflows/ci.yml/badge.svg)](https://github.com/SLaRCLabs/sage/actions/workflows/ci.yml)

Fleet management for ground and aerial robots on ROS 2 Jazzy.

SAGE brings together robot definitions, sensor and localization processes, mapping inputs, Nav2, mission execution, simulation, and operator tools. Each fleet target is rendered from a Python definition into containerized units; Zenoh connects configured units and the station. The repository includes TerraScout and AeroScout code, but **the current `sim` target starts TerraScout only**. Check [targets.py](src/fleet_config/fleet_config/targets.py) before assuming a robot or feature is enabled for a target.

**Status and safety:** SAGE is research software. Simulation and automated tests are useful development evidence, not proof of hardware readiness. Consult the [physical integration overview](docs/PHYSICAL_INTEGRATION_OVERVIEW.md) for current physical-system limits and validation status. Do not operate hardware without approved safety procedures.

## How the system fits together

SAGE assembles different ROS 2 processes for each target. The main integrated development workflow is `sim-elevation-pc`, with Gazebo on the PC and elevation mapping/perception services started separately on the Jetson. The all-local `sim` target remains available. Target-specific rendering determines which sensors and offloaded services actually run.

```mermaid
flowchart LR
	Sim[Gazebo sensors and simulated world] --> Camera[Camera RGB image]
	Sim --> Lidar[LiDAR point cloud]
	Lidar --> Filter[URDF-based LiDAR filter]
	Filter -->|Filtered cloud + TF over Zenoh| JetsonMap[Jetson elevation_mapping_cupy]
	Camera -->|RGB image over Zenoh| JetsonYolo[Jetson YOLO detector]
	JetsonMap -->|Elevation GridMap over Zenoh| Nav[PC Nav2 costmaps and controller]
	JetsonYolo -->|2D detections + annotated image over Zenoh| ObjectLoc[PC object localization / tracking]
	Sim --> Localization[FAST-LIO2 / simulated GNSS and pose]
	Localization --> Nav
	Filter --> Ground[Ground segmentation and obstacle data]
	Ground --> Nav
	ObjectLoc --> Mission[Mission and keepout management]
	Nav --> Mission
	Mission --> Drive[Velocity control / simulated robot]
```

- **Jetson perception and elevation mapping:** in `sim-elevation-pc`, camera RGB is sent to Jetson YOLO inference and filtered LiDAR plus TF are sent to `elevation_mapping_cupy`. YOLO detections and annotated images return to the PC; the elevation `GridMap` returns to Nav2's costmaps. The PC object-localization/tracking process consumes returned detections where configured. These inter-machine links use the configured Zenoh boundary. See the [2D perception guide](src/s_perception_2d/README.md), [model notes](src/s_perception_2d/models/README.md), and [Jetson migration checklist](docs/TerraScout_Jetson_Migration_Checklist.md).
- **Localization and navigation:** LiDAR filtering uses robot geometry from the URDF; FAST-LIO2 and GNSS-related processes provide localization inputs; Nav2 plans and controls motion while collision monitoring limits unsafe commands. See the [LiDAR self-filter guide](docs/URDF-Based_LiDAR_self_filtering.md), [FAST-LIO2 integration](docs/FASTLIO2_URDF_integration.md), and [GNSS alignment reference](docs/GNSS_ALIGNMENT_REFERENCE.md).
- **Mapping and distributed execution:** `sim-elevation-pc` is the distributed PC–Jetson workflow shown above; the all-local `sim` target does not start Jetson mapping or inference. See the [Jetson migration checklist](docs/TerraScout_Jetson_Migration_Checklist.md).
- **Missions:** the mission server translates destinations into Nav2 goals; keepout management publishes obstacle/zone data that can affect planning. See the [mission tester package](src/terrascout_mission_tester/) for operator tooling and [LOCAL_SETUP.md](LOCAL_SETUP.md) for bringing up targets.

Treat this as a conceptual map, not a guarantee that every stream is enabled or physically validated. Check the [target definitions](src/fleet_config/fleet_config/targets.py) and rendered configuration for the selected deployment.

## Set up and start

Use [LOCAL_SETUP.md](LOCAL_SETUP.md) as the canonical guide for host prerequisites, building, choosing a target, starting/stopping the fleet, and processing recordings. It covers the host/dev-container distinction and the commands needed to bring up the stack. For graphics-specific setup, see [NVIDIA setup](docs/NVIDIA_SETUP.md).

## Usage

### Start and stop

Follow the start/stop sequence in [LOCAL_SETUP.md](LOCAL_SETUP.md#primary-simulation-run). The main `sim-elevation-pc` target starts Gazebo with its GUI on this PC and the TerraScout/world/station services; start the Jetson perception/mapping stack separately using the documented SSH command. Recording is off by default. The all-local `sim` target remains available and does not start an AeroScout. SAGE is fail-stop: if a required process exits, Compose stops the project.

### Watch in Foxglove

In [Foxglove](https://foxglove.dev), choose **Open connection → Foxglove WebSocket**, enter the TerraScout address (normally `ws://127.0.0.1:8765` for local instance 1), and import the matching generated layout from `.sage/render/<target>.<instance>/layouts/`. Use the connection address and layout generated for the target you actually started; other unit ports can vary with instance and fleet composition.

For the local `sim` target, the default connections are:

| Unit | Foxglove WebSocket | Layouts |
| --- | --- | --- |
| TerraScout | `ws://127.0.0.1:8765` | `.sage/render/sim.1/layouts/` |
| AeroScout | `ws://127.0.0.1:8766` | `.sage/render/sim.1/layouts/` |
| Station | `ws://127.0.0.1:8767` | `.sage/render/sim.1/layouts/` |

In Foxglove, choose **Open connection → Foxglove WebSocket**, enter the unit's URL, then import that unit's layout from the generated layouts directory. For other targets or SAGE instances, use the matching `.sage/render/<target>.<instance>/layouts/` directory and the addresses rendered for that deployment.

### Open a shell in a unit

```sh
make shell TARGET=sim-elevation-pc SERVICE=unit-terrascout1
```

Run ROS commands that need the live fleet from this container shell. The VS Code development container is for editing and code intelligence; it does not join the fleet network. See [LOCAL_SETUP.md](LOCAL_SETUP.md) for how to build and start the environment.

### Send a mission

For the current ground-robot simulation, use the mission menu from a second **host** terminal:

```sh
python3 src/terrascout_mission_tester/terrascout_menu.py
```

It provides route presets and waypoint editing, Home, mission state, keepouts, and suspend/resume. Review waypoint coordinates in `src/terrascout_mission_tester/waypoints.json` before sending. A client-started message is not proof the mission was accepted or completed; check mission state in Foxglove and the unit logs.

The CLI is also available inside the robot shell. It accepts GPS waypoints as `lat,lon[,altitude_agl]`; use coordinates appropriate to the selected target and inspect current options with:

```sh
ros2 run fleet_common send_mission.py --help
```

The CLI supports ordered missions (default), optional unordered ordering, Home, and mission management. Unordered ordering uses straight-line distance; it does not guarantee a reachable Nav2 route. Do not copy coordinates from old examples without checking the active datum and simulation world.

### Take over and hand back

Driving from the Foxglove Teleop panel puts the TerraScout in manual control and aborts its active mission. When ready to resume, request autonomy from the robot shell:

```sh
ros2 service call /terrascout1/resume_autonomy std_srvs/srv/Trigger
```

Resume requires healthy localization/navigation and a fresh path. Check the returned service response and mission state; do not assume autonomy resumed just because the request was sent.

### Soft e-stop

The topic below tests the **software** stop. It is not a physical emergency stop and does not replace the robot's hardware safety controls. Test only in a controlled simulation or under the approved test procedure.

```sh
ros2 topic pub --once /terrascout1/estop std_msgs/msg/Bool "{data: true}"
ros2 topic pub --once /terrascout1/estop std_msgs/msg/Bool "{data: false}"
ros2 service call /terrascout1/resume_autonomy std_srvs/srv/Trigger
```

### Inspect a target

Render a target to see the configuration that will be launched, then inspect ROS parameters in a running unit:

```sh
make render TARGET=sim-elevation-pc
make shell TARGET=sim-elevation-pc SERVICE=unit-terrascout1
ros2 param describe /terrascout1/mission_server max_leg_length_m
```

Rendered files are written to `.sage/render/<target>.<instance>/`. Target definitions live in [targets.py](src/fleet_config/fleet_config/targets.py).

### Record and evaluate a run

Recording is disabled by default in `sim` and `sim-elevation-pc`. Use `sim-record` for a recorded all-local simulation, or follow [LOCAL_SETUP.md](LOCAL_SETUP.md#record-and-process-a-mission) for recording details:

```sh
make build TARGET=sim-record
make up TARGET=sim-record
```

Stop normally so the recorder can finalize the bag. Recordings are stored under `.sage/run/<instance>/recordings/` and archived with completed runs. To process a bag on the host, first build the `install/host_interfaces` overlay as described in [LOCAL_SETUP.md](LOCAL_SETUP.md#record-and-process-a-mission), then run the processor from the workspace root. Trajectory comparison measures relative drift after first-pose alignment; it is not absolute localization accuracy. Simulation scoring is not proof of physical performance.

## Development

Develop in the VS Code dev container, which provides the project tools and code intelligence. Reopen the repository using **Dev Containers: Reopen in Container**. Keep `make build`, `make up`, `make down`, and `make shell` on the host. The dev container does not join the fleet's Zenoh network, so ROS commands there cannot inspect live units; use a host terminal or `make shell`.

## Configuration and hardware

Physical robots read site-specific values from `site.yaml` in the repository root. Start from the example file and configure it for the actual site:

```sh
cp src/fleet_config/site.example.yaml site.yaml
make build TARGET=terrascout1
```

Do not commit credentials or machine-specific network values. Before the first drive, set the command timeout of every CubeMars motor in its configuration tool. A successful build is not authorization or proof of readiness to drive. See the [physical integration overview](docs/PHYSICAL_INTEGRATION_OVERVIEW.md) and [physical NUC–Jetson boundary](docs/PHYSICAL_NUC_JETSON_BOUNDARY.md).

## Project layout

| Path | Contents |
| --- | --- |
| `src/fleet_config/fleet_config/classes/` | Processes and configuration for each robot/unit class |
| `src/fleet_config/fleet_config/targets.py` | Runnable fleet targets |
| `third_party.repos`, `patches/` | Pinned third-party sources and local patches |
| `docs/` | Hardware and software setup guides and subsystem references |
| `runs/` | Rendered configuration, source snapshot, and logs for each run |

## Detailed guides

| Guide | Subject |
| --- | --- |
| [Local setup](LOCAL_SETUP.md) | Host prerequisites, build/run commands, recordings, troubleshooting |
| [NVIDIA setup](docs/NVIDIA_SETUP.md) | NVIDIA driver, Docker GPU support, Gazebo |
| [Nav2 CPU fix](docs/NAV2_CPU_FIX.md) | MPPI compatibility on older CPUs |
| [FAST-LIO2 URDF integration](docs/FASTLIO2_URDF_integration.md) | LiDAR/IMU extrinsics from robot description |
| [LiDAR self-filtering](docs/URDF-Based_LiDAR_self_filtering.md) | Robot geometry and point-cloud filtering |
| [GNSS alignment](docs/GNSS_ALIGNMENT_REFERENCE.md) | FAST-LIO2 and Fixposition alignment behavior and parameters |
| [TerraScout specification](docs/TerraScout_full_specification.md) | Robot and system specification |
| [Jetson migration checklist](docs/TerraScout_Jetson_Migration_Checklist.md) | Distributed PC–Jetson setup and verification |
| [Physical integration overview](docs/PHYSICAL_INTEGRATION_OVERVIEW.md) | Hardware architecture, limits, and validation status |
| [Physical NUC–Jetson boundary](docs/PHYSICAL_NUC_JETSON_BOUNDARY.md) | ROS topics exchanged between physical computers |
| [2D perception / YOLO package guide](src/s_perception_2d/README.md) | Camera input, object detection, topics, output images, logging, and tests |
| [YOLO model notes](src/s_perception_2d/models/README.md) | Model classes and recorded evaluation metrics |
| [Mission tester package](src/terrascout_mission_tester/) | Mission menu, route presets, and evaluation tools |

## Troubleshooting and run records

Each `make up` writes a record to `runs/<time>-<target>.<instance>/` containing the rendered configuration, commit and working-tree state, image IDs, Compose log, and unit state/logs. `.sage/run/<instance>/` points to the active run.

- **Missing `install/setup.bash`:** build the selected target in this checkout before starting it.
- **Gazebo window does not open:** check the target's GUI setting, host display access, and graphics configuration; see [NVIDIA setup](docs/NVIDIA_SETUP.md).
- **Build fails after switching between physical and simulation targets:** do not mix the install trees; follow the build error's clean/rebuild guidance.
- **Mission does not progress:** inspect mission state, controller and Collision Monitor logs, sensor freshness, and the rendered target configuration. Reproduce and validate changes in simulation before hardware use.

## Citation

See [CITATION.cff](CITATION.cff).

## Maintainer

Emil Persson, Mälardalen University, [emil.persson@mdu.se](mailto:emil.persson@mdu.se)

## License

MIT © Emil Persson. Third-party components and their licenses are listed in [THIRD_PARTY_NOTICES](THIRD_PARTY_NOTICES).
