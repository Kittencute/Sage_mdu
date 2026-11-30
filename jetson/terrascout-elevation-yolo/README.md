# TerraScout Jetson Perception Integration

This directory contains the Jetson-side software for
TerraScout's elevation mapping, OAK-D Pro camera,
and GPU-accelerated YOLO object detection.

The integration supports two configurations:

- Simulation (`sim-elevation-pc`)
- Physical TerraScout (`terrascout-physical`)

The physical configuration is separate from the simulation
configuration to preserve the previously working simulation setup.

## Architecture

### Jetson

- NVIDIA Jetson Orin
- ROS 2 Jazzy
- Zenoh (`rmw_zenoh_cpp`)
- Elevation Mapping CuPy
- OAK-D Pro RGB-D camera (physical configuration)
- Ultralytics YOLO running on CUDA

### NUC

- ROS 2 Jazzy
- Zenoh fleet router
- Object localization and tracking
- FAST-LIO2 / Fixposition localization
- Nav2 navigation

The Jetson communicates with the NUC through Zenoh.

## Physical perception pipeline

OAK-D Pro publishes:

- `/terrascout1/oakd/rgb/image_raw`
- `/terrascout1/oakd/rgb/camera_info`
- `/terrascout1/oakd/rgbd/points`

The current physical camera configuration uses approximately
5 FPS and produces 640 × 400 RGB-D data.

The YOLO ROS adapter receives the RGB images and forwards
them to the CUDA inference service.

YOLO currently uses:

- Model: `best.pt`
- Inference image size: 1280
- Target inference rate: 5 FPS

The adapter publishes:

`/terrascout1/oakd/detections_2d`

Detection messages preserve the original camera timestamps.

## Starting simulation perception

On the Jetson:

```bash
cd ~/terrascout-elevation-yolo

./start-terrascout-perception.sh
```

This uses `.env.perception` and the original simulation
Compose configuration.

## Starting physical perception

On the Jetson:

```bash
cd ~/terrascout-elevation-yolo

PERCEPTION_ENV_FILE=.env.perception-physical \
  ./start-terrascout-perception.sh
```

This selects the physical configuration, including the
real OAK-D Pro camera driver.

The physical startup also launches elevation mapping.

The complete startup requires the NUC Zenoh router and
the necessary physical LiDAR and TF inputs.

Until the robot hardware is available, individual
services can be tested independently.

Do not run the legacy mapping startup simultaneously.

## Docker containers

The physical configuration includes three services:

1. `oakd` — OAK-D Pro ROS 2 camera driver
2. `yolo` — GPU inference service
3. `mapping` — elevation mapping and YOLO ROS adapter

The simulation configuration does not start the physical
OAK-D camera driver.

## Verified functionality

The following have been tested on the physical Jetson
and NUC development network:

- OAK-D Pro driver starts successfully.
- RGB images are published at approximately 5 FPS.
- Organized RGB-D point clouds are published at approximately 5 FPS.
- The NUC receives the point clouds through Zenoh.
- YOLO loads the trained model on CUDA.
- The ROS adapter connects to the YOLO inference service.
- YOLO publishes `Detection2DArray` messages.
- The NUC receives YOLO detections through Zenoh.

## Remaining physical validation

The following still require testing with the complete robot:

- Global object localization using real robot odometry
- Camera extrinsic calibration
- Physical LiDAR integration
- Elevation mapping with physical LiDAR and TF
- Traversability mapping
- Nav2 navigation and keepout-zone behavior
- End-to-end performance under robot operating conditions

## Custom elevation-mapping modifications

Our installation contains additional TerraScout-specific
changes to the upstream elevation_mapping_cupy repository.

These are preserved in:

- `patches/elevation_mapping.patch`
- `patches/elevation_mapping_upstream_commit.txt`
- `elevation_mapping_custom/traversability_filter_cupy.py`
- `elevation_mapping_custom/terrascout.yaml`

See `RESTORE_ELEVATION_MAPPING.md` for restoration instructions.

The upstream elevation_mapping_cupy repository is not
duplicated in this project.

## Configuration

Local environment files:

- `.env.perception` — simulation
- `.env.perception-physical` — physical robot

These files are excluded from Git.

Set the NUC Zenoh router address and ROS domain ID
according to the current network.

The temporary development IP addresses must not be
treated as permanent robot configuration.

See `PHYSICAL_NUC_JETSON_PROFILE.md` for physical
configuration details.

## Important

The Jetson startup script does not start the NUC's
robot drivers or navigation processes.

Do not start the complete physical robot deployment
until the relevant hardware and motor-controller
configuration have been verified.
