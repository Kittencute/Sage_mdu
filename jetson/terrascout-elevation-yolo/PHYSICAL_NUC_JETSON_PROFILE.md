# Physical NUC–Jetson Perception Profile

This document describes the physical perception configuration for TerraScout.

The Jetson runs the OAK-D Pro camera, CUDA YOLO inference, and elevation mapping. The NUC runs robot localization, object localization, navigation, and the Zenoh fleet router.

The physical configuration is separate from the existing simulation configuration.

## 1. Architecture

### NUC

- ROS 2 Jazzy
- Zenoh fleet router
- FAST-LIO2 and Fixposition integration
- Object localization and tracking
- Nav2 navigation

### Jetson

- ROS 2 Jazzy
- NVIDIA CUDA
- Elevation Mapping CuPy
- OAK-D Pro camera driver
- YOLO inference service
- YOLO ROS 2 adapter

The Jetson communicates with the NUC through Zenoh using `rmw_zenoh_cpp`.

## 2. Physical Zenoh configuration

The NUC hosts the Zenoh fleet router.

The Jetson connects to its TCP endpoint on port `7447`.

The NUC's internal Zenoh communication uses a Unix socket.

On the NUC, configure:

```bash
export SAGE_PHYSICAL_ROUTER_ADDRESS=<NUC_IP_ADDRESS>
```

The address must match the network interface reachable from the Jetson.

The physical deployment uses:

```text
TARGET=terrascout-physical
ROS_DOMAIN_ID=133
```

The temporary development network uses `10.132.134.193` as the NUC address. This address must be updated when installing the system on the robot.

## 3. Physical Jetson environment

The Jetson uses a separate environment file:

```text
.env.perception-physical
```

Important settings:

```dotenv
PC_ZENOH_HOST=<NUC_IP_ADDRESS>
PC_ZENOH_PORT=7447
ROS_DOMAIN_ID=133
USE_SIM_TIME=false

YOLO_IMGSZ=1280
YOLO_TARGET_FPS=5.0
```

The actual environment file is local and must not be committed to Git.

The original `.env.perception` remains the simulation configuration.

## 4. Physical OAK-D Pro camera

The physical configuration launches the OAK-D Pro driver using:

```text
compose.perception.physical.yaml
oakd-physical.yaml
```

The driver uses the RGBD pipeline.

Current configuration:

- RGB frequency: 5 Hz
- Stereo frequency: 5 Hz
- RGB-D resolution: 640 × 400
- IR illumination enabled

Published ROS 2 topics:

```text
/terrascout1/oakd/rgb/image_raw
/terrascout1/oakd/rgb/camera_info
/terrascout1/oakd/rgbd/points
```

The RGB-D point cloud uses optical camera coordinates.

The observed camera frame is:

```text
oakd_rgb_camera_optical_frame
```

The NUC's physical object-localization configuration converts the camera's optical coordinates into the forward-left-up convention used by the existing localization algorithm.

Camera mounting offsets and physical extrinsics still require calibration on the robot.

## 5. YOLO inference

YOLO runs in a separate CUDA-enabled container.

The ROS adapter subscribes to:

```text
/terrascout1/oakd/rgb/image_raw
```

It communicates with the inference service over local TCP port `58751`.

Current inference configuration:

```text
Model: best.pt
Inference image size: 1280
Target rate: 5 FPS
```

The adapter publishes:

```text
/terrascout1/oakd/detections_2d
```

Detection messages preserve the camera image timestamps, allowing synchronization with the RGB-D point cloud.

## 6. Starting physical perception

On the Jetson:

```bash
cd ~/terrascout-elevation-yolo

PERCEPTION_ENV_FILE=.env.perception-physical \
  ./start-terrascout-perception.sh
```

The physical configuration starts three Docker services:

1. `oakd` — OAK-D Pro camera driver
2. `yolo` — CUDA inference service
3. `mapping` — elevation mapping and YOLO ROS adapter

The mapping service requires appropriate LiDAR and TF inputs for normal operation.

The Jetson startup script does not launch the NUC's robot drivers.

## 7. Starting simulation perception

The original simulation configuration remains available:

```bash
cd ~/terrascout-elevation-yolo

./start-terrascout-perception.sh
```

This uses `.env.perception` and does not launch the physical OAK-D driver.

Do not run the legacy mapping startup simultaneously with the perception Compose configuration.

## 8. Verified functionality

The following functionality has been verified using the physical OAK-D Pro connected to the Jetson:

- OAK-D Pro driver initialization
- RGB image publication at approximately 5 Hz
- Organized RGB-D point-cloud publication at approximately 5 Hz
- Point-cloud transmission from Jetson to NUC through Zenoh
- YOLO model loading on CUDA
- YOLO ROS adapter connection to the inference service
- YOLO `Detection2DArray` publication
- Detection transmission from Jetson to NUC through Zenoh

These tests used the temporary development network and did not require the complete robot hardware.

## 9. Remaining physical validation

The following components have not yet been validated as a complete physical system:

- Global object positions using physical odometry
- Camera extrinsic calibration
- Physical LiDAR and TF integration
- Elevation and traversability mapping
- Nav2 navigation
- Keepout-zone behavior
- End-to-end timing and resource utilization

The physical NUC Docker image builds successfully, and its updated boundary regression tests pass.

## 10. Custom elevation-mapping modifications

TerraScout-specific elevation-mapping modifications are preserved separately from the upstream repository.

See:

```text
RESTORE_ELEVATION_MAPPING.md
```

This explains how to restore the custom elevation-mapping patch, traversability filter, and TerraScout configuration.

## 11. Important deployment notes

- Synchronize the NUC and Jetson clocks.
- Update the temporary network addresses before robot deployment.
- Keep environment files and model weights outside Git.
- Verify LiDAR, IMU, GNSS, CAN, and motor-controller configuration before starting the complete physical robot.
- Validate perception freshness and collision safety before autonomous driving.
