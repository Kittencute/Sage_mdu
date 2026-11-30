# Physical NUC–Jetson Zenoh router (target-scoped)

This applies only to `TARGET=terrascout-physical` (`deployment="physical-jetson-nuc"`).
It preserves the original `terrascout1` external-station router, simulation targets,
robot drivers and GNSS/FAST-LIO handover defaults.

## Topology

- The **robot's Ethernet router** connects the NUC and Jetson by IP. It does not run Zenoh.
- The NUC runs SAGE's `fleet-router` (Zenoh process), listening on TCP 7447 for instance 1.
- The NUC's `unit-terrascout1` Zenoh router connects to the fleet router **locally by Unix socket** (`/run/sage/fleet.sock`), not via the LAN interface. SAGE's local-boundary ACL rules are retained.
- The Jetson connects over the Ethernet network to the NUC's fleet-router TCP endpoint using `rmw_zenoh_cpp`.
- `ROS_DOMAIN_ID=133` for SAGE instance 1.

## Temporary development network

On the NUC, render with the address of the NUC on the **current network**:

```bash
cd ~/TerraScout-Perception-Mission-HT26
export SAGE_PHYSICAL_ROUTER_ADDRESS=10.132.134.193
make render TARGET=terrascout-physical
```

This variable affects **only the new physical target**, at render time. It determines
where the fleet router listens for Jetson TCP clients. If omitted, it defaults to
`127.0.0.1` (no remote Jetson access). The NUC unit router continues to use the
Unix socket regardless of this setting. The `site.yaml` key `uplink_interface`
is retained for other targets but does not select the local Unix-socket uplink
for `terrascout-physical`. Do not edit `station.uplink_address` for this change.

Inspect the rendered output (read-only; no motor or sensor startup):

```bash
python3 - <<'PY_CHECK'
import json, yaml
from pathlib import Path
root = Path('.sage/render/terrascout-physical.1')
services = yaml.safe_load((root/'compose.yaml').read_text())['services']
fleet = json.loads((root/'zenoh/fleet-router.json5').read_text())
unit = json.loads((root/'units/terrascout1/zenoh-router.json5').read_text())
print('fleet-router service:', 'fleet-router' in services)
print('fleet TCP + socket listeners:', fleet['listen']['endpoints'])
print('unit uplink:', unit['connect']['endpoints'])
PY_CHECK
```

The Jetson's separate `.env.perception-physical` profile should use:

```dotenv
PC_ZENOH_HOST=10.132.134.193
PC_ZENOH_PORT=7447
ROS_DOMAIN_ID=133
USE_SIM_TIME=false
```

Keep the original Jetson simulation profile unchanged.

## Robot deployment (later)

This is a **temporary network**. Do not commit `10.132.134.193` as a fixed
address. When installing the NUC and Jetson on the robot's own Ethernet router,
find the NUC's assigned address and update `SAGE_PHYSICAL_ROUTER_ADDRESS` on
the NUC and `PC_ZENOH_HOST` on the Jetson. The network interface may also
change. Since `.sage/render/` is generated and gitignored, rerender on the
robot's network before running.

The root `site.yaml` is local and gitignored. It currently contains example
hardware values; do not start all physical services until sensor, CAN, GNSS,
IMU and motor details are checked. `make render` is safe and read-only with
respect to hardware. `make up` **renders again** and starts hardware drivers;
do not use it as the router smoke test. To test Zenoh, start only the router
service after building the physical runtime image and checking port conflicts.

The Jetson's physical OAK-D Pro camera integration has been implemented and tested. 
RGB images and organized point clouds are published at approximately 5 Hz. 
YOLO inference runs on the Jetson GPU, and Detection2DArray messages are successfully 
transmitted to the NUC over Zenoh. The NUC also successfully receives the OAK-D point cloud. 
Full object localization, elevation mapping, TF integration and Nav2 navigation still 
require validation with the physical robot hardware.
