# Restoring TerraScout Elevation Mapping Modifications

The TerraScout Jetson setup uses the ROS 2 version of
`leggedrobotics/elevation_mapping_cupy`.

The original upstream repository is not duplicated here.

## Custom modifications

- `patches/elevation_mapping.patch`:
  Modifications to the upstream elevation_mapping.py implementation.
- `patches/elevation_mapping_upstream_commit.txt`:
  Upstream commit used when generating the patch.
- `elevation_mapping_custom/traversability_filter_cupy.py`:
  Custom GPU traversability filter.
- `elevation_mapping_custom/terrascout.yaml`:
  TerraScout elevation-mapping configuration.

## Restoring the modifications

These commands assume the upstream repository has already been
cloned into:

`~/terrascout-elevation-yolo/ros2_ws/src/elevation_mapping_cupy`

First, enter the TerraScout integration directory:

```bash
cd ~/terrascout-git-upload/TerraScout-Perception-Mission-HT26/jetson/terrascout-elevation-yolo

INTEGRATION_DIR="$PWD"
UPSTREAM="$HOME/terrascout-elevation-yolo/ros2_ws/src/elevation_mapping_cupy"
```

Check out the recorded upstream revision in a clean upstream checkout:

```bash
cd "$UPSTREAM"

git checkout "$(cat "$INTEGRATION_DIR/patches/elevation_mapping_upstream_commit.txt")"
```

Apply the TerraScout modifications:

```bash
git apply --check "$INTEGRATION_DIR/patches/elevation_mapping.patch"
git apply "$INTEGRATION_DIR/patches/elevation_mapping.patch"
```

Copy the custom traversability filter:

```bash
cp "$INTEGRATION_DIR/elevation_mapping_custom/traversability_filter_cupy.py" \
  "$UPSTREAM/elevation_mapping_cupy/elevation_mapping_cupy/"
```

Copy the TerraScout configuration:

```bash
mkdir -p "$UPSTREAM/elevation_mapping_cupy/config/setups/terrascout"

cp "$INTEGRATION_DIR/elevation_mapping_custom/terrascout.yaml" \
  "$UPSTREAM/elevation_mapping_cupy/config/setups/terrascout/"
```

The modified ROS 2 workspace must then be rebuilt using the Jetson's
existing elevation-mapping build procedure.

**Note:** These restoration commands are intended for a clean upstream
checkout. Do not apply the patch again to an already modified workspace.
