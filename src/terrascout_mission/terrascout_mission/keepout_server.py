#!/usr/bin/env python3

from __future__ import annotations

import sys
import struct
import math
import json
import os
from dataclasses import dataclass
from pathlib import Path

import rclpy
from fleet_interfaces.msg import TrackedObjectArray
from fleet_interfaces.srv import GetKeepoutZone, ListKeepoutZones, SetKeepoutZone
from geometry_msgs.msg import Point32, PolygonStamped
from nav2_msgs.srv import ClearEntireCostmap
from foxglove_msgs.msg import GeoJSON
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import NavSatFix, PointCloud2, PointField
from visualization_msgs.msg import Marker

from fleet_common import signals
from fleet_common.geodesy import enu_to_llh, llh_to_enu
from fleet_common.params import declare
from fleet_common.qos import latched_qos
from terrascout_mission.keepout_geometry import build_rectangle, finite, positive


@dataclass
class KeepoutZone:
    label: str
    latitude: float
    longitude: float
    x_length: float
    y_length: float
    yaw_deg: float
    polygon: list[tuple[float, float]]
    points: list[tuple[float, float, float]]


class KeepoutServer(Node):
    def __init__(self) -> None:
        super().__init__("keepout_server")
        self._global_frame = declare(
            self,
            "global_frame",
            Parameter.Type.STRING,
            "Frame in which keepout polygons are published",
            constraints="a tf frame id",
        )
        self._datum_topic = declare(
            self,
            "datum_topic",
            Parameter.Type.STRING,
            "Topic that publishes the geodetic origin of the map frame",
            constraints="a ROS topic name",
        )
        self._zone_topic = declare(
            self,
            "zone_topic",
            Parameter.Type.STRING,
            "Topic used by Nav2 collision monitor for stop polygons",
            constraints="a ROS topic name",
        )
        self._obstacle_topic = declare(
            self,
            "obstacle_topic",
            Parameter.Type.STRING,
            "PointCloud2 topic used by Nav2 costmaps for keepout obstacles",
            constraints="a ROS topic name",
        )
        self._marker_topic = declare(
            self,
            "marker_topic",
            Parameter.Type.STRING,
            "Marker topic used for keepout visualization in Foxglove",
            constraints="a ROS topic name",
        )
        self._publish_period_s = declare(
            self,
            "publish_period_s",
            Parameter.Type.DOUBLE,
            "How often to republish keepout geometry for late subscribers, in seconds",
            0.1,
            5.0,
        )
        self._marker_height_m = declare(
            self,
            "marker_height_m",
            Parameter.Type.DOUBLE,
            "Height of keepout volume marker in meters",
            0.1,
            50.0,
        )
        self._marker_alpha = declare(
            self,
            "marker_alpha",
            Parameter.Type.DOUBLE,
            "Opacity of keepout volume marker in [0, 1]",
            0.05,
            1.0,
        )
        self._enemy_zone_x_length = declare(
            self,
            "enemy_zone_x_length",
            Parameter.Type.DOUBLE,
            "Length of automatically generated enemy keepout zones along map x, in meters",
            0.1,
            50.0,
            default=4.0,
        )
        self._enemy_zone_y_length = declare(
            self,
            "enemy_zone_y_length",
            Parameter.Type.DOUBLE,
            "Length of automatically generated enemy keepout zones along map y, in meters",
            0.1,
            50.0,
            default=4.0,
        )
        self._datum: NavSatFix | None = None
        self._zones: dict[str, KeepoutZone] = {}
        self._enemy_zones: dict[str, KeepoutZone] = {}
        self._zone_obstacle_points: list[tuple[float, float, float]] = []
        self._cached_obstacle_cloud: PointCloud2 | None = None
        # All configured zones are active together; retained active_label snapshots
        # are accepted for backward compatibility only.
        namespace = self.get_namespace().strip("/") or "default"
        self._snapshot_path = Path("/run/sage") / namespace / "keepout_zones.json"

        self._zone_pub = self.create_publisher(PolygonStamped, self._zone_topic, latched_qos())
        self._obstacle_pub = self.create_publisher(PointCloud2, self._obstacle_topic, latched_qos())
        self._marker_pub = self.create_publisher(Marker, self._marker_topic, latched_qos())
        self._geojson_pub = self.create_publisher(GeoJSON, "keepout_zones_geo", latched_qos())
        self._enemy_geojson_pub = self.create_publisher(
            GeoJSON, "enemy_detections_geo", latched_qos()
        )
        self._friendly_geojson_pub = self.create_publisher(
            GeoJSON, "friendly_detections_geo", latched_qos()
        )
        self._clear_local_costmap = self.create_client(
            ClearEntireCostmap, "local_costmap/clear_entirely_local_costmap"
        )
        self._clear_global_costmap = self.create_client(
            ClearEntireCostmap, "global_costmap/clear_entirely_global_costmap"
        )
        self.create_subscription(NavSatFix, self._datum_topic, self._on_datum, latched_qos())
        self.create_subscription(
            TrackedObjectArray, "tracked_objects", self._on_tracked_objects, 10
        )
        self.create_service(SetKeepoutZone, "set_keepout_zone", self._on_set_keepout_zone)
        self.create_service(GetKeepoutZone, "get_keepout_zone", self._on_get_keepout_zone)
        self.create_service(ListKeepoutZones, "list_keepout_zones", self._on_list_keepout_zones)
        self.create_timer(self._publish_period_s, self._publish_cached_obstacles)

    def _on_datum(self, msg: NavSatFix) -> None:
        if self._datum is None:
            self._datum = msg
            self._restore_zones()
            self.get_logger().info(
                f"datum locked from {self._datum_topic}: "
                f"lat={msg.latitude:.7f}, lon={msg.longitude:.7f}, "
                f"alt={msg.altitude:.2f} m; map frame={self._global_frame}"
            )

    def _on_set_keepout_zone(self, request, response):
        try:
            if request.clear:
                zone = self._zones.pop(request.label, None)
                if zone is None:
                    raise ValueError(f"zone '{request.label}' not found")
                self._save_zones()
                self._republish_active_zone()
                self._request_costmap_clear()
                response.accepted = True
                response.reason = f"zone '{request.label}' deleted"
                self.get_logger().info(response.reason)
                return response

            if self._datum is None:
                raise ValueError(f"no datum on {self._datum_topic}")
            finite(request.latitude, "latitude")
            finite(request.longitude, "longitude")
            positive(request.x_length, "x_length")
            positive(request.y_length, "y_length")
            finite(request.yaw_deg, "yaw_deg")

            east, north, _ = llh_to_enu(
                request.latitude,
                request.longitude,
                self._datum.altitude,
                self._datum.latitude,
                self._datum.longitude,
                self._datum.altitude,
            )
            polygon = build_rectangle(
                center_x=east,
                center_y=north,
                x_length=request.x_length,
                y_length=request.y_length,
                yaw_deg=request.yaw_deg,
            )
            points = _sample_zone(polygon)
            existed = request.label in self._zones
            self._zones[request.label] = KeepoutZone(
                label=request.label,
                latitude=request.latitude,
                longitude=request.longitude,
                x_length=request.x_length,
                y_length=request.y_length,
                yaw_deg=request.yaw_deg,
                polygon=polygon,
                points=points,
            )
            self._save_zones()
            self._request_costmap_clear()
            self._republish_active_zone()

            response.accepted = True
            action = "updated" if existed else "created"
            response.reason = (
                f"zone '{request.label}' {action} at {request.latitude:.7f},{request.longitude:.7f} "
                f"map ENU=({east:.2f},{north:.2f}) m; "
                f"datum=({self._datum.latitude:.7f},{self._datum.longitude:.7f},"
                f"{self._datum.altitude:.2f} m); frame={self._global_frame}; "
                f"size {request.x_length:.2f}x{request.y_length:.2f} m "
                f"yaw {request.yaw_deg:.1f} deg"
            )
            self.get_logger().info(response.reason)
            return response
        except ValueError as exc:
            response.accepted = False
            response.reason = str(exc)
            return response

    def _save_zones(self) -> None:
        payload = {
            "active_labels": sorted(self._zones),
            "zones": [{"label": z.label, "latitude": z.latitude,
                       "longitude": z.longitude, "x_length": z.x_length,
                       "y_length": z.y_length, "yaw_deg": z.yaw_deg}
                      for z in self._zones.values()],
        }
        self._snapshot_path.parent.mkdir(parents=True, exist_ok=True)
        temporary = self._snapshot_path.with_suffix(".tmp")
        temporary.write_text(json.dumps(payload) + "\n", encoding="utf-8")
        os.replace(temporary, self._snapshot_path)

    def _restore_zones(self) -> None:
        try:
            payload = json.loads(self._snapshot_path.read_text(encoding="utf-8"))
        except FileNotFoundError:
            return
        except (OSError, json.JSONDecodeError) as error:
            self.get_logger().error(f"could not restore keepout zones: {error}")
            return
        for item in payload.get("zones", []):
            request = SetKeepoutZone.Request()
            request.label = item["label"]
            request.latitude = float(item["latitude"])
            request.longitude = float(item["longitude"])
            request.x_length = float(item["x_length"])
            request.y_length = float(item["y_length"])
            request.yaw_deg = float(item["yaw_deg"])
            response = self._on_set_keepout_zone(request, SetKeepoutZone.Response())
            if not response.accepted:
                self.get_logger().error(f"could not restore keepout: {response.reason}")
        self._save_zones()
        self._republish_active_zone()
        self.get_logger().info(f"restored {len(self._zones)} keepout zones")

    def _on_get_keepout_zone(self, request, response):
        zone = self._all_zones().get(request.label)
        if zone is None:
            response.found = False
            response.reason = f"zone '{request.label}' not found"
            return response

        response.found = True
        response.reason = f"zone '{request.label}' found"
        response.latitude = zone.latitude
        response.longitude = zone.longitude
        response.x_length = zone.x_length
        response.y_length = zone.y_length
        response.yaw_deg = zone.yaw_deg
        response.active = True
        return response

    def _on_list_keepout_zones(self, request, response):
        for label, zone in sorted(self._all_zones().items()):
            response.labels.append(label)
            response.latitudes.append(zone.latitude)
            response.longitudes.append(zone.longitude)
            response.x_lengths.append(zone.x_length)
            response.y_lengths.append(zone.y_length)
            response.yaw_degs.append(zone.yaw_deg)
            response.active.append(True)
        return response

    def _republish_active_zone(self) -> None:
        points = []
        self._marker_pub.publish(self._marker(action=Marker.DELETEALL))
        for marker_id, zone in enumerate(sorted(self._all_zones().values(), key=lambda item: item.label)):
            points.extend(zone.points)
            self._marker_pub.publish(
                self._marker(
                    zone=zone,
                    label=zone.label,
                    marker_id=marker_id,
                    color=(0.95, 0.12, 0.12) if zone.label.startswith("enemy_") else None,
                )
            )
        self._zone_obstacle_points = points
        self._cached_obstacle_cloud = self._pointcloud(points)
        self._publish_cached_obstacles()
        self._publish_keepout_geojson()

    def _publish_keepout_geojson(self) -> None:
        features = []
        if self._datum is not None:
            for zone in sorted(self._all_zones().values(), key=lambda item: item.label):
                color = "#ef4444" if zone.label.startswith("enemy_") else "#8b2be2"
                ring = []
                for east, north in zone.polygon + [zone.polygon[0]]:
                    latitude, longitude, _ = enu_to_llh(
                        east,
                        north,
                        0.0,
                        self._datum.latitude,
                        self._datum.longitude,
                        self._datum.altitude,
                    )
                    ring.append([longitude, latitude])
                features.append({
                    "type": "Feature",
                    "properties": {
                        "name": zone.label,
                        "x_length_m": zone.x_length,
                        "y_length_m": zone.y_length,
                        "yaw_deg": zone.yaw_deg,
                        "style": {"color": color},
                    },
                    "geometry": {"type": "Polygon", "coordinates": [ring]},
                })
                features.append({
                    "type": "Feature",
                    "geometry": {
                        "type": "Point",
                        "coordinates": [zone.longitude, zone.latitude],
                    },
                    "properties": {
                        "name": f"{zone.label} center",
                        "metadata": {
                            "lat": f"{zone.latitude:.8f}",
                            "lon": f"{zone.longitude:.8f}",
                        },
                        "style": {"color": color},
                    },
                })
        message = GeoJSON()
        message.geojson = json.dumps({"type": "FeatureCollection", "features": features})
        self._geojson_pub.publish(message)

    def _on_tracked_objects(self, msg: TrackedObjectArray) -> None:
        """Publish track GeoJSON and refresh transient enemy keepout zones."""
        friendly_features = []
        enemy_features = []
        next_enemy_zones: dict[str, KeepoutZone] = {}
        if self._datum is not None:
            for track in msg.objects:
                if not track.confirmed:
                    continue
                if track.class_id == "Ka-52 Enemy":
                    label = f"enemy_{track.id}"
                    polygon = build_rectangle(
                        center_x=track.x,
                        center_y=track.y,
                        x_length=self._enemy_zone_x_length,
                        y_length=self._enemy_zone_y_length,
                        yaw_deg=0.0,
                    )
                    latitude, longitude, _ = enu_to_llh(
                        track.x, track.y, track.z,
                        self._datum.latitude, self._datum.longitude, self._datum.altitude,
                    )
                    next_enemy_zones[label] = KeepoutZone(
                        label=label,
                        latitude=latitude,
                        longitude=longitude,
                        x_length=self._enemy_zone_x_length,
                        y_length=self._enemy_zone_y_length,
                        yaw_deg=0.0,
                        polygon=polygon,
                        points=_sample_zone(polygon),
                    )
                    geo_features = enemy_features
                    label = f"Enemy sign {track.id}"
                    color = "#ef4444"
                elif track.class_id == "Apache friendly":
                    geo_features = friendly_features
                    label = f"Friendly sign {track.id}"
                    color = "#06b6d4"
                else:
                    continue

                latitude, longitude, _ = enu_to_llh(
                    track.x, track.y, track.z,
                    self._datum.latitude, self._datum.longitude, self._datum.altitude,
                )
                geo_features.append({
                        "type": "Feature",
                        "geometry": {
                            "type": "Point",
                            "coordinates": [longitude, latitude],
                        },
                        "properties": {
                            "name": label,
                            "style": {"color": color},
                        },
                    })

        friendly_message = GeoJSON()
        friendly_message.geojson = json.dumps(
            {"type": "FeatureCollection", "features": friendly_features}
        )
        self._friendly_geojson_pub.publish(friendly_message)

        enemy_message = GeoJSON()
        enemy_message.geojson = json.dumps(
            {"type": "FeatureCollection", "features": enemy_features}
        )
        self._enemy_geojson_pub.publish(enemy_message)

        # These detection-derived zones are transient and never written to the
        # persistent manual keepout snapshot. They are refreshed from each tracker update.
        if next_enemy_zones != self._enemy_zones:
            self._enemy_zones = next_enemy_zones
            self._republish_active_zone()

    def _all_zones(self) -> dict[str, KeepoutZone]:
        return {**self._zones, **self._enemy_zones}

    def _publish_cached_obstacles(self) -> None:
        """Refresh cached static keepout points for Nav2's decaying voxel layer."""
        if self._cached_obstacle_cloud is None:
            return
        self._cached_obstacle_cloud.header.stamp = self.get_clock().now().to_msg()
        self._obstacle_pub.publish(self._cached_obstacle_cloud)

    def _pointcloud(self, points: list[tuple[float, float, float]]) -> PointCloud2:
        msg = PointCloud2()
        msg.header = self._header()
        msg.height = 1
        msg.width = len(points)
        msg.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = msg.point_step * msg.width
        msg.is_dense = True
        msg.data = b"".join(struct.pack("<fff", x, y, z) for x, y, z in points)
        return msg

    def _header(self):
        header = PolygonStamped().header
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = self._global_frame
        return header

    def _request_costmap_clear(self) -> None:
        request = ClearEntireCostmap.Request()
        if self._clear_local_costmap.service_is_ready():
            self._clear_local_costmap.call_async(request)
        if self._clear_global_costmap.service_is_ready():
            self._clear_global_costmap.call_async(request)

    def _marker(
        self,
        zone: KeepoutZone | None = None,
        label: str = "",
        action: int = Marker.ADD,
        marker_id: int = 0,
        namespace: str = "keepout_zone",
        marker_type: int = Marker.CUBE,
        color: tuple[float, float, float] | None = None,
    ) -> Marker:
        marker = Marker()
        marker.header = self._header()
        marker.ns = namespace
        marker.id = marker_id
        marker.action = action
        marker.type = marker_type
        marker.lifetime.sec = 0

        if action != Marker.ADD or zone is None:
            return marker

        center_x = sum(x for x, _ in zone.polygon) / len(zone.polygon)
        center_y = sum(y for _, y in zone.polygon) / len(zone.polygon)
        yaw_rad = math.radians(zone.yaw_deg)

        marker.pose.position.x = center_x
        marker.pose.position.y = center_y
        marker.pose.orientation.w = 1.0
        if marker_type == Marker.CUBE:
            marker.scale.x = zone.x_length
            marker.scale.y = zone.y_length
            marker.scale.z = self._marker_height_m
            marker.pose.position.z = self._marker_height_m * 0.5
            marker.pose.orientation.z = math.sin(yaw_rad * 0.5)
            marker.pose.orientation.w = math.cos(yaw_rad * 0.5)
            red, green, blue = color or (0.55, 0.1, 0.85)
            marker.color.r = red
            marker.color.g = green
            marker.color.b = blue
            marker.color.a = self._marker_alpha
            marker.text = label
        return marker


def main() -> None:
    signals.init()
    node = KeepoutServer()
    try:
        node.get_logger().info("ready for keepout zones")
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def _sample_zone(polygon: list[tuple[float, float]], spacing: float = 0.4) -> list[tuple[float, float, float]]:
    min_x = min(x for x, _ in polygon)
    max_x = max(x for x, _ in polygon)
    min_y = min(y for _, y in polygon)
    max_y = max(y for _, y in polygon)
    edges = list(zip(polygon, polygon[1:] + polygon[:1], strict=True))
    points: list[tuple[float, float, float]] = []
    y = min_y
    while y <= max_y + 1e-9:
        x = min_x
        while x <= max_x + 1e-9:
            if _inside_convex_polygon(x, y, edges):
                points.append((x, y, 0.0))
            x += spacing
        y += spacing
    return points


def _inside_convex_polygon(
    x: float,
    y: float,
    edges: list[tuple[tuple[float, float], tuple[float, float]]],
) -> bool:
    sign: float | None = None
    for (x1, y1), (x2, y2) in edges:
        cross = (x - x1) * (y2 - y1) - (y - y1) * (x2 - x1)
        if abs(cross) < 1e-9:
            continue
        current_sign = cross > 0.0
        if sign is None:
            sign = current_sign
        elif sign != current_sign:
            return False
    return True


if __name__ == "__main__":
    sys.exit(main())
