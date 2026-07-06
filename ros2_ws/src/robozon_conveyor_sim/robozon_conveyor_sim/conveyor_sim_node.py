from __future__ import annotations

from pathlib import Path
import json
import math
import struct

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from robozon_conveyor_sim.core import ConveyorConfig, ConveyorSimulator, ItemState, load_catalog


def quaternion_from_euler(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


class RollerConveyorNode(Node):
    def __init__(self) -> None:
        super().__init__("roller_conveyor_node")

        self.package_share = Path(get_package_share_directory("robozon_conveyor_sim"))
        self._mesh_bounds_cache: dict[str, tuple[tuple[float, float, float], tuple[float, float, float]]] = {}
        default_catalog = self.package_share / "config" / "object_catalog.yaml"

        self.declare_parameter("catalog_path", str(default_catalog))
        self.declare_parameter("length_m", 4.2)
        self.declare_parameter("width_m", 0.5)
        self.declare_parameter("height_m", 0.7)
        self.declare_parameter("belt_speed_mps", 0.45)
        self.declare_parameter("tick_hz", 60.0)
        self.declare_parameter("roller_count", 36)
        self.declare_parameter("roller_diameter_m", 0.064)
        self.declare_parameter("spawn_rate_per_min", 24.0)
        self.declare_parameter("decision_latency_s", 0.12)
        self.declare_parameter("actuator_latency_s", 0.18)
        self.declare_parameter("filter_angle_deg", 45.0)
        self.declare_parameter("roller_steer_rate_radps", 5.2)
        self.declare_parameter("deflection_efficiency", 0.92)
        self.declare_parameter("min_gap_m", 0.38)
        self.declare_parameter("safety_gap_m", 0.08)
        self.declare_parameter("stage_clearance_m", 0.12)
        self.declare_parameter("max_items", 16)
        self.declare_parameter("random_seed", 7)
        self.declare_parameter("use_mesh_markers", False)

        config = ConveyorConfig(
            length_m=float(self.get_parameter("length_m").value),
            width_m=float(self.get_parameter("width_m").value),
            height_m=float(self.get_parameter("height_m").value),
            belt_speed_mps=float(self.get_parameter("belt_speed_mps").value),
            tick_hz=float(self.get_parameter("tick_hz").value),
            roller_count=int(self.get_parameter("roller_count").value),
            roller_diameter_m=float(self.get_parameter("roller_diameter_m").value),
            spawn_rate_per_min=float(self.get_parameter("spawn_rate_per_min").value),
            decision_latency_s=float(self.get_parameter("decision_latency_s").value),
            actuator_latency_s=float(self.get_parameter("actuator_latency_s").value),
            filter_angle_deg=float(self.get_parameter("filter_angle_deg").value),
            roller_steer_rate_radps=float(self.get_parameter("roller_steer_rate_radps").value),
            deflection_efficiency=float(self.get_parameter("deflection_efficiency").value),
            min_gap_m=float(self.get_parameter("min_gap_m").value),
            safety_gap_m=float(self.get_parameter("safety_gap_m").value),
            stage_clearance_m=float(self.get_parameter("stage_clearance_m").value),
            max_items=int(self.get_parameter("max_items").value),
            random_seed=int(self.get_parameter("random_seed").value),
            use_mesh_markers=bool(self.get_parameter("use_mesh_markers").value),
        )
        catalog_path = Path(str(self.get_parameter("catalog_path").value))
        self.sim = ConveyorSimulator(config, load_catalog(catalog_path))

        self.marker_pub = self.create_publisher(MarkerArray, "/robozon/conveyor/markers", 10)
        self.state_pub = self.create_publisher(String, "/robozon/conveyor/state", 10)
        self.metrics_pub = self.create_publisher(String, "/robozon/conveyor/metrics", 10)
        self.events_pub = self.create_publisher(String, "/robozon/conveyor/events", 10)
        self.joint_pub = self.create_publisher(JointState, "/joint_states", 10)

        self.last_time = self.get_clock().now()
        self.timer = self.create_timer(1.0 / config.tick_hz, self.on_tick)
        self.get_logger().info(
            f"roller conveyor simulation started at {config.tick_hz:.0f} Hz, "
            f"{config.roller_count} rollers, {config.belt_speed_mps:.2f} m/s"
        )

    def on_tick(self) -> None:
        now = self.get_clock().now()
        dt_s = max((now - self.last_time).nanoseconds / 1.0e9, 1.0 / self.sim.config.tick_hz)
        self.last_time = now

        snapshot = self.sim.step(dt_s)
        self._publish_joint_states(snapshot.roller_angles_rad, snapshot.roller_steer_angles_rad)
        self._publish_markers(snapshot)
        self.state_pub.publish(String(data=snapshot.to_json()))
        self.metrics_pub.publish(String(data=json.dumps(snapshot.metrics.__dict__, ensure_ascii=False)))
        for event in snapshot.events:
            self.events_pub.publish(String(data=json.dumps(event.__dict__, ensure_ascii=False)))

    def _publish_joint_states(self, roller_angles: list[float], roller_steer_angles: list[float]) -> None:
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        names = []
        positions = []
        for index, (spin, steer) in enumerate(zip(roller_angles, roller_steer_angles)):
            names.append(f"roller_{index:02d}_steer_joint")
            positions.append(steer)
            names.append(f"roller_{index:02d}_spin_joint")
            positions.append(spin)
        msg.name = names
        msg.position = positions
        self.joint_pub.publish(msg)

    def _publish_markers(self, snapshot) -> None:
        markers = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)

        marker_id = 1
        marker_id = self._append_conveyor_markers(markers, marker_id, snapshot.sensors, snapshot.stages)
        marker_id = self._append_engineering_markers(markers, marker_id, snapshot)
        for item in snapshot.items:
            marker_id = self._append_item_marker(markers, marker_id, item)
        marker_id = self._append_text_marker(markers, marker_id, snapshot)
        self.marker_pub.publish(markers)

    def _append_conveyor_markers(self, markers: MarkerArray, marker_id: int, sensors: dict[str, bool], stages) -> int:
        cfg = self.sim.config
        frame = "conveyor_base"

        deck = self._base_marker(marker_id, Marker.CUBE, "belt", frame)
        deck.scale.x = cfg.length_m
        deck.scale.y = cfg.width_m
        deck.scale.z = 0.018
        deck.pose.position.z = cfg.height_m - 0.035
        deck.color.r, deck.color.g, deck.color.b, deck.color.a = 0.08, 0.09, 0.10, 1.0
        markers.markers.append(deck)
        marker_id += 1

        for y in (-cfg.width_m / 2.0 - 0.055, cfg.width_m / 2.0 + 0.055):
            rail = self._base_marker(marker_id, Marker.CUBE, "rails", frame)
            rail.scale.x = cfg.length_m + 0.18
            rail.scale.y = 0.035
            rail.scale.z = 0.08
            rail.pose.position.y = y
            rail.pose.position.z = cfg.height_m + 0.055
            rail.color.r, rail.color.g, rail.color.b, rail.color.a = 0.22, 0.24, 0.26, 1.0
            markers.markers.append(rail)
            marker_id += 1

        stage_colors = {
            "B": (0.1, 0.72, 0.36),
            "C": (0.95, 0.48, 0.15),
            "D": (0.58, 0.34, 0.95),
        }
        for stage in stages:
            zone = self._base_marker(marker_id, Marker.CUBE, "filter_stages", frame)
            zone.pose.position.x = (stage.x_start_m + stage.x_end_m) / 2.0 - cfg.length_m / 2.0
            zone.pose.position.y = 0.0
            zone.pose.position.z = cfg.height_m + 0.012
            zone.scale.x = stage.x_end_m - stage.x_start_m
            zone.scale.y = cfg.width_m + 0.10
            zone.scale.z = 0.012
            color = stage_colors.get(stage.route, (0.5, 0.5, 0.5))
            alpha = 0.42 if stage.active else 0.18
            zone.color.r, zone.color.g, zone.color.b, zone.color.a = (*color, alpha)
            markers.markers.append(zone)
            marker_id += 1

            label = self._base_marker(marker_id, Marker.TEXT_VIEW_FACING, "stage_labels", frame)
            label.pose.position.x = zone.pose.position.x
            label.pose.position.y = stage.exit_y_m + (0.16 if stage.exit_y_m > 0.0 else -0.16)
            label.pose.position.z = cfg.height_m + 0.22
            label.scale.z = 0.065
            label.color.r, label.color.g, label.color.b, label.color.a = (*color, 1.0)
            label.text = f"{stage.route} {math.degrees(stage.angle_rad):+.0f} deg"
            markers.markers.append(label)
            marker_id += 1

        sensor_specs = [("scanner", cfg.scanner_x_m - cfg.length_m / 2.0, sensors.get("scanner", False))]
        sensor_specs.extend(
            (stage.name, (stage.x_start_m + stage.x_end_m) / 2.0 - cfg.length_m / 2.0, sensors.get(stage.name, False))
            for stage in stages
        )
        sensor_specs.append(("exit", cfg.exit_x_m - cfg.length_m / 2.0, sensors.get("exit", False)))
        for name, x, active in sensor_specs:
            beam = self._base_marker(marker_id, Marker.LINE_STRIP, f"{name}_beam", frame)
            beam.scale.x = 0.018
            beam.points = [
                Point(x=x, y=-cfg.width_m / 2.0 - 0.12, z=cfg.height_m + 0.18),
                Point(x=x, y=cfg.width_m / 2.0 + 0.12, z=cfg.height_m + 0.18),
            ]
            if active:
                beam.color.r, beam.color.g, beam.color.b, beam.color.a = 0.1, 0.95, 0.35, 1.0
            else:
                beam.color.r, beam.color.g, beam.color.b, beam.color.a = 0.1, 0.45, 0.9, 0.45
            markers.markers.append(beam)
            marker_id += 1
        return marker_id

    def _append_engineering_markers(self, markers: MarkerArray, marker_id: int, snapshot) -> int:
        cfg = self.sim.config
        frame = "conveyor_base"
        stage_colors = {
            "B": (0.10, 0.72, 0.36),
            "C": (0.95, 0.48, 0.15),
            "D": (0.58, 0.34, 0.95),
        }

        board = self._cube_marker(marker_id, "control_board", frame)
        board.pose.position.x = -cfg.length_m / 2.0 - 0.42
        board.pose.position.y = -1.05
        board.pose.position.z = cfg.height_m + 0.28
        board.scale.x = 0.42
        board.scale.y = 0.08
        board.scale.z = 0.34
        board.color.r, board.color.g, board.color.b, board.color.a = 0.02, 0.28, 0.14, 1.0
        markers.markers.append(board)
        marker_id += 1

        board_label = self._text_marker(marker_id, "engineering_labels", frame)
        board_label.pose.position.x = board.pose.position.x
        board_label.pose.position.y = board.pose.position.y - 0.08
        board_label.pose.position.z = board.pose.position.z + 0.24
        board_label.scale.z = 0.055
        board_label.color.r, board_label.color.g, board_label.color.b, board_label.color.a = 0.65, 1.0, 0.77, 1.0
        board_label.text = "PLC / control board\n24V, IO, motor drivers"
        markers.markers.append(board_label)
        marker_id += 1

        scanner_x = cfg.scanner_x_m - cfg.length_m / 2.0
        camera = self._cube_marker(marker_id, "scanner_head", frame)
        camera.pose.position.x = scanner_x
        camera.pose.position.y = 0.0
        camera.pose.position.z = cfg.height_m + 0.68
        camera.scale.x = 0.20
        camera.scale.y = 0.72
        camera.scale.z = 0.08
        camera.color.r, camera.color.g, camera.color.b, camera.color.a = 0.06, 0.22, 0.36, 1.0
        markers.markers.append(camera)
        marker_id += 1

        camera_label = self._text_marker(marker_id, "engineering_labels", frame)
        camera_label.pose.position.x = scanner_x
        camera_label.pose.position.y = 0.0
        camera_label.pose.position.z = cfg.height_m + 0.82
        camera_label.scale.z = 0.055
        camera_label.color.r, camera_label.color.g, camera_label.color.b, camera_label.color.a = 0.55, 0.82, 1.0, 1.0
        camera_label.text = "DWS / CV scanner\nclassify before filters"
        markers.markers.append(camera_label)
        marker_id += 1

        for stage in snapshot.stages:
            color = stage_colors.get(stage.route, (0.6, 0.6, 0.6))
            start_x = stage.x_start_m - cfg.length_m / 2.0
            end_x = stage.x_end_m - cfg.length_m / 2.0
            center_x = (start_x + end_x) / 2.0
            sign = 1.0 if stage.exit_y_m > 0.0 else -1.0

            chute = self._cube_marker(marker_id, "drop_chutes", frame)
            chute.pose.position.x = center_x
            chute.pose.position.y = stage.exit_y_m + sign * 0.28
            chute.pose.position.z = cfg.height_m - 0.18
            chute.scale.x = max(0.45, end_x - start_x)
            chute.scale.y = 0.46
            chute.scale.z = 0.08
            chute.color.r, chute.color.g, chute.color.b, chute.color.a = (*color, 0.68)
            markers.markers.append(chute)
            marker_id += 1

            chute_label = self._text_marker(marker_id, "engineering_labels", frame)
            chute_label.pose.position.x = chute.pose.position.x
            chute_label.pose.position.y = chute.pose.position.y + sign * 0.28
            chute_label.pose.position.z = cfg.height_m + 0.05
            chute_label.scale.z = 0.052
            chute_label.color.r, chute_label.color.g, chute_label.color.b, chute_label.color.a = (*color, 1.0)
            chute_label.text = f"drop zone {stage.route}\nfall path from {cfg.height_m * 1000:.0f} mm"
            markers.markers.append(chute_label)
            marker_id += 1

            motor = self._cube_marker(marker_id, "spin_motors", frame)
            motor.pose.position.x = start_x - 0.08
            motor.pose.position.y = cfg.width_m / 2.0 + 0.34
            motor.pose.position.z = cfg.height_m + 0.07
            motor.scale.x = 0.18
            motor.scale.y = 0.18
            motor.scale.z = 0.18
            motor.color.r, motor.color.g, motor.color.b, motor.color.a = 0.10, 0.12, 0.14, 1.0
            markers.markers.append(motor)
            marker_id += 1

            shaft = self._line_marker(marker_id, "drive_shafts", frame)
            shaft.scale.x = 0.018
            shaft.points = [
                Point(x=start_x - 0.02, y=cfg.width_m / 2.0 + 0.34, z=cfg.height_m + 0.07),
                Point(x=end_x + 0.06, y=cfg.width_m / 2.0 + 0.34, z=cfg.height_m + 0.07),
            ]
            shaft.color.r, shaft.color.g, shaft.color.b, shaft.color.a = (*color, 1.0)
            markers.markers.append(shaft)
            marker_id += 1

            actuator = self._cube_marker(marker_id, "steering_actuators", frame)
            actuator.pose.position.x = center_x
            actuator.pose.position.y = -cfg.width_m / 2.0 - 0.42
            actuator.pose.position.z = cfg.height_m + 0.03
            actuator.scale.x = 0.30
            actuator.scale.y = 0.16
            actuator.scale.z = 0.14
            actuator.color.r, actuator.color.g, actuator.color.b, actuator.color.a = (*color, 0.92)
            markers.markers.append(actuator)
            marker_id += 1

            rail = self._line_marker(marker_id, "steering_rails", frame)
            rail.scale.x = 0.026
            rail.points = [
                Point(x=start_x, y=-cfg.width_m / 2.0 - 0.28, z=cfg.height_m + 0.05),
                Point(x=end_x, y=-cfg.width_m / 2.0 - 0.28, z=cfg.height_m + 0.05),
            ]
            rail.color.r, rail.color.g, rail.color.b, rail.color.a = (*color, 1.0)
            markers.markers.append(rail)
            marker_id += 1

            tie_rods = self._line_marker(marker_id, "tie_rods", frame)
            tie_rods.type = Marker.LINE_LIST
            tie_rods.scale.x = 0.008
            tie_rods.color.r, tie_rods.color.g, tie_rods.color.b, tie_rods.color.a = 0.82, 0.87, 0.92, 0.75
            for index in range(cfg.roller_count):
                roller_x_abs = cfg.length_m * (index + 0.5) / cfg.roller_count
                if stage.x_start_m <= roller_x_abs <= stage.x_end_m:
                    roller_x = roller_x_abs - cfg.length_m / 2.0
                    tie_rods.points.append(Point(x=roller_x, y=-cfg.width_m / 2.0 - 0.28, z=cfg.height_m + 0.05))
                    tie_rods.points.append(Point(x=roller_x, y=0.0, z=cfg.height_m + cfg.roller_diameter_m / 2.0))
            markers.markers.append(tie_rods)
            marker_id += 1

            cable = self._line_marker(marker_id, "control_cables", frame)
            cable.scale.x = 0.006
            cable.points = [
                Point(x=board.pose.position.x + 0.22, y=board.pose.position.y, z=board.pose.position.z),
                Point(x=center_x, y=actuator.pose.position.y, z=actuator.pose.position.z),
                Point(x=motor.pose.position.x, y=motor.pose.position.y, z=motor.pose.position.z),
            ]
            cable.color.r, cable.color.g, cable.color.b, cable.color.a = (*color, 0.82)
            markers.markers.append(cable)
            marker_id += 1

            stage_label = self._text_marker(marker_id, "engineering_labels", frame)
            stage_label.pose.position.x = center_x
            stage_label.pose.position.y = -cfg.width_m / 2.0 - 0.68
            stage_label.pose.position.z = cfg.height_m + 0.25
            stage_label.scale.z = 0.054
            stage_label.color.r, stage_label.color.g, stage_label.color.b, stage_label.color.a = (*color, 1.0)
            stage_label.text = (
                f"{stage.name}\nroute {stage.route}, rollers {math.degrees(stage.angle_rad):+.0f} deg\n"
                f"x={stage.x_start_m * 1000:.0f}..{stage.x_end_m * 1000:.0f} mm"
            )
            markers.markers.append(stage_label)
            marker_id += 1

        return marker_id

    def _append_item_marker(self, markers: MarkerArray, marker_id: int, item: ItemState) -> int:
        cfg = self.sim.config
        frame = "conveyor_base"
        size_x, size_y, size_z = item.size_m
        center_x = item.x_m - cfg.length_m / 2.0
        center_y = item.y_m
        center_z = self._item_center_z(item)
        route_color = {
            "B": (0.1, 0.72, 0.36),
            "C": (0.95, 0.48, 0.15),
            "D": (0.58, 0.34, 0.95),
            None: item.color,
        }.get(item.route, item.color)

        footprint = self._base_marker(marker_id, Marker.CUBE, "footprint_envelopes", frame)
        footprint.pose.position.x = center_x
        footprint.pose.position.y = center_y
        footprint.pose.position.z = self._support_z() + 0.003
        footprint.pose.orientation.z = math.sin(item.yaw_rad / 2.0)
        footprint.pose.orientation.w = math.cos(item.yaw_rad / 2.0)
        footprint.scale.x = item.footprint_length_m + cfg.safety_gap_m
        footprint.scale.y = item.footprint_width_m + cfg.safety_gap_m
        footprint.scale.z = 0.010
        footprint_alpha = 0.32 if item.jammed or item.state in {"blocked", "queued_for_stage"} else 0.16
        footprint.color.r, footprint.color.g, footprint.color.b, footprint.color.a = (*route_color, footprint_alpha)
        markers.markers.append(footprint)
        marker_id += 1

        body = self._base_marker(marker_id, Marker.CUBE, "collision_bodies", frame)
        body.pose.position.x = center_x
        body.pose.position.y = center_y
        body.pose.position.z = center_z
        body.pose.orientation.z = math.sin(item.yaw_rad / 2.0)
        body.pose.orientation.w = math.cos(item.yaw_rad / 2.0)
        body.scale.x = size_x
        body.scale.y = size_y
        body.scale.z = size_z
        body_alpha = 0.38 if self.sim.config.use_mesh_markers and item.mesh else 0.95
        if item.jammed or item.state in {"blocked", "queued_for_stage"}:
            body_alpha = max(body_alpha, 0.55)
        body.color.r, body.color.g, body.color.b, body.color.a = (*route_color, body_alpha)
        markers.markers.append(body)
        marker_id += 1

        item_pose_x = center_x
        item_pose_y = center_y
        item_pose_z = center_z
        if self.sim.config.use_mesh_markers and item.mesh:
            mesh = self._base_marker(marker_id, Marker.MESH_RESOURCE, "items", frame)
            mesh_center, _ = self._mesh_bounds(item.mesh)
            offset_x, offset_y, offset_z = self._mesh_center_offset_world(mesh_center, item.yaw_rad)
            mesh.pose.position.x = center_x - offset_x
            mesh.pose.position.y = center_y - offset_y
            mesh.pose.position.z = center_z - offset_z
            qx, qy, qz, qw = quaternion_from_euler(math.pi / 2.0, 0.0, item.yaw_rad)
            mesh.pose.orientation.x = qx
            mesh.pose.orientation.y = qy
            mesh.pose.orientation.z = qz
            mesh.pose.orientation.w = qw
            mesh.scale.x = mesh.scale.y = mesh.scale.z = 0.001
            mesh.mesh_resource = f"package://robozon_conveyor_sim/models/test_objects/{item.mesh}"
            mesh.mesh_use_embedded_materials = True
            mesh.color.r, mesh.color.g, mesh.color.b, mesh.color.a = (*route_color, 0.92)
            markers.markers.append(mesh)
            marker_id += 1
            item_pose_x = center_x
            item_pose_y = center_y
            item_pose_z = center_z

        label = self._base_marker(marker_id, Marker.TEXT_VIEW_FACING, "labels", frame)
        label.pose.position.x = item_pose_x
        label.pose.position.y = item_pose_y
        label.pose.position.z = item_pose_z + size_z / 2.0 + 0.09
        label.scale.z = 0.055
        label.color.r, label.color.g, label.color.b, label.color.a = 0.95, 0.97, 1.0, 0.9
        label.text = f"#{item.item_id} {item.route or '?'} {item.active_stage or item.state}"
        markers.markers.append(label)
        return marker_id + 1

    def _support_z(self) -> float:
        cfg = self.sim.config
        return cfg.height_m + cfg.roller_diameter_m + 0.004

    def _item_center_z(self, item: ItemState) -> float:
        return self._support_z() + item.size_m[2] / 2.0

    def _mesh_bounds(self, mesh: str) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
        cached = self._mesh_bounds_cache.get(mesh)
        if cached is not None:
            return cached

        path = self.package_share / "models" / "test_objects" / mesh
        data = path.read_bytes()
        vertices = self._read_binary_stl_vertices(data)
        if not vertices:
            vertices = self._read_ascii_stl_vertices(data)
        if not vertices:
            bounds = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
            self._mesh_bounds_cache[mesh] = bounds
            return bounds

        mins = [min(vertex[index] for vertex in vertices) for index in range(3)]
        maxs = [max(vertex[index] for vertex in vertices) for index in range(3)]
        center_m = tuple((mins[index] + maxs[index]) * 0.5 / 1000.0 for index in range(3))
        size_m = tuple((maxs[index] - mins[index]) / 1000.0 for index in range(3))
        bounds = (center_m, size_m)
        self._mesh_bounds_cache[mesh] = bounds
        return bounds

    def _read_binary_stl_vertices(self, data: bytes) -> list[tuple[float, float, float]]:
        if len(data) < 84:
            return []
        triangle_count = struct.unpack("<I", data[80:84])[0]
        expected_size = 84 + triangle_count * 50
        if expected_size != len(data):
            return []

        vertices = []
        offset = 84
        for _ in range(triangle_count):
            offset += 12
            for _ in range(3):
                vertices.append(struct.unpack("<fff", data[offset : offset + 12]))
                offset += 12
            offset += 2
        return vertices

    def _read_ascii_stl_vertices(self, data: bytes) -> list[tuple[float, float, float]]:
        vertices = []
        for line in data.decode("utf-8", errors="ignore").splitlines():
            parts = line.strip().split()
            if len(parts) != 4 or parts[0] != "vertex":
                continue
            vertices.append((float(parts[1]), float(parts[2]), float(parts[3])))
        return vertices

    def _mesh_center_offset_world(
        self, mesh_center_m: tuple[float, float, float], yaw_rad: float
    ) -> tuple[float, float, float]:
        local_x, local_y, local_z = mesh_center_m
        rolled_x = local_x
        rolled_y = -local_z
        rolled_z = local_y
        cos_yaw = math.cos(yaw_rad)
        sin_yaw = math.sin(yaw_rad)
        return (
            rolled_x * cos_yaw - rolled_y * sin_yaw,
            rolled_x * sin_yaw + rolled_y * cos_yaw,
            rolled_z,
        )

    def _append_text_marker(self, markers: MarkerArray, marker_id: int, snapshot) -> int:
        metrics = snapshot.metrics
        text = self._base_marker(marker_id, Marker.TEXT_VIEW_FACING, "metrics", "conveyor_base")
        text.pose.position.x = -self.sim.config.length_m / 2.0
        text.pose.position.y = -0.82
        text.pose.position.z = self.sim.config.height_m + 0.45
        text.scale.z = 0.075
        text.color.r, text.color.g, text.color.b, text.color.a = 0.92, 0.96, 1.0, 1.0
        text.text = (
            f"t={snapshot.time_s:5.1f}s | active={metrics.active_count} | "
            f"processed={metrics.processed_count} | rpm={metrics.roller_rpm:4.0f} | "
            f"cycle={metrics.average_cycle_time_s:4.2f}s | jams={metrics.jam_count} | "
            f"blocked={metrics.collision_preventions} | waits={metrics.stage_waits} | "
            f"missed={metrics.missed_filters}"
        )
        markers.markers.append(text)
        return marker_id + 1

    def _base_marker(self, marker_id: int, marker_type: int, namespace: str, frame: str) -> Marker:
        marker = Marker()
        marker.header.frame_id = frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = namespace
        marker.id = marker_id
        marker.type = marker_type
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        return marker

    def _cube_marker(self, marker_id: int, namespace: str, frame: str) -> Marker:
        return self._base_marker(marker_id, Marker.CUBE, namespace, frame)

    def _line_marker(self, marker_id: int, namespace: str, frame: str) -> Marker:
        return self._base_marker(marker_id, Marker.LINE_STRIP, namespace, frame)

    def _text_marker(self, marker_id: int, namespace: str, frame: str) -> Marker:
        return self._base_marker(marker_id, Marker.TEXT_VIEW_FACING, namespace, frame)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = RollerConveyorNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
