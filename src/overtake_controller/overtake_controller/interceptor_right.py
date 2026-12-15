#!/usr/bin/env python3

import math
from dataclasses import dataclass

import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import PoseStamped, Point
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import String
from lidar_processing.scenario_lifecycle import ScenarioLifecycle


@dataclass
class RRTNode:
    x: float
    y: float
    parent: int

    @property
    def pos(self):
        return np.array([self.x, self.y], dtype=float)


class OvertakeInterceptorNode(Node):
    """
    Local RRT overtaking planner.

    Inputs:
      /ego_racecar/odom
      /opp_racecar/odom
      /opp_scan
      /imm_path

    Outputs:
      /overtake_spline       nav_msgs/Path used by the opponent controller
      /driving_mode          FTG / OVERTAKE_ACTIVE
      /rrt_debug             MarkerArray showing the RRT tree + chosen path

    Planning model:
      - The opponent car is the RRT start.
      - A point ahead of the ego car and offset to the selected passing side
        is the RRT goal.
      - LiDAR is used as the local collision checker.
      - The selected path is shortcut-smoothed and resampled at roughly 0.1 m
        spacing so the existing Pure Pursuit controller can track it cleanly.
    """

    def __init__(self):
        super().__init__('overtake_interceptor_right')

        # Scenario reset/shutdown handling from env_manager (same as interceptor.py).
        # Must be created before the subscriptions/timer: it wraps these
        # callbacks so they only run during RUNNING and are ignored while the
        # cars are being reset between scenarios.
        self.lifecycle = ScenarioLifecycle(self, self.reset_scenario, (
            'ego_odom_callback', 'opp_odom_callback', 'imm_path_callback',
            'scan_callback', 'continuous_rrt_update'), allowed_phases=('RUNNING',))

        # ---------------- ROS I/O ----------------
        self.ego_odom_sub = self.create_subscription(
            Odometry, '/ego_racecar/odom', self.ego_odom_callback, 10
        )
        self.scan_sub = self.create_subscription(
            LaserScan, '/opp_scan', self.scan_callback, 10
        )
        self.opp_odom_sub = self.create_subscription(
            Odometry, '/opp_racecar/odom', self.opp_odom_callback, 10
        )
        self.imm_sub = self.create_subscription(
            Path, '/imm_path', self.imm_path_callback, 10
        )

        # Optional status coming from your controller.
        self.status_sub = self.create_subscription(
            String, '/overtake_status', self.status_callback, 10
        )

        self.overtake_path_pub = self.create_publisher(
            Path, '/overtake_spline', 10
        )
        self.mode_pub = self.create_publisher(
            String, '/driving_mode', 10
        )
        self.rrt_debug_pub = self.create_publisher(
            MarkerArray, '/rrt_debug', 10
        )

        # ---------------- Vehicle state ----------------
        self.ego_x = self.ego_y = self.ego_yaw = self.ego_speed = 0.0
        self.opp_x = self.opp_y = self.opp_yaw = self.opp_speed = 0.0

        self.ego_data_received = False
        self.opp_data_received = False
        self.imm_data_received = False

        self.scan_ranges = np.array([], dtype=float)
        self.scan_angle_min = 0.0
        self.scan_angle_inc = 0.0
        self.scan_range_max = float('inf')

        # ---------------- Overtake geometry ----------------
        self.car_width = 0.30
        self.lateral_clearance = 0.95
        self.overtake_distance = 4.0

        # Start planning only when the cars are reasonably close.
        self.max_display_distance = 3.5
        self.min_ego_distance = 0.0

        # ---------------- RRT parameters ----------------
        self.rrt_max_iterations = 700
        self.rrt_step_size = 0.35
        self.rrt_goal_tolerance = 0.45
        self.rrt_goal_sample_rate = 0.22
        self.rrt_search_half_width = 1.75

        # FORWARD-ONLY RRT CONSTRAINTS
        # Do not let the tree grow behind the opponent. This prevents the
        # planner from finding loop/U-turn solutions that point the car 180 deg
        # away from the racing direction.
        self.rrt_backtrack_allowance = 0.0
        self.max_edge_heading_from_vehicle = math.radians(82.0)
        self.max_branch_turn_angle = math.radians(60.0)
        self.min_goal_forward_distance = 1.5

        self.segment_check_resolution = 0.08

        # Vehicle-radius-style collision buffer.
        self.collision_radius = (self.car_width / 2.0) + 0.12

        # Output path spacing. Your Pure Pursuit controller assumes about 0.1 m.
        self.output_path_spacing = 0.10

        # Publish search tree every N accepted nodes while RRT is running.
        self.debug_publish_stride = 8

        self.rng = np.random.default_rng()

        # ---------------- Planner state ----------------
        self.current_mode = "FTG"
        self.current_side = "right"
        self.controller_status = "FTG"

        self.locked_spline = None
        self.last_tree_nodes = []
        self.last_goal = None
        self.last_start = None

        self.debug_counter = 0

        self.create_timer(0.05, self.continuous_rrt_update)
        self.get_logger().info(
            "RRT RIGHT-ONLY OVERTAKE PLANNER started: search tree=/rrt_debug, path=/overtake_spline"
        )

    # ============================================================
    # ROS callbacks
    # ============================================================

    def reset_scenario(self, _message):
        """Forget everything from the previous scenario (called by env_manager reset)."""
        self.locked_spline = None
        self.last_tree_nodes = []
        self.last_goal = None
        self.last_start = None
        self.ego_data_received = self.opp_data_received = self.imm_data_received = False
        self.ego_speed = self.opp_speed = 0.0
        self.scan_ranges = np.array([], dtype=float)
        self.controller_status = "FTG"
        self.publish_empty_path()
        self.clear_rrt_markers()
        self.set_mode("FTG")

    def status_callback(self, msg):
        self.controller_status = msg.data

    def set_mode(self, new_mode):
        if new_mode != self.current_mode:
            self.get_logger().info(
                f"PLANNER TRANSITION: {self.current_mode} -> {new_mode}"
            )
            self.current_mode = new_mode
            self.mode_pub.publish(String(data=self.current_mode))

    def ego_odom_callback(self, msg):
        self.ego_x = msg.pose.pose.position.x
        self.ego_y = msg.pose.pose.position.y
        self.ego_yaw = self.quat_to_yaw(msg.pose.pose.orientation)
        self.ego_speed = math.hypot(
            msg.twist.twist.linear.x,
            msg.twist.twist.linear.y
        )
        self.ego_data_received = True

    def opp_odom_callback(self, msg):
        self.opp_yaw = self.quat_to_yaw(msg.pose.pose.orientation)
        self.opp_speed = math.hypot(
            msg.twist.twist.linear.x,
            msg.twist.twist.linear.y
        )

        # Keep your old behavior: once IMM is available, use the IMM point
        # as the planning origin instead of overwriting it with odometry.
        if not self.imm_data_received:
            self.opp_x = msg.pose.pose.position.x
            self.opp_y = msg.pose.pose.position.y

        self.opp_data_received = True

    def imm_path_callback(self, msg):
        if len(msg.poses) > 0:
            self.opp_x = msg.poses[0].pose.position.x
            self.opp_y = msg.poses[0].pose.position.y
            self.imm_data_received = True

    def scan_callback(self, msg):
        self.scan_ranges = np.asarray(msg.ranges, dtype=float)
        self.scan_angle_min = msg.angle_min
        self.scan_angle_inc = msg.angle_increment
        self.scan_range_max = msg.range_max

    # ============================================================
    # Main planner loop
    # ============================================================

    def continuous_rrt_update(self):
        self.debug_counter += 1

        if not (self.ego_data_received and self.opp_data_received):
            return

        # Once the opponent has passed the ego by enough distance, the maneuver
        # is considered complete. Clear both the controller path and RViz tree.
        if not self.is_ego_still_ahead():
            if self.locked_spline is not None:
                self.get_logger().info("Overtake finished. Returning to FTG.")

            self.locked_spline = None
            self.last_tree_nodes = []
            self.last_goal = None
            self.last_start = None

            self.publish_empty_path()
            self.clear_rrt_markers()
            self.set_mode("FTG")
            return

        # Once a path has been selected, freeze it. Pure Pursuit will walk
        # forward through it while we continuously republish it and its marker.
        if self.locked_spline is not None:
            self.publish_path(self.locked_spline)
            self.publish_rrt_markers(
                self.last_tree_nodes,
                self.locked_spline,
                self.last_start,
                self.last_goal,
                planning=False
            )
            self.set_mode("OVERTAKE_ACTIVE")
            return

        ego_pos = np.array([self.ego_x, self.ego_y], dtype=float)
        opp_pos = np.array([self.opp_x, self.opp_y], dtype=float)
        distance = np.linalg.norm(ego_pos - opp_pos)

        if not (
            self.min_ego_distance <= distance < self.max_display_distance
        ):
            self.publish_empty_path()
            self.clear_rrt_markers()
            self.set_mode("FTG")
            return

        self.current_side = "right"  # Locked: RIGHT overtakes only

        path, tree_nodes, start, goal = self.generate_safe_rrt()

        self.last_tree_nodes = tree_nodes
        self.last_start = start
        self.last_goal = goal

        if path is not None:
            self.locked_spline = path
            self.publish_path(path)
            self.publish_rrt_markers(
                tree_nodes, path, start, goal, planning=False
            )
            self.set_mode("OVERTAKE_ACTIVE")
            self.get_logger().info(
                f"RRT path selected on {self.current_side.upper()} side "
                f"with {len(path)} output points."
            )
        else:
            self.publish_empty_path()
            self.publish_rrt_markers(
                tree_nodes, None, start, goal, planning=False
            )
            self.set_mode("FTG")

            if self.debug_counter % 20 == 0:
                self.get_logger().warning(
                    "RRT could not find a collision-free overtake path."
                )

    def is_ego_still_ahead(self):
        """
        Same basic completion idea as your original interceptor.

        Positive projection -> ego is ahead of opponent.
        Once ego is more than ~1.5 m behind the opponent, the pass is complete.
        """
        dx = self.ego_x - self.opp_x
        dy = self.ego_y - self.opp_y

        hx = math.cos(self.opp_yaw)
        hy = math.sin(self.opp_yaw)

        longitudinal = dx * hx + dy * hy
        return longitudinal > -1.5

    # ============================================================
    # Side selection
    # ============================================================

    def update_overtake_side(self):
        """Lock the planner to the RIGHT side only."""
        self.current_side = "right"

    # ============================================================
    # RRT generation
    # ============================================================

    def generate_safe_rrt(self):
        """
        Generate an RRT on the RIGHT passing side only.

        Unlike the original planner, this version never falls back to the
        opposite side if planning fails.
        """
        self.current_side = "right"
        return self.run_rrt("right")

    def run_rrt(self, side):
        start = np.array([self.opp_x, self.opp_y], dtype=float)
        goal = self.compute_goal(side)

        nodes = [
            RRTNode(float(start[0]), float(start[1]), -1)
        ]

        # If the goal itself lies in a wall/obstacle, there is no point
        # building a large tree toward it.
        if not self.point_is_collision_free(goal):
            self.publish_rrt_markers(
                nodes, None, start, goal, planning=True
            )
            return None, nodes, start, goal

        accepted_since_debug = 0

        for _ in range(self.rrt_max_iterations):
            sample = self.sample_rrt_point(start, goal)

            nearest_idx = self.nearest_node_index(nodes, sample)
            nearest = nodes[nearest_idx].pos

            new_pos = self.steer(nearest, sample)

            # HARD DIRECTION CONSTRAINTS:
            # 1) node must stay in the forward search corridor
            # 2) edge must keep a positive forward component relative to the car
            # 3) branch cannot make an Ackermann-unfriendly sharp reversal
            if not self.point_inside_search_region(new_pos, start, goal):
                continue

            if not self.segment_is_forward_progress(nearest, new_pos):
                continue

            if not self.branch_turn_is_valid(nodes, nearest_idx, new_pos):
                continue

            if not self.segment_is_collision_free(nearest, new_pos):
                continue

            nodes.append(
                RRTNode(
                    float(new_pos[0]),
                    float(new_pos[1]),
                    nearest_idx
                )
            )
            new_idx = len(nodes) - 1
            accepted_since_debug += 1

            # Show the tree growing in RViz while planning.
            if accepted_since_debug >= self.debug_publish_stride:
                self.publish_rrt_markers(
                    nodes, None, start, goal, planning=True
                )
                accepted_since_debug = 0

            # Goal connection test.
            if np.linalg.norm(new_pos - goal) <= self.rrt_goal_tolerance:
                if (
                    self.segment_is_forward_progress(new_pos, goal)
                    and self.branch_turn_is_valid(nodes, new_idx, goal)
                    and self.segment_is_collision_free(new_pos, goal)
                ):
                    nodes.append(
                        RRTNode(
                            float(goal[0]),
                            float(goal[1]),
                            new_idx
                        )
                    )

                    raw_path = self.extract_path(nodes, len(nodes) - 1)
                    smooth_path = self.shortcut_path(raw_path)
                    dense_path = self.resample_path(
                        smooth_path,
                        self.output_path_spacing
                    )

                    self.publish_rrt_markers(
                        nodes, dense_path, start, goal, planning=False
                    )
                    return dense_path, nodes, start, goal

        self.publish_rrt_markers(
            nodes, None, start, goal, planning=False
        )
        return None, nodes, start, goal

    def compute_goal(self, side):
        ego_pos = np.array([self.ego_x, self.ego_y], dtype=float)
        opp_pos = np.array([self.opp_x, self.opp_y], dtype=float)

        ego_forward = np.array(
            [math.cos(self.ego_yaw), math.sin(self.ego_yaw)],
            dtype=float
        )
        opp_forward = np.array(
            [math.cos(self.opp_yaw), math.sin(self.opp_yaw)],
            dtype=float
        )

        if side == "left":
            lateral = np.array(
                [-ego_forward[1], ego_forward[0]],
                dtype=float
            )
        else:
            lateral = np.array(
                [ego_forward[1], -ego_forward[0]],
                dtype=float
            )

        # Normal overtake goal: ahead of ego and offset to the passing side.
        goal = (
            ego_pos
            + self.overtake_distance * ego_forward
            + self.lateral_clearance * lateral
        )

        # Safety guard: on a sharp corner or noisy pose estimate the candidate
        # goal can mathematically land beside/behind the opponent. Force it to
        # remain at least min_goal_forward_distance ahead in the opponent's
        # current heading, preventing an RRT goal that encourages a U-turn.
        forward_progress = float(np.dot(goal - opp_pos, opp_forward))
        if forward_progress < self.min_goal_forward_distance:
            goal = goal + (
                self.min_goal_forward_distance - forward_progress
            ) * opp_forward

        return goal

    def sample_rrt_point(self, start, goal):
        # Goal bias greatly speeds up a local racing RRT.
        if self.rng.random() < self.rrt_goal_sample_rate:
            return goal.copy()

        forward = goal - start
        total = np.linalg.norm(forward)

        if total < 1e-6:
            return goal.copy()

        forward /= total
        lateral = np.array([-forward[1], forward[0]], dtype=float)

        # Sample mainly along a corridor from the opponent to the pass goal.
        s = self.rng.uniform(
            -self.rrt_backtrack_allowance,
            total + 0.75
        )
        d = self.rng.uniform(
            -self.rrt_search_half_width,
            self.rrt_search_half_width
        )

        return start + s * forward + d * lateral

    def point_inside_search_region(self, point, start, goal):
        forward = goal - start
        total = np.linalg.norm(forward)

        if total < 1e-6:
            return False

        forward /= total
        lateral = np.array([-forward[1], forward[0]], dtype=float)

        rel = point - start
        s = float(np.dot(rel, forward))
        d = float(np.dot(rel, lateral))

        # Additional race-direction check in the opponent's own heading frame.
        # A candidate node is never allowed behind the RRT start.
        opp_forward = np.array(
            [math.cos(self.opp_yaw), math.sin(self.opp_yaw)],
            dtype=float
        )
        vehicle_forward_progress = float(np.dot(rel, opp_forward))

        return (
            -self.rrt_backtrack_allowance <= s <= total + 0.9
            and abs(d) <= self.rrt_search_half_width
            and vehicle_forward_progress >= 0.0
        )

    def segment_is_forward_progress(self, p0, p1):
        """Reject any RRT/path segment that points too far backward.

        The segment direction must remain within
        max_edge_heading_from_vehicle of the opponent's current heading.
        With the default 82 deg limit, every accepted edge has a positive
        forward component, so a 180-degree reversal cannot be constructed.
        """
        delta = np.asarray(p1, dtype=float) - np.asarray(p0, dtype=float)
        distance = np.linalg.norm(delta)

        if distance < 1e-9:
            return False

        edge_dir = delta / distance
        opp_forward = np.array(
            [math.cos(self.opp_yaw), math.sin(self.opp_yaw)],
            dtype=float
        )

        min_dot = math.cos(self.max_edge_heading_from_vehicle)
        return float(np.dot(edge_dir, opp_forward)) >= min_dot

    def branch_turn_is_valid(self, nodes, parent_idx, new_pos):
        """Limit the heading change from one RRT edge to the next.

        This prevents a branch from zig-zagging into a near U-turn even when
        individual nodes are still technically in front of the start.
        """
        parent = nodes[parent_idx]
        parent_pos = parent.pos
        new_delta = np.asarray(new_pos, dtype=float) - parent_pos
        new_len = np.linalg.norm(new_delta)

        if new_len < 1e-9:
            return False

        new_dir = new_delta / new_len

        if parent.parent < 0:
            previous_dir = np.array(
                [math.cos(self.opp_yaw), math.sin(self.opp_yaw)],
                dtype=float
            )
        else:
            grandparent_pos = nodes[parent.parent].pos
            previous_delta = parent_pos - grandparent_pos
            previous_len = np.linalg.norm(previous_delta)
            if previous_len < 1e-9:
                return False
            previous_dir = previous_delta / previous_len

        dot_value = float(np.clip(np.dot(previous_dir, new_dir), -1.0, 1.0))
        turn_angle = math.acos(dot_value)
        return turn_angle <= self.max_branch_turn_angle

    @staticmethod
    def nearest_node_index(nodes, sample):
        pts = np.array([[n.x, n.y] for n in nodes], dtype=float)
        distances = np.linalg.norm(pts - sample, axis=1)
        return int(np.argmin(distances))

    def steer(self, start, target):
        delta = target - start
        dist = np.linalg.norm(delta)

        if dist <= self.rrt_step_size:
            return target.copy()

        return start + (self.rrt_step_size / dist) * delta

    # ============================================================
    # LiDAR collision checking
    # ============================================================

    def segment_is_collision_free(self, p0, p1):
        distance = np.linalg.norm(p1 - p0)

        if distance < 1e-9:
            return self.point_is_collision_free(p0)

        count = max(
            2,
            int(math.ceil(distance / self.segment_check_resolution)) + 1
        )

        for alpha in np.linspace(0.0, 1.0, count):
            point = p0 + alpha * (p1 - p0)
            if not self.point_is_collision_free(point):
                return False

        return True

    def point_is_collision_free(self, point):
        # Before the first scan arrives, do not invent obstacles.
        if len(self.scan_ranges) == 0 or self.scan_angle_inc <= 0.0:
            return True

        dx = float(point[0] - self.opp_x)
        dy = float(point[1] - self.opp_y)
        distance = math.hypot(dx, dy)

        # The start is the vehicle itself.
        if distance < 0.05:
            return True

        local_angle = math.atan2(dy, dx) - self.opp_yaw
        local_angle = (local_angle + math.pi) % (2.0 * math.pi) - math.pi

        center_idx = int(
            round(
                (local_angle - self.scan_angle_min)
                / max(self.scan_angle_inc, 1e-9)
            )
        )

        if not (0 <= center_idx < len(self.scan_ranges)):
            # Outside the LiDAR FOV -> reject it rather than blindly driving
            # into unobserved space.
            return False

        # Check a small angular window because the car has nonzero width.
        angular_half_width = math.atan2(
            self.collision_radius,
            max(distance, 0.10)
        )
        index_radius = max(
            1,
            int(
                math.ceil(
                    angular_half_width
                    / max(self.scan_angle_inc, 1e-9)
                )
            )
        )

        lo = max(0, center_idx - index_radius)
        hi = min(len(self.scan_ranges), center_idx + index_radius + 1)

        valid = []
        for r in self.scan_ranges[lo:hi]:
            if math.isfinite(r) and r > 0.05:
                valid.append(float(r))

        if not valid:
            # inf generally means no return / open space.
            return True

        nearest_obstacle = min(valid)

        # Collision if the candidate point gets within our inflated radius
        # of the first LiDAR return in that direction.
        return distance < (nearest_obstacle - self.collision_radius)

    # ============================================================
    # Path extraction / smoothing / resampling
    # ============================================================

    @staticmethod
    def extract_path(nodes, goal_idx):
        reversed_path = []
        idx = goal_idx

        while idx >= 0:
            reversed_path.append(nodes[idx].pos)
            idx = nodes[idx].parent

        reversed_path.reverse()
        return np.asarray(reversed_path, dtype=float)

    def shortcut_path(self, path):
        """
        Greedy line-of-sight shortcutting.

        RRT paths are normally jagged. This removes unnecessary intermediate
        branches whenever a straight segment is still collision-free.
        """
        if path is None or len(path) <= 2:
            return path

        result = [path[0]]
        i = 0

        while i < len(path) - 1:
            chosen = i + 1

            # Try to connect as far forward as possible.
            for j in range(len(path) - 1, i, -1):
                # Shortcutting must preserve the same forward-only rule used
                # during RRT growth; otherwise smoothing could reintroduce a
                # backward/U-turn segment after the tree itself was valid.
                if (
                    self.segment_is_forward_progress(path[i], path[j])
                    and self.segment_is_collision_free(path[i], path[j])
                ):
                    chosen = j
                    break

            result.append(path[chosen])
            i = chosen

        return np.asarray(result, dtype=float)

    @staticmethod
    def resample_path(path, spacing):
        if path is None or len(path) == 0:
            return None

        if len(path) == 1:
            return path.copy()

        output = [path[0].copy()]

        for i in range(len(path) - 1):
            p0 = path[i]
            p1 = path[i + 1]

            delta = p1 - p0
            distance = np.linalg.norm(delta)

            if distance < 1e-9:
                continue

            steps = max(1, int(math.ceil(distance / spacing)))

            for k in range(1, steps + 1):
                alpha = k / steps
                output.append(p0 + alpha * delta)

        return np.asarray(output, dtype=float)

    # ============================================================
    # ROS Path publishing
    # ============================================================

    def publish_path(self, path_points):
        path_msg = Path()
        path_msg.header.frame_id = "map"
        path_msg.header.stamp = self.get_clock().now().to_msg()

        for i, point in enumerate(path_points):
            pose = PoseStamped()
            pose.header.frame_id = "map"
            pose.header.stamp = path_msg.header.stamp

            pose.pose.position.x = float(point[0])
            pose.pose.position.y = float(point[1])
            pose.pose.position.z = 0.1

            if i < len(path_points) - 1:
                next_point = path_points[i + 1]
                yaw = math.atan2(
                    next_point[1] - point[1],
                    next_point[0] - point[0]
                )
            elif i > 0:
                prev_point = path_points[i - 1]
                yaw = math.atan2(
                    point[1] - prev_point[1],
                    point[0] - prev_point[0]
                )
            else:
                yaw = self.opp_yaw

            pose.pose.orientation.z = math.sin(yaw / 2.0)
            pose.pose.orientation.w = math.cos(yaw / 2.0)

            path_msg.poses.append(pose)

        self.overtake_path_pub.publish(path_msg)

    def publish_empty_path(self):
        path_msg = Path()
        path_msg.header.frame_id = "map"
        path_msg.header.stamp = self.get_clock().now().to_msg()
        self.overtake_path_pub.publish(path_msg)

    # ============================================================
    # RViz visualization
    # ============================================================

    def publish_rrt_markers(
        self,
        nodes,
        selected_path,
        start,
        goal,
        planning
    ):
        markers = MarkerArray()
        stamp = self.get_clock().now().to_msg()

        # 1) Entire RRT search tree.
        tree = Marker()
        tree.header.frame_id = "map"
        tree.header.stamp = stamp
        tree.ns = "rrt_tree"
        tree.id = 0
        tree.type = Marker.LINE_LIST
        tree.action = Marker.ADD
        tree.scale.x = 0.04

        # Red search/debug branches for higher RViz visibility.
        tree.color.r = 1.0
        tree.color.g = 0.0
        tree.color.b = 0.0
        tree.color.a = 0.85 if planning else 0.55

        for i, node in enumerate(nodes):
            if node.parent < 0:
                continue

            parent = nodes[node.parent]

            p0 = Point()
            p0.x = float(parent.x)
            p0.y = float(parent.y)
            p0.z = 0.05

            p1 = Point()
            p1.x = float(node.x)
            p1.y = float(node.y)
            p1.z = 0.05

            tree.points.append(p0)
            tree.points.append(p1)

        markers.markers.append(tree)

        # 2) Selected RRT path. Keep publishing this while the maneuver is active.
        chosen = Marker()
        chosen.header.frame_id = "map"
        chosen.header.stamp = stamp
        chosen.ns = "rrt_selected_path"
        chosen.id = 1
        chosen.type = Marker.LINE_STRIP

        if selected_path is None or len(selected_path) == 0:
            chosen.action = Marker.DELETE
        else:
            chosen.action = Marker.ADD
            chosen.scale.x = 0.09
            chosen.color.r = 0.05
            chosen.color.g = 1.0
            chosen.color.b = 0.15
            chosen.color.a = 1.0

            for xy in selected_path:
                p = Point()
                p.x = float(xy[0])
                p.y = float(xy[1])
                p.z = 0.10
                chosen.points.append(p)

        markers.markers.append(chosen)

        # 3) Start point.
        start_marker = Marker()
        start_marker.header.frame_id = "map"
        start_marker.header.stamp = stamp
        start_marker.ns = "rrt_start"
        start_marker.id = 2
        start_marker.type = Marker.SPHERE

        if start is None:
            start_marker.action = Marker.DELETE
        else:
            start_marker.action = Marker.ADD
            start_marker.pose.position.x = float(start[0])
            start_marker.pose.position.y = float(start[1])
            start_marker.pose.position.z = 0.12
            start_marker.pose.orientation.w = 1.0
            start_marker.scale.x = 0.22
            start_marker.scale.y = 0.22
            start_marker.scale.z = 0.22
            start_marker.color.r = 0.1
            start_marker.color.g = 0.5
            start_marker.color.b = 1.0
            start_marker.color.a = 1.0

        markers.markers.append(start_marker)

        # 4) Goal point.
        goal_marker = Marker()
        goal_marker.header.frame_id = "map"
        goal_marker.header.stamp = stamp
        goal_marker.ns = "rrt_goal"
        goal_marker.id = 3
        goal_marker.type = Marker.SPHERE

        if goal is None:
            goal_marker.action = Marker.DELETE
        else:
            goal_marker.action = Marker.ADD
            goal_marker.pose.position.x = float(goal[0])
            goal_marker.pose.position.y = float(goal[1])
            goal_marker.pose.position.z = 0.12
            goal_marker.pose.orientation.w = 1.0
            goal_marker.scale.x = 0.26
            goal_marker.scale.y = 0.26
            goal_marker.scale.z = 0.26
            goal_marker.color.r = 1.0
            goal_marker.color.g = 0.1
            goal_marker.color.b = 0.1
            goal_marker.color.a = 1.0

        markers.markers.append(goal_marker)

        self.rrt_debug_pub.publish(markers)

    def clear_rrt_markers(self):
        msg = MarkerArray()
        marker = Marker()
        marker.header.frame_id = "map"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.action = Marker.DELETEALL
        msg.markers.append(marker)
        self.rrt_debug_pub.publish(msg)

    # ============================================================
    # Utility
    # ============================================================

    @staticmethod
    def quat_to_yaw(q):
        return math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )


def main(args=None):
    rclpy.init(args=args)
    node = OvertakeInterceptorNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
