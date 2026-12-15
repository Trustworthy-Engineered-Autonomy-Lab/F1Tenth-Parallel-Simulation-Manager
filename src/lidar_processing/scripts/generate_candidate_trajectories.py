#!/usr/bin/env python3

import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point, TwistStamped
from std_msgs.msg import Int32
from scipy.interpolate import make_smoothing_spline
from racetrack_utilities.racetrack_utilities import RacetrackUtilities
from rrt_planner.rrt_planner import RRTStarPlanner
from stackelberg import pick_trajectory
from lidar_processing.scenario_lifecycle import ScenarioLifecycle
from diverse_opponent_trajectories_node import (Roadmap, build_roadmap_from_splines, diverse_roadmap_search,
                                                path_to_xy as roadmap_path_to_xy, bspline_smooth)

# Number of sampled opponent starting points we accept per planning cycle.
NUM_START_POINTS = 5


class OpponentIntentPredictor(Node):
    def __init__(self):
        super().__init__('opponent_intent_predictor')

        # ---- parameters -------------------------------------------------
        self.path_resolution = 40
        self.plan_period = 0.1            # RRT* planning rate (gated on new starting points)
        self.marker_lifetime = 3.5 * self.plan_period   # expire fast, never linger
        self.max_start_age = 0.5          # drop starting points older than this [s]
        self.opponent_velocity = 2.5
        self.ego_velocity = 1.5
        # The Stackelberg game uses the IMM's opponent speed and the ego's measured
        # speed; the constants above are the fallback when either is unusable.
        self.min_game_velocity = 0.3      # m/s, below this a speed is treated as unusable
        self.max_game_velocity = 10.0     # m/s, rejects a diverged IMM estimate
        self.max_imm_velocity_age = 0.5   # s, drop IMM velocity estimates older than this
        # With no usable IMM speed yet this scenario, assume an opponent this much faster
        # than the ego (an overtaker has to be faster to pass).
        self.opp_speed_margin = 0.4       # m/s
        self.d_goals = np.linspace(-0.8, 0.8, 5)
        self.d_clear = 0.5
        # +-0.65 still leaves < a car width (0.31 m) to the wall, so the outer lanes fully block,
        # and < 1% of them put the car's footprint into the wall; from +-0.75 up, short lanes mostly do
        self.ego_d_candidates = np.linspace(-0.65, 0.65, 5)
        # Lane-change length [m] per candidate above. The blocking lanes leave the
        # centerline fast; only the return-to-center lane (d = 0) keeps the gentle default.
        self.ego_lane_change_lengths = [1.5, 1.2, 2.2, 1.2, 1.5]
        self.d_limit = 0.8
        self.smoothing_lam = 0.5      # make_smoothing_spline lam (t normalised to [0, 1])
        self.n_fit_points = 40       # RRT polyline is resampled to this many points (must be >= 5)
        self.max_s_clearance = 5.0
        self.lane_change_length = 2.2    # reach the blocking lane within the controller's lookahead
        # Still plan against an opponent that is close or alongside (up to this far ahead of
        # the ego): with a rear blind spot, that is usually when LiDAR first sees it.
        self.max_opp_lead = 0.25         # m
        # Floor on the estimated time to be overtaken, so a close opponent still gets ego
        # lanes long enough to finish the longest lane change (2.2 m at 1.5 m/s ~ 1.47 s).
        self.min_overtake_time = 1.5     # s

        # roadmap search over the RRT* opponent paths (same values as diverse_opponent_trajectories_node)
        self.roadmap_k = 3                # diverse opponent trajectories fed to the Stackelberg game
        self.roadmap_min_distance = 0.5   # min Jaccard edge distance to already-picked paths
        self.roadmap_cost_slack = 2.0     # drop candidates costing > slack * cheapest
        self.roadmap_candidate_pool = 25
        self.roadmap_node_res = 0.20      # m, interior fusion grid
        self.roadmap_goal_res = 0.60      # m, endpoint clustering grid
        self.roadmap_min_spline_len = 0.30
        self.roadmap_smooth_points = 40   # resampled points per diverse trajectory
        self.roadmap_smooth_s = 0.3       # B-spline smoothing factor

        self.rutil = RacetrackUtilities("/sim_ws/src/lidar_processing/scripts/Spielberg_map.csv")
        self.declare_parameter('rrt_time_budget', 0.02)
        self.planner = RRTStarPlanner(max_iter=500, d_limit=self.d_limit, d_clear=self.d_clear,
                                      time_budget=self.get_parameter('rrt_time_budget').value,
                                      step_target_hops=12, step_min=0.5, step_max=3.0)

        # EMA of the measured wall-time of a whole planning cycle [s], from reading
        # the poses to publishing. Both cars are projected forward by it so the
        # cycle plans (and publishes) for where they will be when it finishes,
        # not where they were when it started. Seeded with the RRT* worst case:
        # time_budget applies per plan() call, i.e. per starting point.
        self.plan_duration_est = self.planner.time_budget * NUM_START_POINTS

        self.ego_state = (0.0, 0.0, 0.0)
        self.ego_speed = 0.0              # measured, from odom
        self.imm_opp_speed = None         # IMM estimate, from /imm_opp_velocity
        self.imm_opp_speed_time = None
        self.last_good_opp_speed = None   # last usable IMM estimate this scenario
        self.ego_data_received = False
        self.latest_points = None
        self.latest_stamp = None
        self.points_seq = 0
        self.planned_seq = 0

        # depth-1 queue: if we fall behind we skip to the newest message
        # instead of chewing through a backlog of stale ones.
        latest_qos = QoSProfile(depth=1,
                                history=HistoryPolicy.KEEP_LAST,
                                reliability=ReliabilityPolicy.BEST_EFFORT)

        # Two independent callback groups under a MultiThreadedExecutor so the
        # slow RRT* planning cycle never blocks odom / starting-point reception:
        #   io_group   -- odom + starting points (must stay fresh)
        #   plan_group -- the slow RRT* planning cycle (does all publishing)
        io_group = MutuallyExclusiveCallbackGroup()
        plan_group = MutuallyExclusiveCallbackGroup()
        self.lifecycle = ScenarioLifecycle(
            self, self.reset_scenario, ('ego_odom_callback', 'starting_points_cb', 'imm_velocity_cb'),
            callback_group=io_group, allowed_phases=('RUNNING',))

        self.create_subscription(Odometry, '/ego_racecar/odom',
                                 self.ego_odom_callback, latest_qos,
                                 callback_group=io_group)
        self.create_subscription(Marker, '/starting_points',
                                 self.starting_points_cb, latest_qos,
                                 callback_group=io_group)
        self.create_subscription(TwistStamped, '/imm_opp_velocity',
                                 self.imm_velocity_cb, latest_qos,
                                 callback_group=io_group)
        self.create_timer(self.plan_period, self.plan_timer_cb,
                          callback_group=plan_group)

        # One threat-spline publisher per sampled starting point.
        self.threat_splines_pubs = [
            self.create_publisher(MarkerArray, f'/predicted_opponent_splines_{i}', 10)
            for i in range(NUM_START_POINTS)
        ]
        # Chosen (Stackelberg pick) defensive spline only.
        self.ego_best_defensive_spline_pub = self.create_publisher(
            MarkerArray, '/ego_best_defensive_spline', 10)
        # Every candidate defensive spline (best highlighted green).
        self.ego_candidate_splines_pub = self.create_publisher(
            MarkerArray, '/ego_candidate_splines', 10)
        # Number of opponent overtaking splines generated this cycle.
        self.num_overtaking_splines_pub = self.create_publisher(
            Int32, '/num_overtaking_splines', 10)
        # Roadmap-search output: the opponent trajectories the Stackelberg game uses.
        self.diverse_trajectories_pub = self.create_publisher(
            MarkerArray, '/diverse_opponent_trajectories', 10)

    # ------------------------------------------------------------------
    # Subscribers
    # ------------------------------------------------------------------
    def reset_scenario(self, _message):
        self.ego_data_received = False
        self.ego_speed = 0.0
        self.imm_opp_speed = self.imm_opp_speed_time = None
        self.last_good_opp_speed = None
        self.latest_points = self.latest_stamp = None
        self.points_seq = self.planned_seq = 0
        self.plan_duration_est = self.planner.time_budget * NUM_START_POINTS
        clear = Marker()
        clear.header.frame_id = 'map'
        clear.header.stamp = self.get_clock().now().to_msg()
        clear.action = Marker.DELETEALL
        markers = MarkerArray(markers=[clear])
        for publisher in [*self.threat_splines_pubs, self.ego_best_defensive_spline_pub,
                          self.ego_candidate_splines_pub, self.diverse_trajectories_pub]:
            publisher.publish(markers)
        self.num_overtaking_splines_pub.publish(Int32(data=0))

    def ego_odom_callback(self, msg):
        p = msg.pose.pose.position
        self.ego_state = (p.x, p.y, self.quat_to_yaw(msg.pose.pose.orientation))
        self.ego_speed = msg.twist.twist.linear.x
        self.ego_data_received = True

    def imm_velocity_cb(self, msg: TwistStamped):
        self.imm_opp_speed = msg.twist.linear.z
        self.imm_opp_speed_time = self.get_clock().now()

    def game_velocities(self, ego_speed, now):
        """(ego, opponent) speeds for the Stackelberg game: the measured ego speed
        (its constant when unusable) and the IMM opponent speed. An unusable or
        stale IMM speed falls back to the last usable IMM estimate this scenario,
        or, before there is one, to the ego speed plus opp_speed_margin."""
        def usable(v):
            return v is not None and self.min_game_velocity <= v <= self.max_game_velocity

        ego = ego_speed if usable(ego_speed) else self.ego_velocity
        opp = self.imm_opp_speed
        if (self.imm_opp_speed_time is None
                or (now - self.imm_opp_speed_time).nanoseconds * 1e-9 > self.max_imm_velocity_age):
            opp = None
        if usable(opp):
            self.last_good_opp_speed = opp
        elif self.last_good_opp_speed is not None:
            opp = self.last_good_opp_speed
        else:
            opp = ego + self.opp_speed_margin
        return ego, opp

    def starting_points_cb(self, msg: Marker):
        self.latest_points = [(p.x, p.y) for p in msg.points]
        self.latest_stamp = msg.header.stamp
        self.points_seq += 1

    # ------------------------------------------------------------------
    # Planning
    # ------------------------------------------------------------------

    def plan_timer_cb(self):
        with self.lifecycle.lock:
            if not self.lifecycle.ready:
                return
            generation = self.lifecycle.generation
            if not self.ego_data_received or self.latest_points is None:
                return
            if self.points_seq == self.planned_seq:
                return
            self.planned_seq = self.points_seq
            age = (self.get_clock().now() - Time.from_msg(self.latest_stamp)).nanoseconds * 1e-9
            if age > self.max_start_age:
                return

            points = self.latest_points

            if len(points) == 0: return

            cycle_t0 = time.perf_counter()
            ex, ey, _ = self.ego_state
            ego_speed = self.ego_speed
            game_ego_v, game_opp_v = self.game_velocities(ego_speed, self.get_clock().now())

        s_ego, d_ego = self.rutil.convert_to_frenet(ex, ey)

        # Project both cars forward (constant velocity, along s) by the expected
        # cycle duration: the ego lanes, the RRT* obstacle and goals, and the
        # opponent starts all describe the moment this cycle publishes. Without
        # it everything is published one cycle late and the car is already past
        # the start of its own lanes.
        lead = self.plan_duration_est
        s_ego += ego_speed * lead
        s_ego_goal = s_ego

        starts = []
        for (x, y) in points[:NUM_START_POINTS]:
            s_opp, d_opp = self.rutil.convert_to_frenet(x, y)
            s_opp = self.rutil.unwrap_s(s_opp, s_ego - ego_speed * lead)
            starts.append((s_opp + self.opponent_velocity * lead, d_opp))

        starts = np.asarray(starts, dtype=float)

        threat_paths, opponent_time_paths, max_ot_time = self.generate_opponent_splines_rrt(
            starts, s_ego, d_ego, s_ego_goal)

        ego_time_paths = self.generate_ego_lane_possibilities(s_ego, d_ego, max_ot_time)

        num_overtaking_splines = sum(len(paths) for paths in threat_paths)

        # The roadmap search's diverse trajectories are the opponent's options.
        opponent_paths = self.diverse_opponent_paths(threat_paths)
        best_ego_idx = None
        if opponent_paths and ego_time_paths:
            best_ego_idx = pick_trajectory(ego_time_paths, opponent_paths,
                                           game_ego_v, game_opp_v, self.rutil)

        # Reset callbacks run alongside RRT*. Discard work started on an old
        # scenario and serialize publishing with reset's marker clearing.
        with self.lifecycle.lock:
            if generation != self.lifecycle.generation or not self.lifecycle.ready:
                return
            self.publish_threat_markers(threat_paths)
            self.publish_diverse_trajectories(opponent_paths)
            # Feed the measured cycle time into next cycle's projection (EMA).
            cycle_time = time.perf_counter() - cycle_t0
            self.plan_duration_est += 0.3 * (cycle_time - self.plan_duration_est)
            # markers must outlive the gap to the next cycle or they blink off between cycles
            self.marker_lifetime = max(3.5 * self.plan_period, 1.5 * self.plan_duration_est)
            self.get_logger().info(
                f"planning cycle {1e3 * cycle_time:.0f} ms, projected ego {ego_speed * lead:.2f} m ahead "
                f"({ego_speed:.2f} m/s x {1e3 * lead:.0f} ms), {num_overtaking_splines} RRT* paths -> "
                f"{len(opponent_paths)} diverse opponent trajectories, game speeds "
                f"ego {game_ego_v:.2f} / opp {game_opp_v:.2f} m/s", throttle_duration_sec=1.0)

            # Publish the defensive splines ONLY when overtaking splines were
            # produced this cycle (same trigger as the threat markers) and a
            # defensive lane was actually selected.
            if num_overtaking_splines > 0 and best_ego_idx is not None:
                ego_carts = [self.rutil.convert_to_cartesian_arr(p[:, 1], p[:, 2])
                             for p in ego_time_paths]
                # All candidates -> /ego_candidate_splines (best highlighted green).
                self.publish_ego_candidate_splines(ego_carts, best_ego_idx)
                # Best defence only -> /ego_best_defensive_spline.
                # Holding the current line is a valid game result, but must not
                # replace an active blocking maneuver with a no-op divert/return.
                selected = ego_time_paths[best_ego_idx]
                if abs(selected[-1, 2] - selected[0, 2]) >= 0.1:
                    self.publish_ego_best_defensive_spline([ego_carts[best_ego_idx]])
                self.get_logger().info(
                    f"defensive lane selected: d={ego_time_paths[best_ego_idx][-1, 2]:.2f} m",
                    throttle_duration_sec=1.0)

    def get_rrt_conditions(self, starts, s_ego, d_ego, goals):
        ego_pose_frenet = np.array([s_ego, d_ego])
        distances = ego_pose_frenet[0] - starts[:, 0]
        opp_ot_times = np.maximum(distances / (self.opponent_velocity - self.ego_velocity),
                                  self.min_overtake_time)
        s_clearances = np.minimum((self.ego_velocity) * opp_ot_times, self.max_s_clearance)
        goal_sets = []
        for s_clear in s_clearances:
            goal_sets.append(goals + np.array([s_clear + 1.0, 0.0]))

        return {
            "s_clearances": s_clearances,
            "goals": np.array(goal_sets),
            "opp_ot_times": opp_ot_times
        }


    def generate_opponent_splines_rrt(self, starts, s_ego, d_ego, s_ego_goal):
        # The obstacle sits at s_ego and the goals are built around s_ego_goal
        # (plan_timer_cb passes the same projected position for both).
        self.planner.set_obstacles([(s_ego, d_ego)])
        rrt_goals = np.column_stack((np.full(len(self.d_goals), s_ego_goal), self.d_goals))

        threat_paths = []
        opponent_time_paths = []

        # Catch-up dynamics (opp_ot_times / s_clearances) use the gap between
        # the (projected) ego and opponent starts.
        rrt_conditions_dict = self.get_rrt_conditions(starts, s_ego, d_ego, rrt_goals)
        s_clearances = rrt_conditions_dict["s_clearances"]
        goals = rrt_conditions_dict["goals"]
        max_ot_time = max(rrt_conditions_dict["opp_ot_times"])

        for i, (s_opp, d_opp) in enumerate(starts):
            point_paths = []
            point_time_paths = []

            # opponent already past the ego -> nothing meaningful to plan
            if s_opp < s_ego + self.max_opp_lead:
                # One dedicated RRT* tree per goal: every reachable goal in this
                # start's goal set gets its own collision-free trajectory if one
                # exists. step omitted -> the planner picks a dynamic step per
                # goal, larger for goals that are farther away (see
                # RRTStarPlanner.plan / _dynamic_step).
                courses = self.planner.plan((s_opp, d_opp), goals[i], s_clearances[i])
                for course in courses:
                    if course is None:
                        continue
                    time_path = self.path_to_time_trajectory(course, self.opponent_velocity)
                    if time_path is None:
                        continue
                    cart = self.rutil.convert_to_cartesian_arr(time_path[:, 1], time_path[:, 2])
                    point_paths.append(cart.tolist())
                    point_time_paths.append(time_path)

            threat_paths.append(point_paths)
            opponent_time_paths.append(point_time_paths)

        return threat_paths, opponent_time_paths, max_ot_time

    def diverse_opponent_paths(self, threat_paths):
        """Roadmap search over this cycle's RRT* paths: fuse every start's paths
        into one Roadmap and return up to roadmap_k edge-diverse trajectories as
        smoothed (roadmap_smooth_points, 2) cartesian arrays."""
        splines = [np.asarray(path) for point_paths in threat_paths for path in point_paths]
        if not splines:
            return []

        roadmap, goals = build_roadmap_from_splines(
            splines, self.roadmap_node_res, self.roadmap_goal_res, self.roadmap_min_spline_len)
        if not goals or not roadmap.neighbors(Roadmap.START):
            return []

        try:
            accepted = diverse_roadmap_search(
                roadmap, Roadmap.START, goals, k=self.roadmap_k,
                min_distance=self.roadmap_min_distance,
                candidate_pool=self.roadmap_candidate_pool,
                cost_slack=self.roadmap_cost_slack)
        except Exception as e:  # never let a graph edge-case kill the node
            self.get_logger().warn(f"diverse search failed: {e}")
            return []

        polylines = []
        for path, _cost in accepted:
            xy = roadmap_path_to_xy(roadmap, path)
            if xy.shape[0] >= 2:
                polylines.append(bspline_smooth(xy, self.roadmap_smooth_points, self.roadmap_smooth_s))
        return polylines

    def _ego_lane_path(self, s_ego, d_ego, d_traj, max_ot_time, lane_change_length=None):
        """One constant-speed ego lane as a (path_resolution, 3) [t, s, d] array,
        starting at (s_ego, d_ego) and shifting toward d_traj over lane_change_length
        metres (default self.lane_change_length).

        Complete the lane change over a bounded longitudinal distance so a
        receding-horizon controller sees the blocking offset early. Caller
        guarantees max_ot_time > 0."""
        horizon = min(max_ot_time * self.ego_velocity, self.max_s_clearance)
        T = horizon / self.ego_velocity
        t = np.linspace(0.0, T, self.path_resolution)
        if lane_change_length is None:
            lane_change_length = self.lane_change_length
        u = np.clip(self.ego_velocity * t / lane_change_length, 0.0, 1.0)
        blend = u * u * (3.0 - 2.0 * u)
        s = s_ego + self.ego_velocity * t
        return np.column_stack((t, s, d_ego + (d_traj - d_ego) * blend))

    def generate_ego_lane_possibilities(self, s_ego, d_ego, max_ot_time):
        """Constant-speed ego lanes fanning out to each candidate d, plus (at
        index 0) one that holds d_ego and only moves forward in s -- the
        non-deviating option pick_trajectory weighs defending against. Returns
        [] for a degenerate (non-positive) horizon so selection/publishing
        cleanly produce 'no defence'."""
        if max_ot_time <= 1e-3:
            return []
        lanes = [self._ego_lane_path(s_ego, d_ego, d_ego, max_ot_time)]
        lanes += [self._ego_lane_path(s_ego, d_ego, d_traj, max_ot_time, length)
                  for d_traj, length in zip(self.ego_d_candidates, self.ego_lane_change_lengths)]
        return lanes


    def path_to_time_trajectory(self, P, velocity):
        """RRT waypoints (N,2) -> (path_resolution, 3) array of [t, s, d] at
        constant speed, using smoothing splines to smooth the RRT path."""
        P = np.asarray(P, dtype=float)
        seg = np.hypot(*np.diff(P, axis=0).T)
        P = P[np.concatenate(([True], seg > 1e-6))]
        if len(P) < 2:
            return None

        u = np.concatenate(([0.0], np.cumsum(np.hypot(*np.diff(P, axis=0).T))))
        u_fit = np.linspace(0.0, u[-1], max(5, self.n_fit_points))
        s_fit = np.interp(u_fit, u, P[:, 0])
        d_fit = np.interp(u_fit, u, P[:, 1])

        t_param = np.linspace(0.0, 1.0, len(u_fit))
        spline_s = make_smoothing_spline(t_param, s_fit, lam=self.smoothing_lam)
        spline_d = make_smoothing_spline(t_param, d_fit, lam=self.smoothing_lam)

        uu = np.linspace(0.0, 1.0, 100)
        Q = np.column_stack((spline_s(uu), spline_d(uu)))
        Q[:, 1] = np.clip(Q[:, 1], -self.d_limit, self.d_limit)

        arc = np.concatenate(([0.0], np.cumsum(np.hypot(*np.diff(Q, axis=0).T))))
        if arc[-1] < 1e-6:
            return None
        t = arc / velocity
        ts = np.linspace(0.0, t[-1], self.path_resolution)
        return np.column_stack((ts, np.interp(ts, t, Q[:, 0]), np.interp(ts, t, Q[:, 1])))

    # ------------------------------------------------------------------
    # Publishing
    # ------------------------------------------------------------------
    def _line_marker(self, ns, idx, rgb, path, stamp):
        marker = Marker()
        marker.header.frame_id = "map"
        marker.header.stamp = stamp
        marker.ns = ns
        marker.id = idx
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.scale.x = 0.05
        marker.color.r, marker.color.g, marker.color.b = rgb
        marker.color.a = 0.8
        marker.lifetime.sec = int(self.marker_lifetime)
        marker.lifetime.nanosec = int((self.marker_lifetime - int(self.marker_lifetime)) * 1e9)
        for pt in path:
            p = Point()
            p.x, p.y, p.z = float(pt[0]), float(pt[1]), 0.0
            marker.points.append(p)
        return marker

    def publish_threat_markers(self, threat_paths):
        """Publish the opponent overtaking splines and their count. Returns the
        total number of overtaking splines generated this cycle."""
        # One distinct colour per starting point (NUM_START_POINTS total).
        colors = [
            (1.0, 0.0, 0.0),   # red
            (0.0, 1.0, 0.0),   # green
            (0.0, 0.0, 1.0),   # blue
            (1.0, 0.0, 1.0),   # magenta
            (0.0, 1.0, 1.0),   # cyan
        ]
        stamp = self.get_clock().now().to_msg()
        num_overtaking_splines = 0
        for point_idx, point_paths in enumerate(threat_paths[:NUM_START_POINTS]):
            arr = MarkerArray()
            for idx, path in enumerate(point_paths):
                arr.markers.append(self._line_marker(
                    f"opponent_threats_{point_idx}", idx, colors[point_idx], path, stamp))
            self.threat_splines_pubs[point_idx].publish(arr)
            num_overtaking_splines += len(point_paths)

        # Publish the total count of overtaking splines generated this cycle.
        self.num_overtaking_splines_pub.publish(Int32(data=num_overtaking_splines))
        return num_overtaking_splines

    def publish_diverse_trajectories(self, polylines):
        """Publish the roadmap-search opponent trajectories on
        /diverse_opponent_trajectories, clearing the previous cycle's first."""
        colors = [(1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.3, 1.0)]
        stamp = self.get_clock().now().to_msg()
        arr = MarkerArray()
        clear = Marker()
        clear.header.frame_id = "map"
        clear.header.stamp = stamp
        clear.ns = "diverse_opponent_traj"
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        for idx, xy in enumerate(polylines):
            arr.markers.append(self._line_marker(
                "diverse_opponent_traj", idx, colors[idx % len(colors)], xy, stamp))
        self.diverse_trajectories_pub.publish(arr)

    def publish_ego_best_defensive_spline(self, ego_paths):
        """Publish the chosen (Stackelberg pick) defensive spline on
        /ego_best_defensive_spline."""
        stamp = self.get_clock().now().to_msg()
        arr = MarkerArray()
        for idx, path in enumerate(ego_paths):
            arr.markers.append(self._line_marker(
                "ego_best_defensive_spline", idx, (1.0, 1.0, 0.0), path, stamp))
        self.ego_best_defensive_spline_pub.publish(arr)

    def publish_ego_candidate_splines(self, ego_paths, best_idx=None):
        """Publish every candidate defensive spline on /ego_candidate_splines.
        The best defence (Stackelberg pick) is drawn in green, the rest yellow."""
        stamp = self.get_clock().now().to_msg()
        arr = MarkerArray()
        for idx, path in enumerate(ego_paths):
            rgb = (0.0, 1.0, 0.0) if idx == best_idx else (1.0, 1.0, 0.0)
            arr.markers.append(self._line_marker(
                "ego_candidate_splines", idx, rgb, path, stamp))
        self.ego_candidate_splines_pub.publish(arr)

    @staticmethod
    def quat_to_yaw(q):
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def main(args=None):
    rclpy.init(args=args)
    node = OpponentIntentPredictor()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
