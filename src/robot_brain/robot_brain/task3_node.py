import math
import time
import rclpy
from rclpy.duration import Duration
from std_msgs.msg import String
from geometry_msgs.msg import PointStamped
import tf2_ros
from tf2_geometry_msgs import do_transform_point
from perception_msgs.msg import DetectedBlockArray
from robot_brain.task_mission_base import TaskMissionBase


class Task3KnownPickNode(TaskMissionBase):
    def __init__(self):
        super().__init__('task3_node')

        self.declare_parameter('use_perception', True)
        self.declare_parameter('target_color', 'red')
        self.declare_parameter('b_detection_radius', 0.50)
        self.declare_parameter('min_block_confidence', 0.10)
        self.declare_parameter('perception_wait_sec', 1.5)

        self.use_perception = bool(self.get_parameter('use_perception').value)
        self.target_color = str(self.get_parameter('target_color').value).strip().lower()
        self.b_detection_radius = float(self.get_parameter('b_detection_radius').value)
        self.min_block_confidence = float(self.get_parameter('min_block_confidence').value)
        self.perception_wait_sec = float(self.get_parameter('perception_wait_sec').value)

        self.expected_b_map = self.arena_pose_to_map(self.point_b)
        # Stores latest valid detection near Point B: (map_x, map_y, color, monotonic_ts)
        self.detected_block_b = None

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.target_color_pub = self.create_publisher(String, '/brain/target_color', 10)
        self.blocks_sub = self.create_subscription(
            DetectedBlockArray,
            '/perception/detected_blocks',
            self._blocks_cb,
            10,
        )

        # Republish target color periodically so color_detector_node always stays synced
        self.color_timer = self.create_timer(1.0, self._publish_target_color)
        self._publish_target_color()

    def _publish_target_color(self):
        msg = String()
        msg.data = self.target_color
        self.target_color_pub.publish(msg)

    def _blocks_cb(self, msg: DetectedBlockArray):
        if not self.use_perception:
            return

        exp_bx = self.expected_b_map.pose.position.x
        exp_by = self.expected_b_map.pose.position.y

        best_candidate = None
        best_dist = float('inf')

        for block in msg.blocks:
            color_str = str(block.color).strip().lower()
            if (
                self.target_color
                and self.target_color != 'any'
                and color_str != self.target_color
            ):
                continue

            if float(block.confidence) < self.min_block_confidence:
                continue

            px = float(block.pose.pose.position.x)
            py = float(block.pose.pose.position.y)
            pz = float(block.pose.pose.position.z)

            # Ignore (0, 0, 0) placeholder poses emitted when depth reading is invalid/too close
            if math.hypot(px, py, pz) < 0.05:
                continue

            source_frame = (
                block.pose.header.frame_id
                or msg.header.frame_id
                or 'base_link'
            )

            if source_frame == 'map':
                mx, my = px, py
            else:
                pt_in = PointStamped()
                pt_in.header.frame_id = source_frame
                pt_in.header.stamp = rclpy.time.Time().to_msg()
                pt_in.point.x = px
                pt_in.point.y = py
                pt_in.point.z = pz
                try:
                    tf_stamped = self.tf_buffer.lookup_transform(
                        'map',
                        source_frame,
                        rclpy.time.Time(),
                        timeout=Duration(seconds=0.1),
                    )
                    pt_map = do_transform_point(pt_in, tf_stamped)
                    mx = float(pt_map.point.x)
                    my = float(pt_map.point.y)
                except Exception as exc:
                    self.get_logger().warn(
                        f'TF transform {source_frame} -> map failed: {exc}',
                        throttle_duration_sec=2.0,
                    )
                    continue

            dist_from_b = math.hypot(mx - exp_bx, my - exp_by)
            if dist_from_b <= self.b_detection_radius and dist_from_b < best_dist:
                best_dist = dist_from_b
                best_candidate = (mx, my, color_str, time.monotonic())

        if best_candidate is not None:
            self.detected_block_b = best_candidate

    def _spin_for_perception(self, duration_sec: float):
        if not self.use_perception:
            return
        end_t = time.monotonic() + duration_sec
        while rclpy.ok() and time.monotonic() < end_t:
            rclpy.spin_once(self, timeout_sec=0.05)

    def _navigate_to_target_standoff(
        self,
        target_x: float,
        target_y: float,
        from_x: float,
        from_y: float,
        label: str,
    ):
        candidates = self.compute_standoff_candidates(
            target_map_x=target_x,
            target_map_y=target_y,
            approach_from_map_x=from_x,
            approach_from_map_y=from_y,
        )
        for idx, pose in enumerate(candidates):
            attempt_label = label if idx == 0 else f'{label} (alt {idx + 1})'
            if self.go_to_pose(pose, label=attempt_label):
                return pose
        return None

    def run(self):
        self.wait_for_ready()
        self._publish_target_color()

        pose_b_center = self.expected_b_map
        pose_c_center = self.arena_pose_to_map(self.point_c)

        self.get_logger().info(
            f'=== TASK 3 START: Pick block ({self.target_color}) at B -> Place at C ==='
        )

        # Check if block at B is already visible from Point A
        self._spin_for_perception(0.8)

        if self.detected_block_b is not None:
            target_bx, target_by, det_color, _ = self.detected_block_b
            self.get_logger().info(
                f'Initial detection ({det_color}) near B at map=({target_bx:.2f}, {target_by:.2f}).'
            )
        else:
            target_bx = pose_b_center.pose.position.x
            target_by = pose_b_center.pose.position.y
            self.get_logger().info(
                f'No block detected from start; driving toward nominal Point B map=({target_bx:.2f}, {target_by:.2f}).'
            )

        # Note: go_to_pose spins the node continuously, updating self.detected_block_b during approach
        standoff_b = self._navigate_to_target_standoff(
            target_x=target_bx,
            target_y=target_by,
            from_x=0.0,
            from_y=0.0,
            label='Pre-Grasp Standoff B',
        )
        if standoff_b is None:
            self.get_logger().error('Task 3 aborted: failed to reach standoff at B.')
            return

        # Give perception a moment at standoff (also uses valid mid-approach detection if D455 is now too close)
        if self.use_perception:
            self._spin_for_perception(self.perception_wait_sec)
            if self.detected_block_b is not None:
                refined_bx, refined_by, det_color, _ = self.detected_block_b
                shift = math.hypot(refined_bx - target_bx, refined_by - target_by)
                self.get_logger().info(
                    f'Detected {det_color} block at map=({refined_bx:.2f}, {refined_by:.2f}) '
                    f'(offset from initial target: {shift:.3f} m).'
                )
                if shift > 0.03:
                    refined_standoff = self._navigate_to_target_standoff(
                        target_x=refined_bx,
                        target_y=refined_by,
                        from_x=standoff_b.pose.position.x,
                        from_y=standoff_b.pose.position.y,
                        label='Refined Pre-Grasp Standoff B',
                    )
                    if refined_standoff is not None:
                        standoff_b = refined_standoff
            else:
                self.get_logger().warn(
                    'No valid 3D block detection recorded near B; using nominal Point B standoff.'
                )

        self.simulated_pick(f'Task 3 {self.target_color} block (B)')

        standoff_c = self._navigate_to_target_standoff(
            target_x=pose_c_center.pose.position.x,
            target_y=pose_c_center.pose.position.y,
            from_x=standoff_b.pose.position.x,
            from_y=standoff_b.pose.position.y,
            label='Drop Standoff C',
        )
        if standoff_c is None:
            self.get_logger().error('Task 3 aborted: failed to reach drop zone C.')
            return

        self.simulated_place(f'Task 3 {self.target_color} block at C')
        self.get_logger().info('=== TASK 3 COMPLETE ===')


def main(args=None):
    rclpy.init(args=args)
    node = Task3KnownPickNode()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()