"""(1) 토픽 방식 Go-to-Goal.

/goal_pose (geometry_msgs/PoseStamped) 를 받으면 그 위치로 이동한다.
RViz 상단의 '2D Goal Pose' 버튼이 이 토픽으로 발행한다.
"""
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node

from dd_navigation.controller import GoalController


class GoToGoalTopic(Node):

    def __init__(self):
        super().__init__('go_to_goal_topic')
        self.ctrl = GoalController(self)
        self.goal = None
        self.create_subscription(PoseStamped, '/goal_pose', self.goal_callback, 10)
        self.create_timer(0.05, self.control_loop)          # 20 Hz
        self.get_logger().info(
            f'대기 중: /goal_pose 를 보내세요 (기준 프레임: {self.ctrl.global_frame})')

    def goal_callback(self, msg):
        if msg.header.frame_id and msg.header.frame_id != self.ctrl.global_frame:
            self.get_logger().warn(
                f'goal frame "{msg.header.frame_id}" 를 "{self.ctrl.global_frame}" 기준으로 사용합니다')
        self.goal = (msg.pose.position.x, msg.pose.position.y)
        self.get_logger().info(f'새 목표: ({self.goal[0]:.2f}, {self.goal[1]:.2f})')

    def control_loop(self):
        if self.goal is None:
            return
        pose = self.ctrl.get_pose()
        if pose is None:
            return
        dist, cmd = self.ctrl.compute(pose, *self.goal)
        if dist < self.ctrl.tolerance:
            self.ctrl.stop()
            self.get_logger().info(
                f'도착! 위치 ({pose[0]:.2f}, {pose[1]:.2f}), 오차 {dist:.3f} m')
            self.goal = None
            return
        self.ctrl.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = GoToGoalTopic()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.ctrl.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
