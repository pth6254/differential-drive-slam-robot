"""(2) Action 방식 Go-to-Goal: action client.

사용법
  한 번 보내기 : ros2 run dd_navigation go_to_goal_action_client 2.0 1.0
                 Ctrl-C 를 누르면 goal 을 cancel 한다.
  RViz 연동    : ros2 run dd_navigation go_to_goal_action_client
                 (인자 없음) RViz '2D Goal Pose' 로 찍은 /goal_pose 를 받을 때마다 action goal 로 보낸다.
                 이동 중에 새로 찍으면 새 목표로 바뀐다. Ctrl-C 를 누르면 진행 중인 goal 을 cancel.
"""
import sys

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from dd_interfaces.action import GoToGoal


class GoToGoalClient(Node):

    def __init__(self):
        super().__init__('go_to_goal_action_client')
        self.client = ActionClient(self, GoToGoal, 'go_to_goal')
        self.goal_handle = None
        self.done = False
        self.keep_running = False   # True: RViz 연동 모드 (goal 이 끝나도 계속 대기)

    def listen_rviz(self):
        """RViz 연동 모드: /goal_pose 를 받을 때마다 goal 을 보낸다. 끝나도 종료하지 않는다."""
        self.keep_running = True
        self.create_subscription(PoseStamped, '/goal_pose', self.on_goal_pose, 10)
        self.get_logger().info("RViz 연동 모드: RViz 의 '2D Goal Pose' 로 목표를 찍으세요")

    def on_goal_pose(self, msg):
        self.done = False
        self.send(msg.pose.position.x, msg.pose.position.y)

    def send(self, x, y):
        if not self.client.server_is_ready():
            self.get_logger().info('action server 기다리는 중...')
            self.client.wait_for_server()
        goal = GoToGoal.Goal(x=x, y=y)
        self.get_logger().info(f'goal 전송: ({x:.2f}, {y:.2f})')
        future = self.client.send_goal_async(goal, feedback_callback=self.on_feedback)
        future.add_done_callback(self.on_response)

    def on_response(self, future):
        self.goal_handle = future.result()
        self.done = False
        if not self.goal_handle.accepted:
            self.get_logger().error('goal 거절됨')
            self.done = True
            return
        self.get_logger().info('goal 수락됨')
        self.goal_handle.get_result_async().add_done_callback(self.on_result)

    def on_feedback(self, msg):
        fb = msg.feedback
        self.get_logger().info(
            f'[feedback] 남은 거리 {fb.distance_remaining:.2f} m  '
            f'현재 ({fb.current_x:.2f}, {fb.current_y:.2f})')

    def on_result(self, future):
        r = future.result().result
        self.get_logger().info(
            f'[result] success={r.success}, 오차={r.final_distance:.3f} m, {r.message}')
        self.done = True

    def cancel(self):
        if self.goal_handle is not None and not self.done:
            self.get_logger().info('cancel 요청')
            fut = self.goal_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self, fut, timeout_sec=2.0)
            # 서버가 정지 후 보내는 result 까지 받기
            end = self.get_clock().now().nanoseconds + 3_000_000_000
            while not self.done and self.get_clock().now().nanoseconds < end:
                rclpy.spin_once(self, timeout_sec=0.1)


def main(args=None):
    # rclpy 기본 Ctrl-C 처리기는 바로 shutdown 해버려서 cancel 을 보낼 수 없다.
    # 끄고 KeyboardInterrupt 로 직접 처리한다.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    argv = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    if len(argv) not in (0, 2):
        print('사용법: ros2 run dd_navigation go_to_goal_action_client [<x> <y>]')
        return
    node = GoToGoalClient()
    if argv:
        node.send(float(argv[0]), float(argv[1]))
    else:
        node.listen_rviz()
    try:
        while rclpy.ok() and (node.keep_running or not node.done):
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.cancel()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
