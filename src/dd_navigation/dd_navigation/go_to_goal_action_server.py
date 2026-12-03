"""(2) Action 방식 Go-to-Goal: action server.

action 이름: /go_to_goal  (dd_interfaces/action/GoToGoal)
- goal     : x, y
- feedback : 남은 거리, 현재 위치 (5 Hz)
- result   : 성공 여부, 최종 오차
- cancel   : 즉시 정지
- 새 goal  : 이동 중에 새 goal 이 오면 이전 goal 은 중단(abort)하고 새 goal 로 간다
"""
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from dd_interfaces.action import GoToGoal
from dd_navigation.controller import GoalController


class GoToGoalActionServer(Node):

    def __init__(self):
        super().__init__('go_to_goal_action_server')
        self.declare_parameter('timeout_sec', 60.0)
        self.ctrl = GoalController(self)
        self.current_goal = None          # 지금 실행 중인 goal (새 goal 이 오면 바뀐다)
        self._server = ActionServer(
            self, GoToGoal, 'go_to_goal',
            execute_callback=self.execute,
            goal_callback=self.on_goal,
            cancel_callback=self.on_cancel,
            callback_group=ReentrantCallbackGroup(),   # execute 도중에도 TF/cancel 처리
        )
        self.get_logger().info('action server 준비: /go_to_goal')

    def on_goal(self, goal):
        self.get_logger().info(f'goal 수신: ({goal.x:.2f}, {goal.y:.2f})')
        return GoalResponse.ACCEPT

    def on_cancel(self, _):
        self.get_logger().info('cancel 요청 수신')
        return CancelResponse.ACCEPT

    def execute(self, goal_handle):
        self.current_goal = goal_handle   # 이전 goal 의 루프는 이걸 보고 스스로 멈춘다
        gx, gy = goal_handle.request.x, goal_handle.request.y
        result = GoToGoal.Result()
        feedback = GoToGoal.Feedback()
        timeout = self.get_parameter('timeout_sec').value
        start = self.get_clock().now()
        last_fb = 0.0
        dist = float('nan')

        while rclpy.ok():
            # --- 새 goal 이 들어옴: 이 goal 은 중단 (정지 명령은 보내지 않는다. 새 goal 이 이어서 움직임) ---
            if self.current_goal is not goal_handle:
                goal_handle.abort()
                result.success, result.final_distance = False, dist
                result.message = '새 goal 로 교체됨'
                return result

            # --- 취소 ---
            if goal_handle.is_cancel_requested:
                self.ctrl.stop()
                goal_handle.canceled()
                result.success, result.final_distance = False, dist
                result.message = '취소됨'
                return result

            # --- 시간 초과 (sim time 기준) ---
            if (self.get_clock().now() - start).nanoseconds * 1e-9 > timeout:
                self.ctrl.stop()
                goal_handle.abort()
                result.success, result.final_distance = False, dist
                result.message = f'{timeout:.0f}초 시간 초과'
                return result

            pose = self.ctrl.get_pose()
            if pose is None:
                time.sleep(0.1)
                continue

            dist, cmd = self.ctrl.compute(pose, gx, gy)
            if dist < self.ctrl.tolerance:
                break
            self.ctrl.cmd_pub.publish(cmd)

            # --- feedback (5 Hz) ---
            now = time.monotonic()
            if now - last_fb > 0.2:
                feedback.distance_remaining = dist
                feedback.current_x, feedback.current_y = pose[0], pose[1]
                goal_handle.publish_feedback(feedback)
                last_fb = now
            time.sleep(0.05)

        self.ctrl.stop()
        goal_handle.succeed()
        result.success, result.final_distance = True, dist
        result.message = '도착'
        self.get_logger().info(f'도착! 오차 {dist:.3f} m')
        return result


def main(args=None):
    rclpy.init(args=args)
    node = GoToGoalActionServer()
    executor = MultiThreadedExecutor()      # 단일 스레드면 execute가 TF 수신을 막음
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.ctrl.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
