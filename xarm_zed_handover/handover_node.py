import time
import threading

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from xarm.wrapper import XArmAPI

from .config import (
    ROBOT_IP,
    GRIPPER_SPEED,
    P0, P1, P2,
    SAFE_Z_MAX,
    APPROACH_Z_UP,
    CLOSE_APPROACH_SPEED,
    CLOSE_APPROACH_ACC,
    FT_FORCE_RELEASE_N,
    CHECK_PERIOD,
    DEBOUNCE_COUNT,
    ALLOW_TRIGGER_AFTER,
)
from .arm_utils import recover, move, gripper_open, gripper_close
from .pull_release import detect_pull_then_release


class HandoverNode(Node):
    """
    简化版 handover 节点：
    - 不再使用 ZED 计算 P2
    - 直接使用 config.py 中的固定 P2 作为 handover 点
    - 通过 /start_handover 触发一轮：
        P0 -> P1 抓工具 -> P0 -> P2_UP -> P2 -> 拉扯释放 -> 抬高 -> 回 P0
    """

    def __init__(self):
        super().__init__('handover_node')

        # ---- 连接机械臂 ----
        self.declare_parameter('robot_ip', ROBOT_IP)
        robot_ip = self.get_parameter('robot_ip').get_parameter_value().string_value

        self.get_logger().info(f'Connecting to xArm at {robot_ip} ...')
        self.arm = XArmAPI(robot_ip, is_radian=False)
        self.arm.connect()
        recover(self.arm)

        self.arm.set_gripper_enable(True)
        self.arm.set_gripper_mode(0)
        self.arm.set_gripper_speed(GRIPPER_SPEED)

        # ---- 状态机 ----
        self.state = "IDLE"   # IDLE / RUNNING
        self.busy = False

        # 从固定 P2 生成 P2_UP
        self.P2 = P2
        self.P2_UP = dict(**P2)
        self.P2_UP["z"] = min(P2["z"] + APPROACH_Z_UP, SAFE_Z_MAX)

        # ---- 创建 /start_handover Service ----
        self.srv = self.create_service(Trigger, 'start_handover', self.start_handover_cb)
        self.get_logger().info('Service /start_handover ready. State = IDLE. (Using fixed P2 from config.py)')

    # ===================== Service 回调 =====================
    def start_handover_cb(self, request, response):
        if self.busy:
            response.success = False
            response.message = 'Handover already running.'
            self.get_logger().warn('Received /start_handover but already running.')
            return response

        self.get_logger().info('Received /start_handover request, starting handover thread...')
        self.busy = True
        self.state = 'RUNNING'

        # 用线程执行完整流程，避免阻塞 ROS 回调
        t = threading.Thread(target=self.run_handover_once, daemon=True)
        t.start()

        response.success = True
        response.message = 'Handover started (fixed P2).'
        return response

    # ===================== 一轮 handover 主流程 =====================
    def run_handover_once(self):
        try:
            # 1) 准备工具：P0 -> P1 -> P0
            self.prepare_tool()

            # 2) 走到 P2_UP
            self.get_logger().info(f'Execute: Move to P2_UP = {self.P2_UP}')
            move(self.arm, self.P2_UP)

            # 3) 走到 P2（接近）
            self.get_logger().info(f'Execute: Move to P2 = {self.P2}')
            move(self.arm, self.P2, speed=CLOSE_APPROACH_SPEED, acc=CLOSE_APPROACH_ACC)

            # 4) 拉扯检测 + 释放
            self.get_logger().info('Execute: Waiting for pull trigger (FT)...')
            if detect_pull_then_release(self.arm):
                self.get_logger().info('Pull detected, gripper opened.')
                try:
                    self.arm.ft_sensor_enable(False)
                except Exception as e:
                    self.get_logger().warn(f'Failed to disable FT sensor: {e}')

                time.sleep(0.2)
                recover(self.arm)

                # 5) 抬高
                self.get_logger().info('Execute: Lift from P2 to P2_UP')
                ret = move(self.arm, self.P2_UP, speed=160, acc=5000)
                if ret != 0:
                    self.get_logger().warn(f'Lift failed (code={ret}), fallback relative lift.')
                    self._fallback_lift()

                # 6) 回 P0
                self.get_logger().info('Execute: Return to P0')
                ret = move(self.arm, P0)
                if ret != 0:
                    self.get_logger().warn(f'Return to P0 failed (code={ret}), fallback via lift.')
                    self._fallback_return_to_P0()

            self.get_logger().info('Handover finished (fixed P2).')

        except Exception as e:
            self.get_logger().error(f'Handover error: {e}')

        finally:
            self.state = 'IDLE'
            self.busy = False
            self.get_logger().info('State back to IDLE, ready for another /start_handover.')

    # ===================== 工具准备 =====================
    def prepare_tool(self):
        arm = self.arm
        self.get_logger().info('Prepare: Move to P0')
        move(arm, P0)

        self.get_logger().info('Prepare: Open gripper')
        gripper_open(arm)

        self.get_logger().info('Prepare: Move to P1 and grip tool')
        move(arm, P1)

        self.get_logger().info('Prepare: Close gripper')
        gripper_close(arm)

        self.get_logger().info('Prepare: Back to P0 with tool')
        move(arm, P0)

    # ===================== fallback 几个小函数 =====================
    def _fallback_lift(self):
        arm = self.arm
        code, cur = arm.get_position(is_radian=False)
        if code == 0 and cur:
            x, y, z, r, p, yaw = cur[:6]
            z2 = min(z + 60, SAFE_Z_MAX)
            arm.set_position(
                x=x, y=y, z=z2, roll=r, pitch=p, yaw=yaw,
                speed=120, mvacc=4000, wait=True
            )
            recover(arm)
            move(arm, self.P2_UP, speed=160, acc=5000)

    def _fallback_return_to_P0(self):
        arm = self.arm
        code, cur = arm.get_position(is_radian=False)
        if code == 0 and cur:
            x, y, z, r, p, yaw = cur[:6]
            z2 = min(z + 80, SAFE_Z_MAX)
            arm.set_position(
                x=x, y=y, z=z2, roll=r, pitch=p, yaw=yaw,
                speed=120, mvacc=4000, wait=True
            )
            recover(arm)
            move(arm, P0)

    # ===================== 清理 =====================
    def destroy_node(self):
        if self.arm:
            try:
                self.arm.disconnect()
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = HandoverNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

