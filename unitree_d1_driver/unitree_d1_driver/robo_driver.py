#!/usr/bin/env python
# coding:utf-8
"""
机械臂驱动节点
Robot arm driver node
"""
import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from robo_interfaces.srv import ReadData, WriteData
from robo_interfaces.msg import SetAngle
import struct
from sensor_msgs.msg import JointState
import math
import fashionstar_uart_sdk as uservo
import time
import serial
import threading

ROBO_DRIVER_NODE = "robo_driver_node"  # 驱动节点名称 / driver node name
ROBO_SET_ANGLE_SUBSCRIBER = "set_angle_topic"  # 设置角度话题 / topic for setting angles

# PORT_NAME: 设置舵机串口号，默认使用/dev/ttyUSB0，当需要在同一个设备上使用多个机械臂时，需要修改该参数
# Port name: Serial port for servos, default "/dev/ttyUSB0", change when using multiple arms
# Whether to check servo angle on power-up, default True to ensure consistent init
SERVO_PORT_NAME = "/dev/ttyUSB0"  # 舵机串口号 <<< 修改为实际串口号
                                # Servo serial port <<< modify to actual port name
SERVO_BAUDRATE = 115200  # 舵机的波特率 / Servo communication baud rate
servo_ids = list()

"""
舵机转手臂控制通用类
Universal class for servo-to-arm control
"""

class uservo_ex:
    JOINT_ = [
        "joint1",
        "joint2",
        "joint3",
        "joint4",
        "joint5",
        "joint6",
        "joint7_left",
    ]
    ROBO_TYPE_INDEX_JOINT = {
        value: index for index, value in enumerate(JOINT_)
    }
    SRV_NUM =7


    # 参数 / Parameters:
    def __init__(self,robo_type,log = None):
        self.ROBO_TYPE = robo_type
        self.INDEX_JOINT_ = {value: index for index, value in enumerate(self.JOINT_)}
        self.log = log
        # 初始化串口 / Initialize serial port
        try:
            self.uart = serial.Serial(port=SERVO_PORT_NAME,baudrate=SERVO_BAUDRATE,parity=serial.PARITY_NONE,stopbits=1,bytesize=8,timeout=0.02)
        except serial.SerialException as e:
            if self.log != None:
                self.log.error(f"{e}")
            raise ValueError(f"Serial port init failed: {e}")  # Serial port init failed
        try:
            self.uservo = uservo.UartServoManager(self.uart)
        except Exception as e:
            raise

        self.servo_ids = [0,1,2,3,4,5,6]
        self.ZERO_ANGLE = [0 for _ in range(self.SRV_NUM)]
        self.ZERO_ANGLE[6] = 500
        # self.reset_multi_turn_angle(0xff)
        time.sleep(0.1)

        # register / verify servos
        for sid in self.servo_ids:
            ok = self.uservo.ping(sid)
            if self.log is not None:
                self.log.info(f"servo {sid} ping={ok}")
            time.sleep(0.01)

    # 将角度转为弧度 / Convert degrees to radians
    @classmethod
    def degrees_to_radians(cls, degrees):
        if degrees is None:
            return None
        radians = degrees * (math.pi / 180)
        return radians

    # 将角度转为米 / Convert degrees back to meters
    @classmethod
    def degrees_to_meters(cls, degrees):
        meters = (degrees / 100) * 0.032
        return meters

    # 将舵机角度转换为关节位置 / Servo angle to joint state mapping
    @classmethod
    def servoangle2jointstate(cls, servo_id, servo_angle):
        if servo_id in range(6):
            return cls.degrees_to_radians(servo_angle)
        elif servo_id == 6:
            return cls.degrees_to_meters(servo_angle-100)

    # 设置角度（指定转速） / Send angle commands with specified speed
    def set_angle_by_interval(self, size, command_data_list):
        self.uservo.send_sync_multiturnanglebyinterval(
            self.uservo.CODE_SET_SERVO_ANGLE_MTURN_BY_INTERVAL,
            size, command_data_list
        )

    # 查询角度 / Query current servo angle
    def query_servo_current_angle(self, servo_id):
        if servo_id in self.uservo.servos:
            return self.uservo.query_servo_angle(servo_id)

    # 失能舵机 / Disable servo torque
    def disable_torque(self, servo_id):
        self.servo_stop(servo_id)

    # 重设指定舵机多圈圈数 / Reset multi-turn count for a single servo
    def reset_multi_turn_angle(self, servo_id):
        self.uservo.disable_torque(servo_id)
        time.sleep(0.05)
        self.uservo.reset_multi_turn_angle(servo_id)

    # 停止并释放锁力 / Stop servo and release torque lock
    def servo_stop(self, servo_id, mode=2, power=500):
        self.uservo.stop_on_control_mode(servo_id, mode, power)


class Arm_control(Node):

    def __init__(self):
        super().__init__(ROBO_DRIVER_NODE)

        self.declare_parameter("robo_type", "robo")
        self.declare_parameter("lock", "enable")

        self.robo_type = self.get_parameter("robo_type").get_parameter_value().string_value
        self.lock = self.get_parameter("lock").get_parameter_value().string_value

        # --- HW init ---
        try:
            self.Servo = uservo_ex(self.robo_type, log=self.get_logger())
        except ValueError as e:
            raise

        # --- internal state (degrees in servo-space!) ---
        n = self.Servo.SRV_NUM
        self.current_angle = [0.0] * n   # last measured servo angle (deg / special for gripper)
        self.target_deg    = [0.0] * n   # latest commanded target (deg)
        self.cmd_deg       = [0.0] * n   # filtered/smoothed command we actually send (deg)
        self.seg_ms        = [800] * n   # optional: last requested segment time (ms)

        self.meas_angle = self.current_angle[:]      # measurement (query updates)
        self.est_angle  = self.cmd_deg[:]            # estimation (control updates)

        # --- read initial pose and HOLD it (NO ZERO!) ---
        for sid in self.Servo.servo_ids:
            a = None
            try:
                a = self.Servo.uservo.query_servo_angle(sid)
            except Exception as e:
                self.get_logger().warn(f"init query_servo_angle failed on {sid}: {e}")

            if a is None:
                a = 0.0

            a = float(a)
            self.current_angle[sid] = a
            self.target_deg[sid] = a
            self.cmd_deg[sid] = a

            self.meas_angle[sid] = a
            self.est_angle[sid]  = a

        # "lock/enable" behavior
        # I recommend: keep torque ON by default (do nothing), and only disable if lock != enable.
        # if self.lock != "enable":
        #     try:
        #         self.Servo.disable_torque(0xff)
        #     except Exception as e:
        #         self.get_logger().warn(f"disable_torque failed: {e}")

        # --- ROS interfaces ---
        self.rx_cb  = ReentrantCallbackGroup()          # /set_angle_topic -> only memory writing
        self.io_cb  = MutuallyExclusiveCallbackGroup()  # UART write+read 
        self.pub_cb = ReentrantCallbackGroup()          # joint_states publish (without UART)

        self.io_lock = threading.Lock()
        # self.state_lock = threading.Lock()


        self.joint_states_publisher = self.create_publisher(JointState, "joint_states", 10)

        self.angle_subscribers = self.create_subscription(
            SetAngle, ROBO_SET_ANGLE_SUBSCRIBER, self.set_angle_callback, 10, callback_group=self.rx_cb
        )

        # control loop (WRITE) – follow MoveIt trajectory
        self.control_hz = 60.0
        self.timer_ctrl = self.create_timer(1.0 / self.control_hz, self.control_step, callback_group=self.rx_cb)

        # servo state polling (READ) – round-robin, 1 servo / tick
        self._qid = 0
        self.query_per_tick = 2 

        # joint_states publish – from cache, without UART
        self.pub_hz = 10.0
        self.timer_pub = self.create_timer(1.0 / self.pub_hz, self.publish_joint_states, callback_group=self.pub_cb)

        self.send_hz = 20.0                      
        self.fixed_interval_ms = 100            
        self.timer_send = self.create_timer(1.0/self.send_hz, self.send_step, callback_group=self.io_cb)

        self.target_filt = self.target_deg.copy() 
        self.last_sent_deg = self.cmd_deg.copy()   

        for sid in self.Servo.servo_ids[:6]:
            with self.io_lock:
                self.Servo.uservo.set_servo_angle(sid, float(self.cmd_deg[sid]), interval=500)

        self.get_logger().info("Initialization complete (HOLD current pose)")

    def node_close(self):
        pass
        # self.Servo.servo_all_stop()

    # Callback for new angle commands
    def set_angle_callback(self, msg):
        for i in range(len(msg.servo_id)):
            sid = int(msg.servo_id[i])
            val = float(msg.target_angle[i])  # degree
            t = int(msg.time[i]) if i < len(msg.time) else 800

            self.target_deg[sid] = val
            self.seg_ms[sid] = max(t, 300)  # min 300ms


    def control_step(self):
        now = time.monotonic()
        dt = now - getattr(self, "_last_ctrl_t", now)
        self._last_ctrl_t = now
        dt = max(0.001, min(dt, 0.05))

        max_dps = [15, 15, 15, 20, 20, 25, 10]
        tau = 0.2
        alpha = 1.0 - math.exp(-dt / tau)

        for sid in self.Servo.servo_ids[:6]:
            self.target_filt[sid] += alpha * (self.target_deg[sid] - self.target_filt[sid])

            err = self.target_filt[sid] - self.cmd_deg[sid]
            max_step = max_dps[sid] * dt
            step = max(-max_step, min(max_step, err))
            self.cmd_deg[sid] += step
            self.est_angle[sid] = self.cmd_deg[sid]


    def publish_joint_states(self):
        moving = self._is_moving()

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.velocity = []
        msg.effort = []

        msg.name = list(self.Servo.JOINT_)
        msg.position = [0.0] * self.Servo.SRV_NUM

        for sid in self.Servo.servo_ids:
            if sid < 6 and moving:
                ang = self.est_angle[sid]      # estimated (while moving)
            else:
                ang = self.meas_angle[sid]     # accurate (when stopped)
            pos = self.Servo.servoangle2jointstate(sid, ang)
            msg.position[sid] = float(pos if pos is not None else 0.0)

        self.joint_states_publisher.publish(msg)


    def send_step(self):
        deadband_deg = 0.15
        moving = self._is_moving()

        with self.io_lock:
            for sid in self.Servo.servo_ids[:6]:
                cmd = float(self.cmd_deg[sid]) 
                if abs(cmd - self.last_sent_deg[sid]) < deadband_deg:
                    continue
                self.Servo.uservo.set_servo_angle(sid, float(cmd), interval=self.fixed_interval_ms)
                self.last_sent_deg[sid] = cmd

            if not moving:
                for _ in range(self.query_per_tick):
                    self._query_one_servo_locked()

    def _query_one_servo_locked(self):
        sid = self.Servo.servo_ids[self._qid]
        self._qid = (self._qid + 1) % len(self.Servo.servo_ids)

        try:
            ang = self.Servo.uservo.query_servo_angle(sid)
        except Exception as e:
            try:
                self.Servo.uart.reset_input_buffer()
            except Exception:
                pass
            self.get_logger().warn(f"query_servo_angle failed on {sid}: {e}")
            return

        if ang is not None:
            self.meas_angle[sid] = float(ang)
            self.est_angle[sid]  = float(ang)   # draw the estimate to the real one



    def _is_moving(self):
        for sid in self.Servo.servo_ids[:6]:
            if abs(self.target_filt[sid] - self.cmd_deg[sid]) > 0.2:   # 0.2..0.5 deg
                return True
        return False


def main(args=None):
    rclpy.init(args=args)
    node = Arm_control()

    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
