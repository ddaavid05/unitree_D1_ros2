#!/usr/bin/env python
# coding:utf-8
"""
Robot arm driver node
"""
import rclpy
from rclpy.node import Node
from unitree_d1_interfaces.srv import ReadData, WriteData
from unitree_d1_interfaces.msg import SetAngle
import struct
from sensor_msgs.msg import JointState
import math
import fashionstar_uart_sdk as uservo
import time
import serial
import traceback


ROBO_DRIVER_NODE = "robo_driver_node"  # driver node name
ROBO_SET_ANGLE_SUBSCRIBER = "set_angle_topic"  # topic for setting angles

# PORT_NAME: /dev/ttyUSB0
# Port name: Serial port for servos, default "/dev/ttyUSB0", change when using multiple arms
# Whether to check servo angle on power-up, default True to ensure consistent init
SERVO_PORT_NAME = "/dev/ttyUSB0"  # Servo serial port <<< modify to actual port name
SERVO_BAUDRATE = 115200  # Servo communication baud rate
servo_ids = list()

"""
Universal class for servo-to-arm control
"""

class uservo_ex:
    JOINT_ = [
        "Joint1",
        "Joint2",
        "Joint3",
        "Joint4",
        "Joint5",
        "Joint6",
        "Joint7_1",
    ]
    ROBO_TYPE_INDEX_JOINT = {
        value: index for index, value in enumerate(JOINT_)
    }
    SRV_NUM =7

    SIGN = [-1, 1, 1, -1, 1, 1, 1] # Joint direction sign


    # Parameters:
    def __init__(self,robo_type,log = None):
        self.ROBO_TYPE = robo_type
        self.INDEX_JOINT_ = {value: index for index, value in enumerate(self.JOINT_)}
        self.log = log
        # Initialize serial port
        try:
            self.uart = serial.Serial(port=SERVO_PORT_NAME,baudrate=SERVO_BAUDRATE,parity=serial.PARITY_NONE,stopbits=1,bytesize=8,timeout=0.05)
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
        self.reset_multi_turn_angle(0xff)
        time.sleep(0.1)

    # Convert degrees to radians
    @classmethod
    def degrees_to_radians(cls, degrees):
        radians = degrees * (math.pi / 180)
        return radians

    # Convert degrees to meters
    @classmethod
    def degrees_to_meters(cls, degrees):
        meters = (degrees / 100) * 0.032
        return meters
    
    # Mirror angles
    @classmethod
    def joint_deg_to_servo_deg(cls, sid: int, joint_deg: float) -> float:
        """ROS joint fok -> hardver szervó fok"""
        return cls.SIGN[sid] * joint_deg

    # Mirror angles
    @classmethod
    def servo_deg_to_joint_deg(cls, sid: int, servo_deg: float) -> float:
        """hardver szervó fok -> ROS joint fok"""
        return cls.SIGN[sid] * servo_deg

    # Convert servo angle to joint state
    @classmethod
    def servoangle2jointstate(cls, servo_id, servo_angle):
        if servo_id in range(6):
            return cls.degrees_to_radians(servo_angle)
        elif servo_id == 6:
            return cls.degrees_to_meters(servo_angle-100)

    def _raw_write(self, cmd, payload=b""):
        frame = bytearray([0x12, 0x4c, cmd, len(payload)]) + payload
        frame.append(sum(frame) & 0xFF)
        self.uart.write(frame)

    def set_angle_by_interval(self, size, command_data_list):
        # command_data_list elemei már pont a 0x0e payloadok: struct.pack("<BlLHHH", ...)
        for payload in command_data_list[:size]:
            self._raw_write(0x0e, payload)   # multi-turn set-by-interval
        self.uart.flush()

    # Send angle commands with specified speed
    # def set_angle_by_interval(self, size, command_data_list):
    #     self.uservo.send_sync_multiturnanglebyinterval(
    #         self.uservo.CODE_SET_SERVO_ANGLE_MTURN_BY_INTERVAL,
    #         size, command_data_list
    #     )

    # Query current servo angle
    def query_servo_current_angle(self, servo_id):
        if servo_id in self.uservo.servos:
            return self.uservo.query_servo_angle(servo_id)

    # Disable servo torque
    def disable_torque(self, servo_id):
        self.servo_stop(servo_id)

    # Reset multi-turn count for a single servo
    def reset_multi_turn_angle(self, servo_id):
        self.uservo.disable_torque(servo_id)
        time.sleep(0.05)
        self.uservo.reset_multi_turn_angle(servo_id)

    # Stop servo and release torque lock
    def servo_stop(self, servo_id, mode=2, power=500):
        self.uservo.stop_on_control_mode(servo_id, mode, power)

    def _raw_read_frame(self, timeout=0.03):
        t0 = time.time()
        buf = bytearray()
        while time.time() - t0 < timeout:
            buf += self.uart.read(256)
            i = buf.find(b"\x05\x1c")
            if i >= 0 and len(buf) >= i + 4:
                cmd = buf[i+2]
                n   = buf[i+3]
                if len(buf) >= i + 4 + n + 1:
                    data = bytes(buf[i+4:i+4+n])
                    return cmd, data
        return None
    
    def read_mturn_angle_deg(self, servo_id: int):
        # 0x10: multi-turn angle read
        self._raw_write(0x10, bytes([servo_id]))
        r = self._raw_read_frame()
        if not r:
            return None
        cmd, data = r
        if cmd != 0x10 or len(data) < 5 or data[0] != servo_id:
            return None
        ang_01 = int.from_bytes(data[1:5], "little", signed=True)  # 0.1°
        return ang_01 / 10.0  # degree



class Arm_control(Node):

    def __init__(self):
        super().__init__(ROBO_DRIVER_NODE)
        self.declare_parameter("robo_type", "robo")

        self.declare_parameter('lock', 'enable')

        self.robo_type = (self.get_parameter("robo_type").get_parameter_value().string_value)
        self.lock = (self.get_parameter("lock").get_parameter_value().string_value)

        try:
            self.Servo = uservo_ex(self.robo_type,log = self.get_logger())
        except ValueError as e:
            raise
        self.target_angle = self.Servo.ZERO_ANGLE
        # self.target_angle initial target angle list
        self.interval = [1500 for _ in range(self.Servo.SRV_NUM)]
        self.current_angle = [0.0 for _ in range(self.Servo.SRV_NUM)]
        if(self.lock == "enable"):
            self.arm_move_by_time()
        else:
            self.Servo.disable_torque(0xff)

        # Create publisher for joint_states topic
        self.joint_states_publisher = self.create_publisher(
            JointState, "joint_states", 10
        )
        # Create subscription for SetAngle commands
        self.angle_subscribers = self.create_subscription(
            SetAngle, ROBO_SET_ANGLE_SUBSCRIBER, self.set_angle_callback, 10
        )
        self.timer2 = self.create_timer(0.1, self.timer_callback)
        self.get_logger().info(f"Initialization complete")

    def node_close(self):
        pass
        # self.Servo.servo_all_stop()

    # Callback for new angle commands
    def set_angle_callback(self, msg):
        for i in range(len(msg.servo_id)):
            id = msg.servo_id[i]
            target = float(msg.target_angle[i])

            servo_deg = self.Servo.joint_deg_to_servo_deg(id, target)         # Mirror joint angle
            self.target_angle[id] = int(10*servo_deg)
            
            if int(msg.time[i]) < 40:
                (msg.time[i]) = 40
            self.interval[id] = int(msg.time[i])+400

        self.arm_move_by_time()

    # Timer callback
    def timer_callback(self):
        self.publish_current_angle()

    # Query servo angles and publish
    def publish_current_angle(self):
        JointState_msg = JointState()
        JointState_msg.header.stamp = self.get_clock().now().to_msg()
        JointState_msg.velocity = []
        JointState_msg.effort = []

        for i in range(self.Servo.SRV_NUM):
            ang_deg = self.Servo.read_mturn_angle_deg(i)
            if ang_deg is None:
                continue                                          # Can be some print
            self.current_angle[i] = ang_deg
            JointState_msg.name.append(self.Servo.JOINT_[i])

            joint_deg = self.Servo.servo_deg_to_joint_deg(i, ang_deg)       # Mirror back to joint angle
            JointState_msg.position.append(
                self.Servo.servoangle2jointstate(
                    servo_id=i, servo_angle=joint_deg
                )
            )
        self.joint_states_publisher.publish(JointState_msg)

    # Default control mode: time-based
    def arm_move_by_time(self):
        acc = [0.0 for _ in range(self.Servo.SRV_NUM)]
        for i in range(self.Servo.SRV_NUM):
            acc[i] = int(self.interval[i]/2)
        command_data_list = [struct.pack("<BlLHHH", i, self.target_angle[i], self.interval[i], acc[i], acc[i], 8000) for i in range(self.Servo.SRV_NUM)]
        self.Servo.set_angle_by_interval(self.Servo.SRV_NUM, command_data_list)



def main(args=None):
    rclpy.init(args=args)
    try:
        robo_driver_node = Arm_control()
    except Exception as e:
        print("Driver init failed:", e)
        traceback.print_exc()
        return

    try:
        rclpy.spin(robo_driver_node)
    except KeyboardInterrupt:
        pass
    finally:
        robo_driver_node.node_close()
        robo_driver_node.destroy_node()


if __name__ == "__main__":
    main()
