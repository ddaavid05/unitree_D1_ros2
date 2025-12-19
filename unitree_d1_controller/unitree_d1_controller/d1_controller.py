import rclpy                            
from rclpy.action import ActionServer, CancelResponse  # Action server & cancel response
from rclpy.node import Node
import time
from std_msgs.msg import Float32MultiArray
# from uservo.uservo_ex import uservo_ex
from unitree_d1_interfaces.msg import SetAngle  # Servo angle control message
from control_msgs.action import FollowJointTrajectory  # Arm trajectory action
from control_msgs.action import GripperCommand  # Gripper control action
from rclpy.callback_groups import ReentrantCallbackGroup  # Reentrant callback group
from rclpy.executors import MultiThreadedExecutor  # Executor for multithread
import math
from sensor_msgs.msg import JointState


# Constants
ROBO_ACTION_NODE = 'd1_controller_node'  # Node name
ROBO_CURRENT_ANGLE_SUBSCRIPTION = "joint_states"  # Current joint states topic
ROBO_SET_ANGLE_PUBLISHER = 'set_angle_topic'  # Publish set_angle topic
ROBO_ARM_ACTION_SERVER = '/arm_controller/follow_joint_trajectory'  # Arm action server name
ROBO_GRIPPER_ACTION_SERVER = '/hand_controller/gripper_cmd'  # Gripper action server name

# Joint name to index mapping
ROBO_TYPE_1 = "d1"
ROBO_TYPE_1_JOINT_ = [
    "Joint1",
    "Joint2",
    "Joint3",
    "Joint4",
    "Joint5",
    "Joint6",
    "Joint7_1",
]
ROBO_TYPE_1_INDEX_JOINT_ = {name: idx for idx, name in enumerate(ROBO_TYPE_1_JOINT_)}

def radians_to_degrees(radians):
    """convert radians to degrees"""
    return radians * (180 / math.pi)

def meters_to_degrees(meters):
    """convert meters to degrees (based on arm length 0.032m)"""
    return (meters / 0.032) * 100

def jointstate2servoangle(servo_id, joint_state):
    """joint state to servo angle"""
    if servo_id < 6:
        return radians_to_degrees(joint_state)
    elif servo_id == 6:
        return meters_to_degrees(joint_state) + 100


class RoboActionClient(Node):
    """Action server node for arm & gripper"""
    def __init__(self):
        super().__init__(ROBO_ACTION_NODE)
        # use reentrant callback group for concurrency
        self.callback_group = ReentrantCallbackGroup()
        # create arm trajectory action server
        self.arm_action_server = ActionServer(
            self,
            FollowJointTrajectory,
            ROBO_ARM_ACTION_SERVER,
            execute_callback=self.arm_execute_callback,
            cancel_callback=self.arm_cancel_callback,
            callback_group=self.callback_group,
        )
        # create gripper control action server
        self.gripper_action_server = ActionServer(
            self,
            GripperCommand,
            ROBO_GRIPPER_ACTION_SERVER,
            execute_callback=self.gripper_execute_callback,
            cancel_callback=self.gripper_cancel_callback,
            callback_group=self.callback_group,
        )
        # subscribe current joint states topic
        self.current_angle_subscription = self.create_subscription(
            JointState,
            ROBO_CURRENT_ANGLE_SUBSCRIPTION,
            self.current_angle_callback,
            1,
            callback_group=self.callback_group,
        )
        # publish set angle topic
        self.set_angle_publisher = self.create_publisher(
            SetAngle, ROBO_SET_ANGLE_PUBLISHER, 1
        )
        self.get_logger().info(f"{ROBO_ACTION_NODE} is ready.")  # ready log
        self.current_angle = [0.0] * 7  # current servo angles
        self.last_time = 0  # last trajectory time index

    def arm_cancel_callback(self, cancel_request):
        """handle cancel request"""
        self.get_logger().info('Received arm cancel request')
        return CancelResponse.ACCEPT

    def current_angle_callback(self, msg):
        """receive joint states"""
        for name, pos in zip(msg.name, msg.position):
            idx = ROBO_TYPE_1_INDEX_JOINT_[name]
            self.current_angle[idx] = jointstate2servoangle(idx, pos)

    def arm_execute_callback(self, goal_handle):
        """execute trajectory points"""
        trajectory = goal_handle.request.trajectory
        # self.get_logger().info(
        #     f'Receiving trajectory with {len(trajectory.points)} points.')
        self.last_time = 0
        # iterate through trajectory
        for pt in trajectory.points:
            # compute run duration
            tfs = pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9
            duration = max(tfs - self.last_time, 0.1)
            self.last_time = tfs
            # build SetAngle msg
            msg = SetAngle(
                servo_id=list(range(6)),
                target_angle=[0]*6,
                time=[int(duration*1000)]*6,
            )
            # fill target angles
            for name, angle in zip(trajectory.joint_names, pt.positions):
                idx = ROBO_TYPE_1_INDEX_JOINT_[name]
                msg.target_angle[idx] = jointstate2servoangle(idx, angle)
            self.set_angle_publisher.publish(msg)  # publish command
            time.sleep(duration)  # wait
        # succeed goal
        goal_handle.succeed()
        return FollowJointTrajectory.Result()

    def gripper_cancel_callback(self, cancel_request):
        """ handle gripper cancel"""
        self.get_logger().info('Received gripper cancel request')
        return CancelResponse.ACCEPT

    def gripper_execute_callback(self, goal_handle):
        """ execute gripper command"""
        pos = goal_handle.request.command.position
        # SetAngle / build single servo command
        msg = SetAngle(
            servo_id=[6],
            target_angle=[jointstate2servoangle(6, pos)],
            time=[1000],
        )
        self.set_angle_publisher.publish(msg)
        goal_handle.succeed()
        return GripperCommand.Result()


def main(args=None):
    rclpy.init(args=args)  # init ROS
    node = RoboActionClient()
    executor = MultiThreadedExecutor()
    executor.add_node(node)  #  add node
    executor.spin()  # executor
    rclpy.shutdown()  # shutdown


if __name__ == '__main__':
    main()
