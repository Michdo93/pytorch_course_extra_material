import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

class ROS2RobotMove(Node):
    def __init__(self):
        super().__init__('ros2_robot_move')

        self.init_eye_systems()
        self.init_arms()
        self.init_body_systems()
        self.get_logger().warning("ROS2RobotMove Initialized")

    def init_eye_systems(self):
        # Create an Action Client for the FollowJointTrajectory action
        name_action_traj_base = "gatekeeper_bot_1_eye_controller/follow_joint_trajectory"
        self.action_client = ActionClient(self, FollowJointTrajectory, name_action_traj_base)

        # Wait for the action server to be available
        if not self.action_client.wait_for_server(timeout_sec=5.0):
            error_msg = "Action server not available. Exiting..."
            assert False, error_msg

        # Create a FollowJointTrajectory goal
        self.goal_msg = FollowJointTrajectory.Goal()
        self.goal_msg.trajectory = JointTrajectory()
        self.goal_msg.trajectory.joint_names = [
            "gatekeeper_bot_1_eye_yaw_joint",
            "gatekeeper_bot_1_eye_pitch_joint"
        ]

    def init_arms(self):
        self.arm_dict = {}
        self.arm_goal_dict = {}
        self.init_arm_systems("left")
        self.init_arm_systems("right")

    def init_arm_systems(self, arm_side):
        name_action_traj_base = "/gatekeeper_bot_1_"+arm_side+"_arm_controller/follow_joint_trajectory"
        arm_action_client = ActionClient(self, FollowJointTrajectory, name_action_traj_base)

        # Wait for the action server to be available
        if not arm_action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('Action server not available. Exiting...')
            return

        # Create a FollowJointTrajectory goal
        arm_goal_msg = FollowJointTrajectory.Goal()
        arm_goal_msg.trajectory = JointTrajectory()
        arm_goal_msg.trajectory.joint_names = [ "gatekeeper_bot_1_arm1_"+arm_side+"_joint",
                                            "gatekeeper_bot_1_arm2_"+arm_side+"_joint",
                                            "gatekeeper_bot_1_arm3_a_"+arm_side+"_joint",
                                            "gatekeeper_bot_1_arm3_b_"+arm_side+"_joint",
                                            "gatekeeper_bot_1_arm4_"+arm_side+"_joint"]

        self.arm_dict[arm_side] = arm_action_client
        self.arm_goal_dict[arm_side] = arm_goal_msg


    def init_body_systems(self):
        name_action_traj_base = "/gatekeeper_bot_1_crane_system_controller/follow_joint_trajectory"
        self.body_action_client = ActionClient(self, FollowJointTrajectory, name_action_traj_base)

        # Wait for the action server to be available
        if not self.body_action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('Action server not available. Exiting...')
            return

        # Create a FollowJointTrajectory goal
        self.body_goal_msg = FollowJointTrajectory.Goal()
        self.body_goal_msg.trajectory = JointTrajectory()
        self.body_goal_msg.trajectory.joint_names = ['gatekeeper_bot_1_prismatic_crane_x_axis_joint',
                                            'gatekeeper_bot_1_prismatic_crane_y_axis_joint',
                                            'gatekeeper_bot_1_prismatic_crane_z_axis_joint',
                                            'gatekeeper_bot_1_revolute_crane_joint']

    def move_eye(self, eye_yaw, eye_pitch, time_to_reach=0, time_to_reach_ns=0):
        # Create a trajectory point
        point = JointTrajectoryPoint()
        # Use the provided joint positions
        point.positions = [eye_yaw, eye_pitch]
        point.time_from_start.sec = time_to_reach  # Use the provided time
        point.time_from_start.nanosec = time_to_reach_ns  # Use the provided time in nanoseconds

        # Add the trajectory point to the goal
        self.goal_msg.trajectory.points = [point]

        # Send the goal to the action server
        future = self.action_client.send_goal_async(self.goal_msg)
        future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Goal Eye rejected')
            return

        self.get_logger().debug('Goal Eye accepted')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        result = future.result().result
        self.get_logger().debug(f'Goal Eye result: {result}')

    # ARMS
    def get_arms_list(self):
        return list(self.arm_dict.keys())

    def move_arm(self, arm_side, arm1, arm2, arm3a, arm3b, arm4, time_to_reach=0, time_to_reach_ns=0):
 
        # Create a trajectory point
        point = JointTrajectoryPoint()
        # Use the provided joint positions
        point.positions = [ arm1,
                            arm2,
                            arm3a,
                            arm3b,
                            arm4]
        point.time_from_start.sec = time_to_reach  # Use the provided time
        point.time_from_start.nanosec = time_to_reach_ns  # Use the provided time in nanoseconds

        # Add the trajectory point to the goal
        self.arm_goal_dict[arm_side].trajectory.points = [point]

        # Send the goal to the action server
        future = self.arm_dict[arm_side].send_goal_async(self.arm_goal_dict[arm_side])
        future.add_done_callback(self.arm_goal_response_callback)

    def arm_goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Goal Arm rejected')
            return

        self.get_logger().debug('Goal Arm accepted')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.arm_get_result_callback)

    def arm_get_result_callback(self, future):
        result = future.result().result
        self.get_logger().debug(f'Goal Arm result: {result}')


    # Body
    def move_body(self, prismatic_crane_x_axis_joint, prismatic_crane_y_axis_joint, prismatic_crane_z_axis_joint, prismatic_crane_yaw_axis_joint, time_to_reach=0, time_to_reach_ns=0):

        # Create a trajectory point
        point = JointTrajectoryPoint()
        # Use the provided joint positions
        point.positions = [ prismatic_crane_x_axis_joint,
                            prismatic_crane_y_axis_joint,
                            prismatic_crane_z_axis_joint,
                            prismatic_crane_yaw_axis_joint]
        point.time_from_start.sec = time_to_reach  # Use the provided time
        point.time_from_start.nanosec = time_to_reach_ns  # Use the provided time in nanoseconds

        # Add the trajectory point to the goal
        self.body_goal_msg.trajectory.points.append(point)

        # Add the trajectory point to the goal
        self.body_goal_msg.trajectory.points = [point]

        # Send the goal to the action server
        future = self.body_action_client.send_goal_async(self.body_goal_msg)
        future.add_done_callback(self.body_goal_response_callback)

    def body_goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Goal Body rejected')
            return

        self.get_logger().debug('Goal Body accepted')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.body_get_result_callback)

    def body_get_result_callback(self, future):
        result = future.result().result
        self.get_logger().debug(f'Goal Body result: {result}')