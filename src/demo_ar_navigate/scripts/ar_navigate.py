#!/usr/bin/env python3

import rclpy
import time
import numpy as np
from enum import Enum
from tf_transformations import quaternion_matrix, euler_from_quaternion
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from aruco_opencv_msgs.msg import ArucoDetection
from robotont_msgs.msg import LedModuleMode

class State(Enum):
	SEARCHING = 0
	APPROACHING = 1
	EXECUTING = 2
	DONE = 3

KNOWN_IDS = {
	53: np.pi / 2,
	54: -np.pi / 2
}

MAX_LIN_VEL = 0.2
MAX_ANG_VEL = 0.2

# Searching
SEARCH_ANG_VEL = 0.2

# Approaching
LOST_TIMEOUT = 2.0
GOAL_TOLERANCE = 0.1
ANGLE_TOLERANCE = 0.1
GOAL_DIST_FROM_MARKER = 0.5

# Executing
K_P = 1


def wrap_angle(angle):
	return (angle + np.pi) % (2 * np.pi) - np.pi


def clip(val, min_val, max_val):
	return min(max(min_val, val), max_val)


def cam_to_ros(vec):
	return np.array([
	vec[2],		# forward/backward:	cam z
	-vec[0],	# left/right:		-cam x
	-vec[1],	# up/down:			-cam y
	])


class ArNavigatingNode(Node):
	def __init__(self):
		super().__init__('ar_navigate')

		# Declarations
		self.declare_parameter('odom_topic', '/odom')
		self.declare_parameter('cmd_vel_topic', '/cmd_vel')
		self.declare_parameter('led_mode_topic', '/led_mode')

		odom_topic = self.get_parameter('odom_topic').value
		cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
		led_mode_topic = self.get_parameter('led_mode_topic').value

		# ROS shenanigans
		self.sub_marker = self.create_subscription(ArucoDetection, 'aruco_detections', self.marker_callback, 1)
		self.sub_odom = self.create_subscription(Odometry, odom_topic, self.odom_callback, 1)

		self.pub_twist = self.create_publisher(Twist, cmd_vel_topic, 1)
		self.pub_led = self.create_publisher(LedModuleMode, led_mode_topic, 1)

		self.timer = self.create_timer(0.1, self.tick)

		# Variables
		self.state = State.SEARCHING

		self.markers = {}
		self.target_marker_id = -1
		self.marker_last_seen = 0.0

		self.goal_yaw = 0.0
		self.current_yaw = 0.0


	#################
	### CALLBACKS ###
	#################

	def marker_callback(self, msg):
		for marker in msg.markers:
			self.markers[marker.marker_id] = marker.pose


	def odom_callback(self, msg):
		orientation = msg.pose.pose.orientation

		_, _, self.current_yaw = euler_from_quaternion([
			orientation.x,
			orientation.y,
			orientation.z,
			orientation.w
		])


	##############
	### STATES ###
	##############

	def search(self) -> State:
		self.get_logger().info(f'Searching...')

		for marker_id in KNOWN_IDS:
			if marker_id in self.markers:
				self.target_marker_id = marker_id
				self.marker_last_seen = time.monotonic()
				return State.APPROACHING

		cmd = Twist()
		cmd.angular.z = SEARCH_ANG_VEL
		self.pub_twist.publish(cmd)
		return State.SEARCHING


	def approach(self) -> State:
		self.get_logger().info(f'Approaching... target_marker_id: {self.target_marker_id}')
		pose = self.markers.get(self.target_marker_id)
		cmd = Twist()

		if pose is None:
			if time.monotonic() - self.marker_last_seen > LOST_TIMEOUT:
				self.get_logger().warn(f'Lost marker in approaching...')
				self.target_marker_id = -1
				return State.SEARCHING
			self.pub_twist.publish(cmd)
			return State.APPROACHING

		# source: https://github.com/robotont-demos/demo_ar_follow_the_leader/blob/jazzy/scripts/ar_follow_the_leader.py
		marker_position = np.array([
			pose.position.x,
			pose.position.y,
			pose.position.z,
			0])
		marker_orientation = (
			pose.orientation.x,
			pose.orientation.y,
			pose.orientation.z,
			pose.orientation.w
		)

		goal_dir = np.array([0, 0, 1, 0])

		rot_mat = quaternion_matrix(marker_orientation)
		goal_dir = rot_mat.dot(goal_dir)
		goal_pos = marker_position + (goal_dir * GOAL_DIST_FROM_MARKER)

		goal_pos = cam_to_ros(goal_pos[:3])
		marker_position_ros = cam_to_ros(marker_position[:3])

		dist_to_goal = np.linalg.norm(goal_pos[0:2])
		angle = np.arctan2(marker_position_ros[1], marker_position_ros[0])

		if abs(angle) < ANGLE_TOLERANCE or dist_to_goal < GOAL_TOLERANCE:
			self.pub_twist.publish(cmd)
			return State.EXECUTING

		cmd.linear.x = clip(goal_pos[0], -MAX_LIN_VEL, MAX_LIN_VEL)
		cmd.linear.y = clip(goal_pos[1], -MAX_LIN_VEL, MAX_LIN_VEL)
		cmd.angular.z = clip(angle, -MAX_ANG_VEL, MAX_ANG_VEL)

		self.pub_twist.publish(cmd)
		return State.APPROACHING


	def execute(self) -> State:
		self.get_logger().info(f'Executing goal... goal_yaw: {self.goal_yaw}')

		cmd = Twist()
		error = wrap_angle(self.goal_yaw - self.current_yaw)

		if abs(error) < ANGLE_TOLERANCE:
			self.pub_twist.publish(cmd)
			return State.DONE

		cmd.angular.z = clip(error * K_P, -MAX_ANG_VEL, MAX_ANG_VEL)
		self.pub_twist.publish(cmd)
		return State.EXECUTING


	##################
	### MAIN LOGIC ###
	##################

	def tick(self):
		self.get_logger().info(f'In tick, state: {self.state}')
		if self.state == State.SEARCHING:
			led_msg = LedModuleMode()
			led_msg.mode = LedModuleMode.PULSE
			led_msg.params = [255, 0, 0, 50]
			self.pub_led.publish(led_msg)

			self.state = self.search()

		elif self.state == State.APPROACHING:
			led_msg = LedModuleMode()
			led_msg.mode = LedModuleMode.PULSE
			led_msg.params = [0, 255, 0, 50]
			self.pub_led.publish(led_msg)

			self.state = self.approach()
			if (self.state is State.EXECUTING):
				self.goal_yaw = self.current_yaw + KNOWN_IDS[self.target_marker_id]

		elif self.state == State.EXECUTING:
			led_msg = LedModuleMode()
			led_msg.mode = LedModuleMode.PULSE
			led_msg.params = [0, 0, 255, 50]
			self.pub_led.publish(led_msg)

			self.state = self.execute()

		elif self.state == State.DONE:
			self.state = State.SEARCHING

		self.markers.clear()


def main(args=None):
	rclpy.init(args=args)
	node = ArNavigatingNode()
	try:
		node.get_logger().info('In try')
		rclpy.spin(node)
	except KeyboardInterrupt:
		pass
	except Exception as e:
		node.get_logger().info(f'In except: {e}')
	finally:
		node.destroy_node()


if __name__ == '__main__':
	main()
