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
	EVALUATING = 2
	DONE = 3

MAX_LIN_VEL = 0.2
MAX_ANG_VEL = 0.2

# Searching
SEARCH_ANG_VEL = 0.4
IGNORE_RADIUS = 0.3

# Approaching
LOST_TIMEOUT = 2.0
GOAL_TOLERANCE = 0.1
ANGLE_TOLERANCE = 0.1
GOAL_DIST_FROM_MARKER = 0.5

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
		self.declare_parameter('marker_left', 0)
		self.declare_parameter('marker_right', 1)
		self.declare_parameter('marker_done', 2)

		marker_left =  self.get_parameter('marker_left').value
		marker_right =  self.get_parameter('marker_right').value
		marker_done =  self.get_parameter('marker_done').value

		# Declarations TEMP (to be changed using namespaces)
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
		self.last_state = -1

		self.known_ids = {
			# 'marker': spin_dir
			marker_left: 1.0, 
			marker_right: -1.0,
			marker_done: 0.0
		}

		self.markers = {}
		self.target_marker_id = -1
		self.marker_last_seen = 0.0
		self.marker_to_ignore = {
			'id': -1,
			'x': 0.0,
			'y': 0.0
		}

		self.spin_dir = 1.0

		self.current_yaw = 0.0
		self.current_x = 0.0
		self.current_y = 0.0


	#################
	#### HELPERS ####
	#################

	def marker_to_world_xy(self, position):
		pose_ros = cam_to_ros([position.x, position.y, position.z])
		
		sin_theta = np.sin(self.current_yaw)
		cos_theta = np.cos(self.current_yaw)

		x_world = self.current_x + pose_ros[0] * cos_theta - pose_ros[1] * sin_theta
		y_world = self.current_y + pose_ros[0] * sin_theta + pose_ros[1] * cos_theta

		return x_world, y_world


	def is_marker_ignored(self, marker_id, position):
		if marker_id != self.marker_to_ignore['id']:
			return False

		marker_x, marker_y = self.marker_to_world_xy(position)
		distance = np.linalg.norm([
			marker_x - self.marker_to_ignore['x'],
			marker_y - self.marker_to_ignore['y'],
		])

		return distance < IGNORE_RADIUS


	#################
	### CALLBACKS ###
	#################

	def marker_callback(self, msg):
		for marker in msg.markers:
			if not self.is_marker_ignored(marker.marker_id, marker.pose.position):
				self.markers[marker.marker_id] = marker.pose


	def odom_callback(self, msg):
		orientation = msg.pose.pose.orientation
		_, _, self.current_yaw = euler_from_quaternion([
			orientation.x,
			orientation.y,
			orientation.z,
			orientation.w
		])

		position = msg.pose.pose.position
		self.current_x = position.x
		self.current_y = position.y


	##############
	### STATES ###
	##############

	def search(self) -> State:
		for marker_id in self.known_ids:
			if marker_id in self.markers:
				self.target_marker_id = marker_id
				self.marker_last_seen = time.monotonic()
				return State.APPROACHING

		cmd = Twist()
		cmd.angular.z = self.spin_dir * SEARCH_ANG_VEL
		self.pub_twist.publish(cmd)
		return State.SEARCHING


	def approach(self) -> State:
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

		self.get_logger().info(f'Distance: {dist_to_goal}, angle: {angle}')

		if abs(angle) < ANGLE_TOLERANCE and dist_to_goal < GOAL_TOLERANCE:
			self.pub_twist.publish(cmd)

			x, y = self.marker_to_world_xy(pose.position)
			self.marker_to_ignore = {
				'id': self.target_marker_id,
				'x': x,
				'y': y
			}

			return State.EVALUATING

		cmd.linear.x = clip(goal_pos[0], -MAX_LIN_VEL, MAX_LIN_VEL)
		cmd.linear.y = clip(goal_pos[1], -MAX_LIN_VEL, MAX_LIN_VEL)
		cmd.angular.z = clip(angle, -MAX_ANG_VEL, MAX_ANG_VEL)

		self.pub_twist.publish(cmd)
		return State.APPROACHING


	def evaluate(self) -> State:
		spin = self.known_ids[self.target_marker_id]

		if spin == 0:
			self.pub_twist.publish(Twist())
			return State.DONE

		self.target_marker_id = -1
		self.marker_last_seen = 0.0
		self.spin_dir = spin
		
		return State.SEARCHING
	

	def done(self):
		# TODO
		# finish the program?
		...


	##################
	### MAIN LOGIC ###
	##################

	def tick(self):
		if self.state == State.SEARCHING:
			if self.last_state != self.state:
				self.get_logger().info('Searching...')

				led_msg = LedModuleMode()
				led_msg.mode = LedModuleMode.PULSE
				led_msg.params = [255, 0, 0, 50]
				self.pub_led.publish(led_msg)

			self.last_state = self.state
			self.state = self.search()

		elif self.state == State.APPROACHING:
			if self.last_state != self.state:
				self.get_logger().info(f'Approaching... target_marker_id: {self.target_marker_id}')

				led_msg = LedModuleMode()
				led_msg.mode = LedModuleMode.PULSE
				led_msg.params = [0, 255, 0, 50]
				self.pub_led.publish(led_msg)

			self.last_state = self.state
			self.state = self.approach()

		elif self.state == State.EVALUATING:
			if self.last_state != self.state:
				self.get_logger().info('Evaluating...')

			self.last_state = self.state
			self.state = self.evaluate()

		elif self.state == State.DONE:
			if self.last_state != self.state:
				self.get_logger().info('Done!')

				led_msg = LedModuleMode()
				led_msg.mode = LedModuleMode.NONE
				self.pub_led.publish(led_msg)

			self.last_state = self.state
			self.state = self.done()

		self.markers.clear()


def main(args=None):
	rclpy.init(args=args)
	node = ArNavigatingNode()
	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		pass
	except Exception as e:
		node.get_logger().error(f"Exception occurred: {e}")
	finally:
		node.destroy_node()


if __name__ == '__main__':
	main()
