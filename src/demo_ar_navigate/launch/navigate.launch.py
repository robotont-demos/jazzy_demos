import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def robot_topic_create(robot_id, topic):
	return PythonExpression(["'/rt' + '", robot_id, "' + '/" + topic + "'"])


def generate_launch_description():
	ld = LaunchDescription()

	# Arguments
	ld.add_action(DeclareLaunchArgument(
		'robot_id',
		default_value='0',
		description='used for topic construction'
	))

	ld.add_action(DeclareLaunchArgument(
		'marker_size',
		default_value='0.1',
		description='ArUco marker size in meters'
	))

	# Nodes
	ld.add_action(Node(
		package='aruco_opencv',
		executable='aruco_tracker_autostart',
		parameters=[{
			'cam_base_topic': robot_topic_create(LaunchConfiguration('robot_id'), 'camera/image_raw'),
			'marker_dict': '5X5_250',
			'marker_size': LaunchConfiguration('marker_size'),
			'image_sub_qos.reliability': 1
			}]
	))

	ld.add_action(Node(
		package='demo_ar_navigate',
		executable='ar_navigate.py',
		parameters=[
			{
				'odom_topic': robot_topic_create(LaunchConfiguration('robot_id'), 'odom'),
				'cmd_vel_topic': robot_topic_create(LaunchConfiguration('robot_id'), 'cmd_vel'),
				'led_mode_topic': robot_topic_create(LaunchConfiguration('robot_id'), 'led_mode')
			},
			os.path.join(get_package_share_directory('demo_ar_navigate'), 'config', 'params.yaml')
		]
	))

	return ld