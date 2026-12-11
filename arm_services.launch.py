"""Load the real plugin, but do not configure/activate hardware or execution."""
import xml.etree.ElementTree as ET
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    config = (MoveItConfigsBuilder('em_robot_description', package_name='em_robot_moveit_config')
              .robot_description(file_path='config/em_robot_description_arm_only.urdf.xacro',
                                 mappings={'hardware_plugin': 'em_robot_hardware_can/EmRobotHardwareCan'})
              .robot_description_semantic(file_path='config/em_robot_description_arm_only.srdf')
              .to_moveit_configs())
    tree = ET.fromstring(config.robot_description['robot_description'])
    hardware = tree.findall('ros2_control')
    names = [item.attrib['name'] for item in hardware]
    if len(names) != 1 or hardware[0].findtext('hardware/plugin') != 'em_robot_hardware_can/EmRobotHardwareCan':
        raise RuntimeError('Unexpected hardware layout; review this robot before startup')
    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[config.robot_description]),
        Node(package='controller_manager', executable='ros2_control_node',
             parameters=[config.robot_description, str(config.package_path/'config/ros2_controllers.yaml'),
                         {'hardware_components_initial_state.unconfigured': names}]),
        Node(package='moveit_ros_move_group', executable='move_group',
             parameters=[config.to_dict(), {'allow_trajectory_execution': False,
                                           'publish_robot_description_semantic': True}])])
