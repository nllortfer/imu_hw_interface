from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    pkg_dir = get_package_share_directory("imu_hw_interface")

    pub_node = Node(
        package="imu_hw_interface",
        executable="imu_hw_interface",
        name="imu_hw_interface",
        output="screen",
    ) 

    ld = LaunchDescription()
    ld.add_action(pub_node)

    return ld

