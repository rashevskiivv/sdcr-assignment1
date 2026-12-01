# 'from X import Y' = take the name Y out of module X so it can be used directly.
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


# ros2 launch calls this function by name; it must return a LaunchDescription.
def generate_launch_description():
    # Substitutions are not strings yet: they are resolved when the launch runs.
    pkg = FindPackageShare('sdcr_assignment1')  # -> install/.../share/sdcr_assignment1
    use_mock = LaunchConfiguration('use_mock_hardware')  # value of the launch argument

    # Command([...]) runs 'xacro <file> use_mock_hardware:=<value>' and captures its stdout (the URDF).
    # ParameterValue(..., value_type=str) tells ROS to treat that output as a plain string parameter.
    # {'key': value} is a Python dict (key -> value map): one ROS parameter named robot_description.
    robot_description = {'robot_description': ParameterValue(
        Command(['xacro ', PathJoinSubstitution([pkg, 'urdf', 'cell.urdf.xacro']),
                 ' use_mock_hardware:=', use_mock]),
        value_type=str)}
    controllers = PathJoinSubstitution([pkg, 'config', 'controllers.yaml'])

    # The list [...] is every action the launch file starts, in this order.
    return LaunchDescription([
        DeclareLaunchArgument('use_mock_hardware', default_value='true'),
        # gdb:=true runs the controller manager under gdb and prints all threads' backtraces on a crash.
        DeclareLaunchArgument('gdb', default_value='false'),
        # Controller manager: loads the <ros2_control> hardware and runs the update loop.
        # condition=... : only one of the two Node actions is started, depending on the 'gdb' argument.
        Node(package='controller_manager', executable='ros2_control_node',
             parameters=[robot_description, controllers], output='screen',
             condition=UnlessCondition(LaunchConfiguration('gdb'))),
        Node(package='controller_manager', executable='ros2_control_node',
             parameters=[robot_description, controllers], output='screen',
             prefix=['gdb -batch -ex run -ex "thread apply all bt 25" --args'],
             condition=IfCondition(LaunchConfiguration('gdb'))),
        # /joint_states + URDF -> TF of every link (it also computes the gripper's mimic joints).
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[robot_description]),
        # Asks the controller manager to load, configure and activate the broadcaster.
        Node(package='controller_manager', executable='spawner',
             arguments=['joint_state_broadcaster']),
        # (a) position controller: loaded and activated.
        Node(package='controller_manager', executable='spawner',
             arguments=['joint_trajectory_controller']),
        # (b) velocity controller: loaded and configured but inactive; activate it by switching.
        Node(package='controller_manager', executable='spawner',
             arguments=['forward_velocity_controller', '--inactive']),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', PathJoinSubstitution([pkg, 'rviz', 'config.rviz'])]),
    ])
