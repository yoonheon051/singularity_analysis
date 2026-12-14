"""로봇 없이 특이점 회피 컨트롤러 돌려 보기 (ros2_control 모의 하드웨어)

    ros2 launch singularity_avoidance_controller mock_demo.launch.py              # RViz 함께
    ros2 launch singularity_avoidance_controller mock_demo.launch.py rviz:=false  # 화면 없이
    # 다른 터미널: 아래로 5 cm/s 5초 → 손목 특이점 앞에서 멈추는지
    ros2 run singularity_avoidance_controller twist_demo.py
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('singularity_avoidance_controller')
    xacro_file = PathJoinSubstitution([pkg, 'urdf', 'm0609_mock.urdf.xacro'])
    controllers = PathJoinSubstitution([pkg, 'config', 'm0609_controllers.yaml'])
    rviz_config = PathJoinSubstitution([FindPackageShare('my_robot_description'), 'rviz', 'default.rviz'])
    robot_description = {
        'robot_description': ParameterValue(Command([FindExecutable(name='xacro'), ' ', xacro_file]), value_type=str)
    }

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='RViz 를 띄울지'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[robot_description], output='screen'),
        # Humble 은 매개변수로, Jazzy 는 /robot_description 토픽으로 모델을 받음 → 둘 다 줌
        Node(package='controller_manager', executable='ros2_control_node',
             parameters=[robot_description, controllers],
             remappings=[('~/robot_description', '/robot_description')], output='screen'),
        Node(package='controller_manager', executable='spawner',
             arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager']),
        Node(package='controller_manager', executable='spawner',
             arguments=['singularity_avoidance_controller', '--controller-manager', '/controller_manager']),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_config],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
