from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    target_frame_arg = DeclareLaunchArgument(
        'target_frame', default_value='map',
        description='TF parent frame to publish under (e.g., map)')
    child_frame_arg = DeclareLaunchArgument(
        'child_frame', default_value='hesai_lidar',
        description='TF child frame (sensor frame), e.g., lidar frame')
    save_path_arg = DeclareLaunchArgument(
        'save_path', default_value='/etc/metrolla/metroml_source_tf.yaml',
        description='Path to persist saved TF (persistent volume)')

    node = Node(
        package='metroml_tf_control',
        executable='tf_control_node',
        name='tf_control_node',
        output='screen',
        parameters=[
            {'target_frame': LaunchConfiguration('target_frame')},
            {'child_frame': LaunchConfiguration('child_frame')},
            {'save_path': LaunchConfiguration('save_path')},
        ]
    )

    return LaunchDescription([
        target_frame_arg,
        child_frame_arg,
        save_path_arg,
        node,
    ])

