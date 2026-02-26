from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Launch arguments with defaults matching node defaults
    input_topic_arg = DeclareLaunchArgument('input_topic', default_value='/lidar_points', description='Input PointCloud2 topic')
    output_topic_arg = DeclareLaunchArgument('output_topic', default_value='/tf_points', description='Output transformed PointCloud2 topic')
    target_frame_arg = DeclareLaunchArgument('target_frame', default_value='map', description='Target TF frame to transform into')

    # QoS controls
    input_qos_reliability_arg = DeclareLaunchArgument('input_qos_reliability', default_value='reliable', description='Input reliability: best_effort|reliable')
    output_qos_reliability_arg = DeclareLaunchArgument('output_qos_reliability', default_value='reliable', description='Output reliability: best_effort|reliable')
    output_qos_durability_arg = DeclareLaunchArgument('output_qos_durability', default_value='volatile', description='Output durability: volatile|transient_local')
    output_qos_history_arg = DeclareLaunchArgument('output_qos_history', default_value='keep_last', description='Output history: keep_last|keep_all')
    output_qos_depth_arg = DeclareLaunchArgument('output_qos_depth', default_value='5', description='Output depth (used when history=keep_last)')

    # Z-gate controls
    gate_enabled_arg = DeclareLaunchArgument('gate_enabled', default_value='false', description='Enable Z-gating safety check')
    gate_z_center_arg = DeclareLaunchArgument('gate_z_band_center', default_value='0.0', description='Center of Z-gate band')
    gate_z_halfwidth_arg = DeclareLaunchArgument('gate_z_band_halfwidth', default_value='200.0', description='Half-width of Z-gate band')

    # Modes and policies
    output_frame_mode_arg = DeclareLaunchArgument('output_frame_mode', default_value='fixed', description='Transformation mode: sensor|fixed|dual')

    node = Node(
        package='metroml_static_cloud_tf',
        executable='cloud_frame_transformer_node',
        name='cloud_frame_transformer',
        output='screen',
        parameters=[
            {'input_topic': LaunchConfiguration('input_topic')},
            {'output_topic': LaunchConfiguration('output_topic')},
            {'target_frame': LaunchConfiguration('target_frame')},
            {'output_frame_mode': LaunchConfiguration('output_frame_mode')},
            {'input_qos_reliability': LaunchConfiguration('input_qos_reliability')},
            {'output_qos_reliability': LaunchConfiguration('output_qos_reliability')},
            {'output_qos_durability': LaunchConfiguration('output_qos_durability')},
            {'output_qos_history': LaunchConfiguration('output_qos_history')},
            {'output_qos_depth': LaunchConfiguration('output_qos_depth')},
            {'gate.enabled': LaunchConfiguration('gate_enabled')},
            {'gate.z_band_center': LaunchConfiguration('gate_z_band_center')},
            {'gate.z_band_halfwidth': LaunchConfiguration('gate_z_band_halfwidth')},
        ]
    )

    return LaunchDescription([
        input_topic_arg,
        output_topic_arg,
        target_frame_arg,
        input_qos_reliability_arg,
        output_qos_reliability_arg,
        output_qos_durability_arg,
        output_qos_history_arg,
        output_qos_depth_arg,
        gate_enabled_arg,
        gate_z_center_arg,
        gate_z_halfwidth_arg,
        output_frame_mode_arg,
        node,
    ])

