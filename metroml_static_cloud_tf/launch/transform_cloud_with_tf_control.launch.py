import os
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def launch_setup(context, *args, **kwargs):
    config_path = LaunchConfiguration('lidar_config').perform(context)
    target_frame = LaunchConfiguration('target_frame').perform(context)
    output_frame_mode = LaunchConfiguration('output_frame_mode').perform(context)
    
    # Priority for filters: 1. ENV, 2. YAML, 3. Launch Argument
    env_filters = os.environ.get('LIDAR_TOPIC_FILTERS', '')
    topic_filters = LaunchConfiguration('topic_filters').perform(context)
    
    # Priority for single lidar: 1. ENV, 2. Launch Argument
    env_input_topic = os.environ.get('LIDAR_INPUT_TOPIC', '')
    env_output_topic = os.environ.get('LIDAR_OUTPUT_TOPIC', '')
    env_child_frame = os.environ.get('LIDAR_CHILD_FRAME', '')
    
    # QoS controls
    input_qos_reliability = LaunchConfiguration('input_qos_reliability').perform(context)
    output_qos_reliability = LaunchConfiguration('output_qos_reliability').perform(context)
    output_qos_durability = LaunchConfiguration('output_qos_durability').perform(context)
    output_qos_history = LaunchConfiguration('output_qos_history').perform(context)
    output_qos_depth = LaunchConfiguration('output_qos_depth').perform(context)
    
    nodes = []
    yaml_filters = []
    composable_nodes = []
    
    if config_path and os.path.exists(config_path):
        with open(config_path, 'r') as f:
            config = yaml.safe_load(f)
        
        yaml_filters = config.get('filters', [])
        lidars = config.get('lidars', [])
        for lidar in lidars:
            name = lidar.get('name')
            input_topic = lidar.get('input_topic')
            child_frame = lidar.get('child_frame')
            
            # If name is not provided, derive it from child_frame
            if not name:
                name = child_frame
            
            # Use same output topic for all by default, or could be unique
            output_topic = LaunchConfiguration('output_topic').perform(context)
            
            # Paths for saving TF
            # We use a unique save path per lidar based on its name
            save_dir = "/etc/metrolla"
            save_path = os.path.join(save_dir, f"{name}_tf.yaml")
            
            # Namespace for nodes to avoid collisions
            ns = name
            
            # Use same output topic for all by default, or could be unique
            output_topic_val = LaunchConfiguration('output_topic').perform(context)
            
            # Determine final filters for this lidar's control node
            # We pass all filters to all control nodes, the UI will pick them up
            final_filters = env_filters if env_filters else (yaml_filters if yaml_filters else topic_filters)

            cloud_composable_node = ComposableNode(
                package='metroml_static_cloud_tf',
                plugin='metroml_static_cloud_tf::CloudFrameTransformer',
                name='cloud_frame_transformer',
                namespace=ns,
                parameters=[
                    {'input_topic': input_topic},
                    {'output_topic': output_topic_val},
                    {'target_frame': target_frame},
                    {'output_frame_mode': output_frame_mode},
                    {'input_qos_reliability': input_qos_reliability},
                    {'output_qos_reliability': output_qos_reliability},
                    {'output_qos_durability': output_qos_durability},
                    {'output_qos_history': output_qos_history},
                    {'output_qos_depth': int(output_qos_depth)},
                ]
            )
            composable_nodes.append(cloud_composable_node)
            
            # TfControlNode is not yet a component, so we keep it as a regular Node for now
            tf_control_node = Node(
                package='metroml_tf_control',
                executable='tf_control_node',
                name='tf_control_node',
                namespace=ns,
                output='screen',
                parameters=[
                    {'target_frame': target_frame},
                    {'child_frame': child_frame},
                    {'save_path': save_path},
                    {'topic_filters': str(final_filters)}
                ],
                remappings=[
                    ('/metroml/source_tf', f'/metroml/{name}/source_tf'),
                    ('/metroml/source_tf_preview', f'/metroml/{name}/source_tf_preview'),
                    ('/metroml/save_tf', f'/metroml/{name}/save_tf'),
                ]
            )
            nodes.append(tf_control_node)

        if composable_nodes:
            container = ComposableNodeContainer(
                name='lidar_transformer_container',
                namespace='',
                package='rclcpp_components',
                executable='component_container',
                composable_node_descriptions=composable_nodes,
                output='screen',
            )
            nodes.append(container)
    else:
        # Fallback to single lidar mode using arguments or env
        input_topic = env_input_topic if env_input_topic else LaunchConfiguration('input_topic').perform(context)
        output_topic = env_output_topic if env_output_topic else LaunchConfiguration('output_topic').perform(context)
        child_frame = env_child_frame if env_child_frame else LaunchConfiguration('child_frame').perform(context)
        save_path = LaunchConfiguration('save_path').perform(context)
        
        # Use env filters if available, else launch argument
        final_filters = env_filters if env_filters else topic_filters
        
        cloud_node = Node(
            package='metroml_static_cloud_tf',
            executable='cloud_frame_transformer_node',
            name='cloud_frame_transformer',
            output='screen',
            parameters=[
                {'input_topic': input_topic},
                {'output_topic': output_topic},
                {'target_frame': target_frame},
                {'output_frame_mode': output_frame_mode},
                {'input_qos_reliability': input_qos_reliability},
                {'output_qos_reliability': output_qos_reliability},
                {'output_qos_durability': output_qos_durability},
                {'output_qos_history': output_qos_history},
                {'output_qos_depth': int(output_qos_depth)},
            ]
        )
        nodes.append(cloud_node)
        
        tf_control_node = Node(
            package='metroml_tf_control',
            executable='tf_control_node',
            name='tf_control_node',
            output='screen',
            parameters=[
                {'target_frame': target_frame},
                {'child_frame': child_frame},
                {'save_path': save_path},
                {'topic_filters': str(final_filters)}
            ]
        )
        nodes.append(tf_control_node)
        
    return nodes


def generate_launch_description():
    # Shared launch arguments
    return LaunchDescription([
        DeclareLaunchArgument(
            'lidar_config', default_value='',
            description='Path to YAML file defining multiple LiDARs'),
        DeclareLaunchArgument(
            'topic_filters', default_value="['*']",
            description='JSON list of topic patterns to whitelist (e.g. ["/lidar/*"])'),
        DeclareLaunchArgument(
            'input_topic', default_value='/lidar_points',
            description='Input PointCloud2 topic (single lidar mode)'),
        DeclareLaunchArgument(
            'output_topic', default_value='/tf_points',
            description='Output transformed PointCloud2 topic'),
        DeclareLaunchArgument(
            'target_frame', default_value='map',
            description='Target TF frame to transform into and TF parent frame for control node'),
        DeclareLaunchArgument(
            'child_frame', default_value='hesai_lidar',
            description='Child sensor frame for control node (single lidar mode)'),
        DeclareLaunchArgument(
            'output_frame_mode', default_value='fixed',
            description='Transformation mode: sensor (pass-through) or fixed (apply TF)'),
        DeclareLaunchArgument(
            'input_qos_reliability', default_value='reliable',
            description='Input reliability: best_effort|reliable'),
        DeclareLaunchArgument(
            'output_qos_reliability', default_value='reliable',
            description='Output reliability: best_effort|reliable'),
        DeclareLaunchArgument(
            'output_qos_durability', default_value='volatile',
            description='Output durability: volatile|transient_local'),
        DeclareLaunchArgument(
            'output_qos_history', default_value='keep_last',
            description='Output history: keep_last|keep_all'),
        DeclareLaunchArgument(
            'output_qos_depth', default_value='5',
            description='Output depth (used when history=keep_last)'),
        DeclareLaunchArgument(
            'save_path', default_value='',
            description='Optional override of TF save YAML path (single lidar mode)'),
        
        OpaqueFunction(function=launch_setup)
    ])
