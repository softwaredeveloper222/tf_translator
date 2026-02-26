# static_tf_publisher (ROS 2)

This repository contains two ROS 2 packages that help with TF and point cloud processing:

- metroml_static_cloud_tf
  - A component node that subscribes to a PointCloud2 stream, transforms the points into a target TF frame using TF2, and republishes the transformed cloud. Topics, target frame, and QoS are configurable via parameters and launch arguments.
- metroml_tf_control
  - A small utility/node intended to control TF in your system (e.g., publish or manage certain transforms). See the section below for usage information.

Both packages are built with ament/colcon and target ROS 2 (Humble+, tested patterns).


## Install and build

Prerequisites:
- ROS 2 installed and sourced (e.g., Humble, Iron, Jazzy)
- colcon, vcstool, and common build dependencies

Build steps:

```bash
# From your workspace root
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
# Clone this repo
git clone https://github.com/your-org/static_tf_publisher.git
cd ..
# Source ROS and build
source /opt/ros/$ROS_DISTRO/setup.bash
colcon build --packages-up-to metroml_static_cloud_tf metroml_tf_control
source install/setup.bash
```

Docker users can use the provided Dockerfile as a reference. The entrypoint.sh sources and runs the workspace.


## Package: metroml_static_cloud_tf

### What it does

cloud_frame_transformer subscribes to a sensor_msgs/PointCloud2, looks up a transform from the point cloud’s header frame to a target frame, transforms all XYZ points, and republishes the cloud with a configurable QoS.

- Input: PointCloud2 on a configurable topic (default: /points)
- Output: PointCloud2 on a configurable topic (default: /metroml/source_cloud)
- Target frame: TF frame into which to transform (default: map)
- QoS: Reliability, durability, history, and depth (for publisher). Subscription reliability can be set too.

### Node name and executable

- Component class: metroml_static_cloud_tf::CloudFrameTransformer
- Executable: cloud_frame_transformer_node

### Parameters (and defaults)

- input_topic (string, default: /points)
- output_topic (string, default: /metroml/source_cloud)
- target_frame (string, default: map)
- input_qos_reliability (string, default: reliable)  # best_effort | reliable
- output_qos_reliability (string, default: reliable) # best_effort | reliable
- output_qos_durability (string, default: volatile)     # volatile | transient_local
- output_qos_history (string, default: keep_last)       # keep_last | keep_all
- output_qos_depth (int, default: 5)                    # used when keep_last

Header policy and dynamic identity fallback:
- If a TF from cloud.header.frame_id to target_frame is available, the node transforms XYZ and sets out.header.frame_id = target_frame.
- If TF is not yet available, the node publishes using identity (no translation/rotation), keeps coordinates unchanged, and sets out.header.frame_id = cloud.header.frame_id. It switches automatically to TF once it becomes available.

### Run directly

Examples using ros2 run:

```bash
# Minimal run with defaults
ros2 run metroml_static_cloud_tf cloud_frame_transformer_node

# Override topics and target frame
ros2 run metroml_static_cloud_tf cloud_frame_transformer_node \
  --ros-args \
  -p input_topic:=/lidar/points \
  -p output_topic:=/lidar/tf_source \
  -p target_frame:=map

# Configure QoS
ros2 run metroml_static_cloud_tf cloud_frame_transformer_node \
  --ros-args \
  -p input_qos_reliability:=reliable \
  -p output_qos_reliability:=reliable \
  -p output_qos_durability:=transient_local \
  -p output_qos_history:=keep_last -p output_qos_depth:=10
```

### Launch file and launch-time arguments

A launch file is provided at metroml_static_cloud_tf/launch/transform_cloud.launch.py. It exposes the node parameters as launch arguments, so you can override them on the command line:

```bash
# Example (as requested):
ros2 launch metroml_static_cloud_tf transform_cloud.launch.py \
  output_topic:=/lidar/tf_source \
  target_frame:=map \
  output_qos_reliability:=reliable

# Additional examples:
ros2 launch metroml_static_cloud_tf transform_cloud.launch.py \
  input_topic:=/points_raw \
  output_qos_history:=keep_all \
  output_qos_durability:=transient_local
```

Available launch arguments (mirror the parameters):
- input_topic
- output_topic
- target_frame
- input_qos_reliability
- output_qos_reliability
- output_qos_durability
- output_qos_history
- output_qos_depth


### Unified launch (cloud transformer + TF control)

A unified launch starts both the cloud transformer and the TF control node together so your web UI/rosbridge previews and saved transforms are active immediately:

```bash
ros2 launch metroml_static_cloud_tf transform_cloud_with_tf_control.launch.py \
  input_topic:=/lidar_points \
  output_topic:=/tf_points \
  target_frame:=map \
  child_frame:=hesai_lidar \
  save_path:=/absolute/or/relative/path/metroml_source_tf.yaml
```

- save_path is optional; if omitted, metroml_tf_control uses ~/.ros/metroml_source_tf.yaml by default.
- The control node publishes the last saved transform on /metroml/source_tf with transient_local QoS so other services can discover it.

## Package: metroml_tf_control

A companion node that lets your web UI (via rosbridge) preview, save, and persist the transform between your target frame (e.g., map) and the sensor frame (e.g., lidar_frame).

Key topics/services:
- /metroml/source_tf_preview (geometry_msgs/TransformStamped, best_effort): publish previews from the UI.
- /metroml/save_tf (std_srvs/Trigger): request to persist the last preview to YAML and broadcast as static TF.
- /metroml/source_tf (geometry_msgs/TransformStamped, transient_local reliable): last saved transform, latched for late subscribers.

Startup behavior and parameters:
- Parameters:
  - target_frame (string, default: map): TF parent frame to publish under (e.g., map).
  - child_frame (string, default: hesai_lidar): TF child frame (sensor frame).
  - save_path (string, default: ~/.ros/metroml_source_tf.yaml): YAML file used to persist/load the transform.
- On startup, the node attempts to load a previously saved transform from save_path. If found, it publishes that static transform and also republishes it on /metroml/source_tf (transient_local).
- If no saved transform is found, the node now publishes an identity static transform target_frame -> child_frame immediately. This ensures the map frame exists from t=0 and downstream nodes can transform clouds into map right away. You can later preview and save a calibrated transform, which will replace the identity one and be persisted.

This package currently provides a node in src/tf_control_node.cpp and a launch file launch/tf_control.launch.py. Typical usage:

```bash
ros2 launch metroml_tf_control tf_control.launch.py
```

You can also use the unified launch below, which starts both nodes and passes parameters (including child_frame).


## Development notes

- QoS strings are parsed simply; unknown values fall back to existing defaults at runtime. Prefer values from the sets in the tables above.
- Transform lookup uses tf2::TimePointZero (latest available transform).
- If TF lookup fails, the cloud transformer publishes using identity (0 translation/rotation) and keeps header.frame_id as the source frame until TF becomes available; then it switches automatically.


## Troubleshooting

- No output on the topic? Verify that TF for (cloud.header.frame_id -> target_frame) is available.
- QoS mismatches can cause no data to flow. Try matching reliability and durability with your upstream/downstream nodes.
- Use ros2 topic echo/info to inspect topics and QoS.


## License

Specify your project license here.
