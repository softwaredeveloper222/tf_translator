#include <rclcpp/rclcpp.hpp>
#include "cloud_frame_transformer.cpp"

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions opts;
  opts.use_intra_process_comms(true);
  auto node = std::make_shared<metroml_static_cloud_tf::CloudFrameTransformer>(opts);
  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}

