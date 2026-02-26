#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <filesystem>

class TfControlNode : public rclcpp::Node {
public:
  TfControlNode() : rclcpp::Node("tf_control_node") {
    target_frame_ = this->declare_parameter<std::string>("target_frame", "map");
    child_frame_ = this->declare_parameter<std::string>("child_frame", "hesai_lidar");
    topic_filters_ = this->declare_parameter<std::string>("topic_filters", "['*']");
    // Default to persistent volume path
    save_path_ = this->declare_parameter<std::string>("save_path", std::string("/etc/metrolla/metroml_source_tf.yaml"));
    broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
    static_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
    saved_pub_ = this->create_publisher<geometry_msgs::msg::TransformStamped>("/metroml/source_tf", rclcpp::QoS(1).transient_local().reliable());
    preview_sub_ = this->create_subscription<geometry_msgs::msg::TransformStamped>(
      "/metroml/source_tf_preview", rclcpp::QoS(10).best_effort(),
      std::bind(&TfControlNode::onPreview, this, std::placeholders::_1));
    save_srv_ = this->create_service<std_srvs::srv::Trigger>(
      "/metroml/save_tf",
      std::bind(&TfControlNode::onSave, this, std::placeholders::_1, std::placeholders::_2));
    const bool loaded = loadSaved();
    if (!loaded) {
      // Publish identity static transform target_frame_ -> child_frame_
      geometry_msgs::msg::TransformStamped ts;
      ts.header.frame_id = target_frame_;
      ts.child_frame_id = child_frame_;
      ts.header.stamp = this->get_clock()->now();
      ts.transform.translation.x = 0.0;
      ts.transform.translation.y = 0.0;
      ts.transform.translation.z = 0.0;
      ts.transform.rotation.x = 0.0;
      ts.transform.rotation.y = 0.0;
      ts.transform.rotation.z = 0.0;
      ts.transform.rotation.w = 1.0;
      static_broadcaster_->sendTransform(ts);
      saved_pub_->publish(ts);
      RCLCPP_INFO(this->get_logger(), "No saved TF found at startup. Publishing identity static TF %s -> %s", target_frame_.c_str(), child_frame_.c_str());
    }
  }
private:
  void onPreview(const geometry_msgs::msg::TransformStamped::SharedPtr msg) {
    geometry_msgs::msg::TransformStamped dyn = *msg;
    dyn.header.stamp = this->get_clock()->now();
    if (dyn.header.frame_id.empty()) dyn.header.frame_id = target_frame_;
    broadcaster_->sendTransform(dyn);
    last_preview_ = dyn;
    has_preview_ = true;
  }
  void onSave(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
              std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
    if (!has_preview_) {
      res->success = false;
      res->message = "no preview transform";
      return;
    }
    // Validate preview fields and set defaults
    geometry_msgs::msg::TransformStamped ts = last_preview_;
    if (ts.header.frame_id.empty()) {
      ts.header.frame_id = target_frame_;
    }
    if (ts.child_frame_id.empty()) {
      res->success = false;
      res->message = "empty child_frame_id";
      return;
    }
    if (ts.header.frame_id == ts.child_frame_id) {
      res->success = false;
      res->message = "parent and child frame identical";
      return;
    }
    ts.header.stamp = this->get_clock()->now();
    static_broadcaster_->sendTransform(ts);
    saved_pub_->publish(ts);
    persist(ts);
    res->success = true;
    res->message = "saved";
  }
  void persist(const geometry_msgs::msg::TransformStamped & ts) {
    if (save_path_.empty()) return;
    try {
      // Ensure directory exists
      const auto pos = save_path_.find_last_of('/');
      if (pos != std::string::npos) {
        const std::string dir = save_path_.substr(0, pos);
        std::error_code ec;
        std::filesystem::create_directories(dir, ec);
        if (ec) {
          RCLCPP_ERROR(this->get_logger(), "Failed to create directory %s: %s", dir.c_str(), ec.message().c_str());
          return;
        }
      }

      YAML::Node root;
      root["parent_frame"] = ts.header.frame_id;
      root["child_frame"] = ts.child_frame_id;
      root["translation"]["x"] = ts.transform.translation.x;
      root["translation"]["y"] = ts.transform.translation.y;
      root["translation"]["z"] = ts.transform.translation.z;
      root["rotation"]["x"] = ts.transform.rotation.x;
      root["rotation"]["y"] = ts.transform.rotation.y;
      root["rotation"]["z"] = ts.transform.rotation.z;
      root["rotation"]["w"] = ts.transform.rotation.w;

      const std::string tmp = save_path_ + ".tmp";
      {
        std::ofstream out(tmp, std::ios::trunc);
        if (!out.good()) {
          RCLCPP_ERROR(this->get_logger(), "Cannot open temp file for writing: %s", tmp.c_str());
          return;
        }
        out << root;
        out.flush();
        if (!out.good()) {
          RCLCPP_ERROR(this->get_logger(), "Write failed for %s", tmp.c_str());
          return;
        }
      }
      std::error_code ec;
      std::filesystem::rename(tmp, save_path_, ec);
      if (ec) {
        RCLCPP_ERROR(this->get_logger(), "Atomic rename failed %s -> %s: %s", tmp.c_str(), save_path_.c_str(), ec.message().c_str());
        return;
      }
    } catch (const std::exception &e) {
      RCLCPP_ERROR(this->get_logger(), "Persist failed: %s", e.what());
    }
  }
  bool loadSaved() {
    if (save_path_.empty()) return false;
    try {
      std::ifstream f(save_path_);
      if (!f.good()) return false;
      YAML::Node root = YAML::Load(f);
      auto parent = root["parent_frame"];
      auto child  = root["child_frame"];
      auto t      = root["translation"];
      auto r      = root["rotation"];
      if (!parent || !child || !t || !r || !t["x"] || !t["y"] || !t["z"] || !r["x"] || !r["y"] || !r["z"] || !r["w"]) {
        RCLCPP_ERROR(this->get_logger(), "Saved TF YAML missing required fields: %s", save_path_.c_str());
        return false;
      }
      geometry_msgs::msg::TransformStamped ts;
      ts.header.frame_id = parent.as<std::string>();
      ts.child_frame_id  = child.as<std::string>();
      ts.header.stamp = this->get_clock()->now();
      ts.transform.translation.x = t["x"].as<double>();
      ts.transform.translation.y = t["y"].as<double>();
      ts.transform.translation.z = t["z"].as<double>();
      ts.transform.rotation.x = r["x"].as<double>();
      ts.transform.rotation.y = r["y"].as<double>();
      ts.transform.rotation.z = r["z"].as<double>();
      ts.transform.rotation.w = r["w"].as<double>();
      if (ts.header.frame_id.empty() || ts.child_frame_id.empty() || ts.header.frame_id == ts.child_frame_id) {
        RCLCPP_ERROR(this->get_logger(), "Invalid saved TF frames: parent='%s' child='%s'", ts.header.frame_id.c_str(), ts.child_frame_id.c_str());
        return false;
      }
      static_broadcaster_->sendTransform(ts);
      saved_pub_->publish(ts);
      RCLCPP_INFO(this->get_logger(), "Loaded saved TF %s -> %s from %s", ts.header.frame_id.c_str(), ts.child_frame_id.c_str(), save_path_.c_str());
      return true;
    } catch (const std::exception &e) {
      RCLCPP_ERROR(this->get_logger(), "Failed to load saved TF from %s: %s", save_path_.c_str(), e.what());
      return false;
    }
  }
  std::string target_frame_;
  std::string child_frame_;
  std::string topic_filters_;
  std::string save_path_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_broadcaster_;
  rclcpp::Subscription<geometry_msgs::msg::TransformStamped>::SharedPtr preview_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TransformStamped>::SharedPtr saved_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_srv_;
  geometry_msgs::msg::TransformStamped last_preview_;
  bool has_preview_{false};
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TfControlNode>());
  rclcpp::shutdown();
  return 0;
}

