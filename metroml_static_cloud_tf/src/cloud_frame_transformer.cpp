#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <string>
#include <memory>
#include <algorithm>
#include <vector>

namespace metroml_static_cloud_tf {
class CloudFrameTransformer : public rclcpp::Node {
public:
  explicit CloudFrameTransformer(const rclcpp::NodeOptions & options) : rclcpp::Node("cloud_frame_transformer", options) {
    // Topics / frames
    target_frame_ = this->declare_parameter<std::string>("target_frame", "map");
    input_topic_  = this->declare_parameter<std::string>("input_topic", "/lidar_points");
    output_topic_ = this->declare_parameter<std::string>("output_topic", "/tf_points");
    raw_output_topic_ = this->declare_parameter<std::string>("raw_output_topic", "/metroml/tf_cloud_raw");

    // Modes and policies
    output_frame_mode_ = this->declare_parameter<std::string>("output_frame_mode", "sensor"); // sensor|fixed|dual
    tf_timeout_sec_ = this->declare_parameter<double>("tf_timeout_sec", 0.2);
    strict_realtime_ = this->declare_parameter<bool>("strict.realtime", true);
    stop_on_first_failure_ = this->declare_parameter<bool>("strict.stop_on_first_failure", false);
    tf_time_policy_ = this->declare_parameter<std::string>("tf_time_policy", "slop"); // stamp|latest|slop

    // Z gate params
    gate_enabled_ = this->declare_parameter<bool>("gate.enabled", false);
    gate_expected_frame_ = this->declare_parameter<std::string>("gate.expected_frame", "sensor"); // sensor|world
    sensor_height_ = this->declare_parameter<double>("gate.sensor_height", 1.723);
    const double default_center = 0.0;
    z_center_ = this->declare_parameter<double>("gate.z_band_center", default_center);
    z_halfwidth_ = this->declare_parameter<double>("gate.z_band_halfwidth", 200.0);
    required_fraction_ = this->declare_parameter<double>("gate.required_fraction", 0.12);
    sample_stride_ = std::max<int>(1, this->declare_parameter<int>("gate.sample_stride", 4));

    // QoS configuration
    input_qos_reliability_ = this->declare_parameter<std::string>("input_qos_reliability", "reliable");
    output_qos_reliability_ = this->declare_parameter<std::string>("output_qos_reliability", "reliable");
    output_qos_durability_ = this->declare_parameter<std::string>("output_qos_durability", "volatile");
    output_qos_history_ = this->declare_parameter<std::string>("output_qos_history", "keep_last");
    output_qos_depth_ = this->declare_parameter<int>("output_qos_depth", 5);

    tf_buffer_   = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

    auto sub_qos = rclcpp::SensorDataQoS();
    if (input_qos_reliability_ == "reliable") sub_qos.reliable(); else sub_qos.best_effort();
    rclcpp::QoS pub_qos = output_qos_history_ == "keep_all" ? rclcpp::QoS(rclcpp::KeepAll()) : rclcpp::QoS(rclcpp::KeepLast(output_qos_depth_));
    if (output_qos_reliability_ == "reliable") pub_qos.reliable(); else pub_qos.best_effort();
    if (output_qos_durability_ == "transient_local") pub_qos.transient_local(); else pub_qos.durability_volatile();

    pub_transformed_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(output_topic_, pub_qos);
    pub_raw_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(raw_output_topic_, pub_qos);

    sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic_, sub_qos, std::bind(&CloudFrameTransformer::onCloud, this, std::placeholders::_1));

    // Adaptive gate defaults
    current_halfwidth_ = z_halfwidth_;
    gate_auto_relax_ = this->declare_parameter<bool>("gate.auto_relax", true);
    gate_max_relax_factor_ = this->declare_parameter<double>("gate.max_relax_factor", 3.0);
    gate_fail_open_after_n_ = this->declare_parameter<int>("gate.fail_open_after_n", 10);
    gate_hysteresis_ = this->declare_parameter<int>("gate.hysteresis", 5);

    // Optional internal static TF broadcaster
    const bool publish_static_tf = this->declare_parameter<bool>("static_tf.enable", false);
    const auto parent = this->declare_parameter<std::string>("static_tf.parent_frame", "map");
    const auto child  = this->declare_parameter<std::string>("static_tf.child_frame", "sensor");
    const auto xyz    = this->declare_parameter<std::vector<double>>("static_tf.translation", {0.0,0.0,0.0});
    const auto qxyzw  = this->declare_parameter<std::vector<double>>("static_tf.rotation_xyzw", {0.0,0.0,0.0,1.0});
    if (publish_static_tf) {
      static_broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(shared_from_this());
      geometry_msgs::msg::TransformStamped st;
      st.header.stamp = this->now();
      st.header.frame_id = parent;
      st.child_frame_id = child;
      if (xyz.size() >= 3) {
        st.transform.translation.x = xyz[0];
        st.transform.translation.y = xyz[1];
        st.transform.translation.z = xyz[2];
      }
      if (qxyzw.size() >= 4) {
        st.transform.rotation.x = qxyzw[0];
        st.transform.rotation.y = qxyzw[1];
        st.transform.rotation.z = qxyzw[2];
        st.transform.rotation.w = qxyzw[3];
      } else {
        st.transform.rotation.w = 1.0; // identity fallback
      }
      static_broadcaster_->sendTransform(st);
    }

    // Reset service
    reset_srv_ = this->create_service<std_srvs::srv::Trigger>(
      "reset",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
             std::shared_ptr<std_srvs::srv::Trigger::Response> res){
        failed_ = false;
        consec_gate_fail_ = 0;
        consec_gate_pass_ = 0;
        current_halfwidth_ = z_halfwidth_;
        res->success = true;
        res->message = "CloudFrameTransformer reset.";
      }
    );

    // Dynamic params callback
    param_cb_ = this->add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> &params){
        rcl_interfaces::msg::SetParametersResult result; 
        result.successful = true; 
        result.reason = "ok";
        for (const auto &p : params) {
          const auto &n = p.get_name();
          if (n == "tf_time_policy") tf_time_policy_ = p.as_string();
          else if (n == "gate.enabled") gate_enabled_ = p.as_bool();
          else if (n == "gate.z_band_center") z_center_ = p.as_double();
          else if (n == "gate.z_band_halfwidth") { z_halfwidth_ = p.as_double(); current_halfwidth_ = z_halfwidth_; }
          else if (n == "gate.required_fraction") required_fraction_ = p.as_double();
          else if (n == "gate.sample_stride") sample_stride_ = p.as_int();
          else if (n == "gate.auto_relax") gate_auto_relax_ = p.as_bool();
          else if (n == "gate.max_relax_factor") gate_max_relax_factor_ = p.as_double();
          else if (n == "gate.fail_open_after_n") gate_fail_open_after_n_ = p.as_int();
          else if (n == "gate.hysteresis") gate_hysteresis_ = p.as_int();
          else if (n == "strict.realtime") strict_realtime_ = p.as_bool();
          else if (n == "strict.stop_on_first_failure") { stop_on_first_failure_ = p.as_bool(); if (!stop_on_first_failure_) failed_ = false; }
          else if (n == "target_frame") target_frame_ = p.as_string();
          else if (n == "output_frame_mode") output_frame_mode_ = p.as_string();
        }
        return result;
      }
    );

    RCLCPP_INFO(this->get_logger(),
      "cloud_frame_transformer: mode=%s target=%s strict=%s tf_timeout=%.3fs tf_policy=%s gate=%s center=%.3f half=%.3f frac>=%.3f stride=%d",
      output_frame_mode_.c_str(), target_frame_.c_str(), strict_realtime_ ? "true" : "false",
      tf_timeout_sec_, tf_time_policy_.c_str(), gate_enabled_ ? "on" : "off", z_center_, z_halfwidth_, required_fraction_, sample_stride_);
  }

private:
  enum class Mode { SENSOR, FIXED, DUAL };

  Mode mode() const {
    if (output_frame_mode_ == "fixed") return Mode::FIXED;
    if (output_frame_mode_ == "dual")  return Mode::DUAL;
    return Mode::SENSOR;
  }

  bool zGatePassOnCloud(const sensor_msgs::msg::PointCloud2 & cloud,
                        double center, double halfwidth, double req_frac, int stride) const {
    if (!gate_enabled_) return true;
    try {
      sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
      const size_t n = static_cast<size_t>(cloud.width) * static_cast<size_t>(cloud.height);
      const float lo = static_cast<float>(center - halfwidth);
      const float hi = static_cast<float>(center + halfwidth);
      size_t considered = 0, in_band = 0;
      for (size_t i = 0; i < n; ++i, ++x, ++y, ++z) {
        if ((i % static_cast<size_t>(stride)) != 0) continue;
        ++considered;
        const float zi = *z;
        if (zi >= lo && zi <= hi) ++in_band;
      }
      if (considered == 0) return false; // no samples → fail safe
      const double frac = static_cast<double>(in_band) / static_cast<double>(considered);
      return frac >= req_frac;
    } catch (const std::runtime_error &e) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                           "Z gate iterator error: %s", e.what());
      return false;
    }
  }

  void onCloud(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
    if (stop_on_first_failure_ && failed_) return;

    const std::string src_frame = msg->header.frame_id;
    const auto m = mode();

    if (m == Mode::SENSOR) {
      // Optional Z gate in sensor frame
      bool gate_ok_sensor = zGatePassOnCloud(*msg, z_center_, current_halfwidth_, required_fraction_, sample_stride_);
      if (!gate_ok_sensor) {
        // update auto-relaxation state and consider fail-open
        consec_gate_fail_++; consec_gate_pass_ = 0;
        if (gate_auto_relax_) {
          const double max_half = z_halfwidth_ * gate_max_relax_factor_;
          current_halfwidth_ = std::min(max_half, std::max(current_halfwidth_, z_halfwidth_) * 1.25);
        }
        if (gate_fail_open_after_n_ > 0 && consec_gate_fail_ >= gate_fail_open_after_n_) {
          RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                               "Z gate failed %d times in sensor mode; fail-open engaged (publishing anyway).", consec_gate_fail_);
          gate_ok_sensor = true;
        } else {
          RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                               "Z gate failed in sensor mode (center=%.2f half=%.2f cur_half=%.2f)", z_center_, z_halfwidth_, current_halfwidth_);
        }
      } else {
        consec_gate_pass_++; consec_gate_fail_ = 0;
        if (gate_auto_relax_ && consec_gate_pass_ >= gate_hysteresis_) current_halfwidth_ = z_halfwidth_;
      }
      if (!gate_ok_sensor) {
        failed_ = stop_on_first_failure_ || failed_;
        return;
      }
      // Publish unchanged in source frame
      pub_transformed_->publish(*msg);
      return;
    }

    // For FIXED or DUAL: optionally publish raw first (subject to Z gate)
    if (m == Mode::DUAL) {
      if (zGatePassOnCloud(*msg, z_center_, current_halfwidth_, required_fraction_, sample_stride_)) {
        pub_raw_->publish(*msg);
      } else {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                             "Raw Z gate failed in dual mode; raw not published.");
      }
    }

    // Need TF based on policy for transformed output
    const rclcpp::Time stamp = msg->header.stamp;
    const auto timeout = rclcpp::Duration::from_seconds(tf_timeout_sec_);

    geometry_msgs::msg::TransformStamped ts;
    bool have_ts = false;
    const rclcpp::Time time0(0, 0, this->get_clock()->get_clock_type());
    try {
      if (tf_time_policy_ == "latest") {
        if (tf_buffer_->canTransform(target_frame_, src_frame, time0, timeout)) {
          ts = tf_buffer_->lookupTransform(target_frame_, src_frame, time0);
          have_ts = true;
        }
      } else if (tf_time_policy_ == "stamp") {
        if (tf_buffer_->canTransform(target_frame_, src_frame, stamp, timeout)) {
          ts = tf_buffer_->lookupTransform(target_frame_, src_frame, stamp);
          have_ts = true;
        }
      } else { // slop
        if (tf_buffer_->canTransform(target_frame_, src_frame, stamp, timeout)) {
          ts = tf_buffer_->lookupTransform(target_frame_, src_frame, stamp);
          have_ts = true;
        } else if (tf_buffer_->canTransform(target_frame_, src_frame, time0, timeout)) {
          ts = tf_buffer_->lookupTransform(target_frame_, src_frame, time0);
          have_ts = true;
          RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
            "TF at stamp unavailable; fell back to latest (time 0)");
        }
      }
    } catch (const tf2::TransformException &ex) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                           "TF exception: %s", ex.what());
      have_ts = false;
    }

    if (!have_ts) {
      if (strict_realtime_) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                             "Dropping frame: TF %s->%s not available",
                             src_frame.c_str(), target_frame_.c_str());
        failed_ = stop_on_first_failure_ || failed_;
      }
      return; // In dual mode, raw may have been published above
    }

    const Eigen::Matrix4f T = tf2::transformToEigen(ts.transform).matrix().cast<float>();

    // Prepare output cloud with transformed XYZ and updated header
    sensor_msgs::msg::PointCloud2 out(*msg);
    out.header.frame_id = target_frame_;

    // Transform points and compute Z gate on-the-fly for efficiency
    size_t considered = 0, in_band = 0;
    const float lo = static_cast<float>(z_center_ - static_cast<double>(current_halfwidth_));
    const float hi = static_cast<float>(z_center_ + static_cast<double>(current_halfwidth_));

    try {
      sensor_msgs::PointCloud2ConstIterator<float> xin(*msg, "x"), yin(*msg, "y"), zin(*msg, "z");
      sensor_msgs::PointCloud2Iterator<float> xout(out, "x"), yout(out, "y"), zout(out, "z");
      const size_t n = static_cast<size_t>(msg->width) * static_cast<size_t>(msg->height);
      for (size_t i = 0; i < n; ++i, ++xin, ++yin, ++zin, ++xout, ++yout, ++zout) {
        const Eigen::Vector4f p(*xin, *yin, *zin, 1.0f);
        const Eigen::Vector4f q = T * p;
        *xout = q.x(); *yout = q.y(); *zout = q.z();
        if (gate_enabled_ && (i % static_cast<size_t>(sample_stride_) == 0)) {
          ++considered; const float zq = q.z(); if (zq >= lo && zq <= hi) ++in_band;
        }
      }
    } catch (const std::runtime_error &e) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                           "Iterator error during transform: %s", e.what());
      failed_ = stop_on_first_failure_ || failed_;
      return;
    }

    if (gate_enabled_) {
      bool enough = (considered > 0) && (static_cast<double>(in_band) / static_cast<double>(considered) >= required_fraction_);
      if (!enough) {
        consec_gate_fail_++; consec_gate_pass_ = 0;
        if (gate_auto_relax_) {
          const double max_half = z_halfwidth_ * gate_max_relax_factor_;
          current_halfwidth_ = std::min(max_half, std::max(current_halfwidth_, z_halfwidth_) * 1.25);
        }
        if (gate_fail_open_after_n_ > 0 && consec_gate_fail_ >= gate_fail_open_after_n_) {
          RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                               "Z gate failed %d times; fail-open engaged (publishing anyway).", consec_gate_fail_);
        } else {
          RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                               "Dropping frame: Z gate failed in fixed/dual (frac=%.3f < %.3f, center=%.2f half=%.2f cur_half=%.2f)",
                               (considered==0?0.0:static_cast<double>(in_band)/static_cast<double>(considered)),
                               required_fraction_, z_center_, z_halfwidth_, current_halfwidth_);
          failed_ = stop_on_first_failure_ || failed_;
          return;
        }
      } else {
        consec_gate_pass_++; consec_gate_fail_ = 0;
        if (gate_auto_relax_ && consec_gate_pass_ >= gate_hysteresis_) current_halfwidth_ = z_halfwidth_;
      }
    }

    // Publish transformed (for fixed and dual)
    pub_transformed_->publish(std::move(out));
  }

  // Parameters / config
  std::string target_frame_, input_topic_, output_topic_, raw_output_topic_;
  std::string output_frame_mode_;
  double tf_timeout_sec_{};
  bool strict_realtime_{};
  bool stop_on_first_failure_{};
  std::string tf_time_policy_{}; // stamp|latest|slop

  // Gate
  bool gate_enabled_{};
  std::string gate_expected_frame_;
  double sensor_height_{};
  double z_center_{};
  double z_halfwidth_{};
  double required_fraction_{};
  int sample_stride_{};

  // Adaptive gate state
  int consec_gate_fail_{0};
  int consec_gate_pass_{0};
  double current_halfwidth_{};
  bool gate_auto_relax_{true};
  double gate_max_relax_factor_{3.0};
  int gate_fail_open_after_n_{10};
  int gate_hysteresis_{5};

  // Runtime state
  bool failed_{false};

  // QoS
  std::string input_qos_reliability_;
  std::string output_qos_reliability_;
  std::string output_qos_durability_;
  std::string output_qos_history_;
  int output_qos_depth_{};

  // TF and ROS plumbing
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_broadcaster_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_transformed_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_raw_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  // Reset service and param callback
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
};
}  // namespace metroml_static_cloud_tf
RCLCPP_COMPONENTS_REGISTER_NODE(metroml_static_cloud_tf::CloudFrameTransformer)
