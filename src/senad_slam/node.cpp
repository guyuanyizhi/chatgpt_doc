#include "engine.hpp"
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
using namespace senad;
using Laser = sensor_msgs::msg::LaserScan;
using IMU = sensor_msgs::msg::Imu;
using Odom = nav_msgs::msg::Odometry;
using Initial = geometry_msgs::msg::PoseWithCovarianceStamped;
using Text = std_msgs::msg::String;
using Map = nav_msgs::msg::OccupancyGrid;
using Trigger = std_srvs::srv::Trigger;
using Switch = std_srvs::srv::SetBool;
struct MotionSample {
  double time, v, w;
};
struct Node : rclcpp::Node {
  std::unique_ptr<Engine> e;
  tf2_ros::TransformBroadcaster tf;
  rclcpp::Publisher<Map>::SharedPtr map, conflicts;
  rclcpp::Publisher<Odom>::SharedPtr odom;
  rclcpp::Publisher<Text>::SharedPtr status;
  rclcpp::Subscription<Laser>::SharedPtr scan;
  rclcpp::Subscription<IMU>::SharedPtr imu;
  rclcpp::Subscription<Odom>::SharedPtr wheel;
  rclcpp::Subscription<Initial>::SharedPtr seed;
  rclcpp::Service<Trigger>::SharedPtr global, save;
  rclcpp::Service<Switch>::SharedPtr hard;
  rclcpp::TimerBase::SharedPtr watchdog;
  std::deque<MotionSample> wheels, gyros;
  double last_map = -1, cpu_ms = 0;
  static void append(std::deque<MotionSample> &buf, MotionSample sample) {
    if (!buf.empty() && sample.time <= buf.back().time)
      return;
    buf.push_back(sample);
    if (buf.size() > 512)
      buf.pop_front();
  }
  static MotionSample lookup(const std::deque<MotionSample> &buf, double stamp,
                             double window, double max_age) {
    MotionSample result{-1, 0, 0};
    int n = 0;
    for (auto it = buf.rbegin(); it != buf.rend(); ++it) {
      if (it->time > stamp)
        continue;
      if (stamp - it->time > max_age || (n && it->time < stamp - window))
        break;
      if (!n)
        result.time = it->time;
      result.v += it->v;
      result.w += it->w;
      ++n;
    }
    if (n) {
      result.v /= n;
      result.w /= n;
    }
    return result;
  }
  bool manual = false, started = false;
  std::string path, frame;
  Node() : rclcpp::Node("senad_slam"), tf(*this) {
    auto ref = declare_parameter<std::string>("map_yaml", "");
    auto session = declare_parameter<std::string>("resume_dir", "");
    if (!session.empty() && !ref.empty())
      throw std::runtime_error("choose map_yaml or resume_dir");
    path = declare_parameter<std::string>("save_root", "/tmp");
    frame = declare_parameter<std::string>("laser_frame", "laser");
    e = std::make_unique<Engine>(Pose{
        {declare_parameter("laser_x", 0.), declare_parameter("laser_y", 0.)},
        declare_parameter("laser_yaw", 0.)});
    e->adaptive_search = declare_parameter("adaptive_search", false);
    e->joint_refine = declare_parameter("joint_refine", false);
    map = create_publisher<Map>("map", rclcpp::QoS(1).transient_local());
    odom = create_publisher<Odom>("senad/odom", 10);
    status = create_publisher<Text>("senad/status", 10);
    if (!ref.empty()) {
      e->atlas = std::make_shared<Atlas>(Grid::load(ref));
      if (!e->atlas->grid.quality.empty())
        conflicts = create_publisher<Map>("senad/map_conflicts",
                                          rclcpp::QoS(1).transient_local());
      publish(e->atlas->grid);
    } else {
      if (!session.empty()) {
        e->resume(session);
        publish(e->graph.render());
      }
      started = true;
    }
    auto qos = rclcpp::SensorDataQoS();
    wheel = create_subscription<Odom>(
        "wheel_odom", qos, [this](Odom::ConstSharedPtr m) {
          auto &u = m->twist.twist;
          double t = rclcpp::Time(m->header.stamp).seconds();
          if (std::abs(u.linear.x) < 6 && std::abs(u.angular.z) < 5) {
            append(wheels, {t, u.linear.x, u.angular.z});
          }
        });
    imu = create_subscription<IMU>("imu", qos, [this](IMU::ConstSharedPtr m) {
      double t = rclcpp::Time(m->header.stamp).seconds();
      if (m->angular_velocity_covariance[0] != -1 &&
          std::abs(m->angular_velocity.z) < 5) {
        append(gyros, {t, 0, m->angular_velocity.z});
      }
    });
    seed = create_subscription<Initial>(
        "initialpose", 10, [this](Initial::ConstSharedPtr msg) {
          if (!e->atlas || msg->header.frame_id != "map")
            return;
          auto &p = msg->pose.pose;
          auto &q = p.orientation;
          Pose click{{p.position.x, p.position.y},
                     wrap(2 * std::atan2(q.z, q.w))};
          if (!click.t.allFinite() || !std::isfinite(click.a) ||
              std::hypot(q.z, q.w) < .99)
            return;
          e->reset(click, manual ? Mode::Hard : Mode::Soft);
          started = true;
          send(e->offset, "map", "odom", now());
          report(e->state);
        });
    hard = create_service<Switch>(
        "senad/hard_next", [this](Switch::Request::SharedPtr req,
                                  Switch::Response::SharedPtr res) {
          manual = req->data;
          res->success = bool(e->atlas);
          res->message = "applies to subsequent clicks";
        });
    global = create_service<Trigger>(
        "senad/global",
        [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res) {
          if (e->atlas) {
            e->reset(e->pose(), Mode::Global);
            started = res->success = true;
          }
        });
    save = create_service<Trigger>(
        "senad/save",
        [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res) {
          try {
            if (e->resuming)
              throw std::runtime_error("resume still unverified");
            if (e->atlas)
              throw std::runtime_error("localization is read-only");
            auto out =
                fs::path(path) / ("map-" + std::to_string(now().nanoseconds()));
            e->graph.save(out);
            publish(e->graph.render());
            res->message = out.string();
            res->success = true;
          } catch (const std::exception &ex) {
            res->message = ex.what();
          }
        });
    scan = create_subscription<Laser>(
        "scan", rclcpp::SensorDataQoS().keep_last(2),
        [this](Laser::ConstSharedPtr m) { handle(*m); });
    watchdog = create_wall_timer(std::chrono::milliseconds(250), [this] {
      if (!started)
        report("WAITING_FOR_POSE");
      else if (e->last < 0 || now().seconds() - e->last > .5)
        report("STALE");
    });
  }
  void publish(const Grid &grid) {
    Map m;
    m.header.frame_id = "map";
    m.header.stamp = now();
    m.info.resolution = grid.r;
    m.info.width = grid.w;
    m.info.height = grid.h;
    m.info.origin.orientation.w = 1;
    m.info.origin.position.x = grid.origin.x();
    m.info.origin.position.y = grid.origin.y();
    for (auto c : grid.cells)
      m.data.push_back(c >= 3 ? 100 : c < 0 ? 0 : -1);
    map->publish(m);
    if (conflicts && !grid.quality.empty()) {
      m.data.clear();
      for (auto v : grid.quality)
        m.data.push_back(v == 0 ? 100 : v == 254 ? 0 : -1);
      conflicts->publish(m);
    }
  }
  geometry_msgs::msg::Transform send(Pose p, std::string parent,
                                     std::string child, rclcpp::Time t) {
    geometry_msgs::msg::TransformStamped m;
    m.header.frame_id = parent;
    m.header.stamp = t;
    m.child_frame_id = child;
    m.transform.translation.x = p.t.x();
    m.transform.translation.y = p.t.y();
    m.transform.rotation.z = std::sin(p.a * .5);
    m.transform.rotation.w = std::cos(p.a * .5);
    tf.sendTransform(m);
    return m.transform;
  }
  void report(std::string state, const Scan *scan = nullptr) {
    Text m;
    std::ostringstream out;
    Grid::Evidence evidence;
    bool available =
        scan && conflicts && e->mode != Mode::Hard && !scan->empty();
    if (available)
      evidence = e->atlas->grid.inspect(e->pose(), *scan);
    out << "{\"overlap_cells\":" << (available ? evidence.overlap : -1)
        << ",\"conflict_cells\":" << (available ? evidence.conflicts : -1)
        << ",\"state\":\"" << state << "\",\"global_score\":" << e->score
        << ",\"raw_global_score\":" << e->raw_score
        << ",\"map_support\":" << e->support << ",\"candidate_weight\":"
        << (e->hypotheses.tracks.empty()
                ? -1.
                : e->hypotheses.tracks.front().probability)
        << ",\"graph_backend\":\"" << Graph::backend << "\""
        << ",\"rejected_constraints\":" << e->graph.rejected
        << ",\"max_edge_ratio\":" << e->graph.last_max_ratio
        << ",\"scan_motion_used\":" << e->local.used_scan_motion
        << ",\"resume_hits\":" << e->resume_hits
        << ",\"local_score\":" << e->local.filter.local_score
        << ",\"blocked\":" << e->blocked << ",\"gap\":" << e->hypotheses.gap
        << ",\"soft_radius_m\":" << e->hypotheses.radius()
        << ",\"joint_applied\":" << e->hypotheses.refined
        << ",\"tracks\":" << e->hypotheses.tracks.size()
        << ",\"changed\":" << e->changes.ratio
        << ",\"weak\":" << e->local.filter.weak
        << ",\"slip\":" << e->local.filter.slip << ",\"frontend_ms\":" << cpu_ms
        << "}";
    m.data = out.str();
    status->publish(m);
  }
  void handle(const Laser &m) {
    if (!started || m.header.frame_id != frame || m.ranges.empty() ||
        !std::isfinite(m.angle_min) || !std::isfinite(m.angle_increment) ||
        !(m.time_increment >= 0 && m.time_increment * m.ranges.size() < .5) ||
        !(m.range_max > m.range_min && m.range_min >= 0))
      return;
    double t = rclcpp::Time(m.header.stamp).seconds() +
               m.time_increment * (m.ranges.size() - 1);
    auto start = std::chrono::steady_clock::now();
    const double window = e->last < 0 ? .1 : std::clamp(t - e->last, 0., .2);
    auto wheel_sample = lookup(wheels, t, window, .25),
         imu_sample = lookup(gyros, t, window, .2);
    double v = wheel_sample.v, w = wheel_sample.w, g = imu_sample.w;
    bool wheel_ok = wheel_sample.time >= 0, gyro_ok = imu_sample.time >= 0;
    double wz = wheel_ok ? w : 0;
    auto s = deskew(m.ranges, m.angle_min, m.angle_increment, m.time_increment,
                    m.range_min, std::min<double>(m.range_max, 20.), e->sensor,
                    wheel_ok ? v : 0, gyro_ok ? g : wz);
    if (std::abs(t - now().seconds()) > .5) {
      report("STALE");
      return;
    }
    if (!e->process(t, s, wheel_ok ? std::optional<double>(v) : std::nullopt,
                    gyro_ok ? std::optional<double>(g) : std::nullopt, wz))
      return;
    if (e->resuming) {
      report(e->state);
      return;
    }
    rclcpp::Time stamp(int64_t(t * 1e9), RCL_ROS_TIME);
    auto &f = e->local.filter;
    send(e->offset, "map", "odom", stamp);
    auto tr = send(f.pose, "odom", "base_link", stamp);
    Odom o;
    o.header.frame_id = "odom";
    o.header.stamp = stamp;
    o.child_frame_id = "base_link";
    o.pose.pose.position.x = tr.translation.x;
    o.pose.pose.position.y = tr.translation.y;
    o.pose.pose.orientation = tr.rotation;
    o.twist.twist.linear.x = f.speed;
    o.twist.twist.angular.z = f.omega;
    int idx[] = {0, 1, 5};
    for (int i = 0; i < 3; i++)
      for (int j = 0; j < 3; j++)
        o.pose.covariance[6 * idx[i] + idx[j]] = f.P(i, j);
    odom->publish(o);
    cpu_ms = std::chrono::duration<double, std::milli>(
                 std::chrono::steady_clock::now() - start)
                 .count();
    e->busy = cpu_ms > 25;
    report(e->state, &s);
    if (!e->atlas && !e->graph.nodes.empty() &&
        t - last_map > (e->busy ? 5 : 2)) {
      publish(e->graph.render());
      last_map = t;
    }
  }
};
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Node>());
  rclcpp::shutdown();
}
