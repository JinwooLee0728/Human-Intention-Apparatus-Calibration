// recorder_node.cpp
//
// Recording sessions. One keypress starts one; the next stops it.
//
// While a session is running, every merged reading is appended to a YAML
// file named for the moment recording began, so no two sessions can
// collide:
//
//     calib_20260731_101532.yaml
//
// WHY MERGED ROWS RATHER THAN RAW SAMPLES
// The two boards free-run at about 10 Hz on their own crystals and never
// line up. Writing each board's samples separately would leave the
// calibration script to interleave them. Instead the recorder holds the
// most recent sample from each board and emits one row per tick, with
// each board's age recorded - so a row that reuses a stale value says so
// rather than pretending to be simultaneous.
//
// The merged row is also published on "merged" while recording, which is
// the "start publishing" half of the same keypress.
//
// The file is flushed after every row, so an unplugged cable or a crash
// costs at most the row in progress.
//
// GROUND TRUTH WRENCH
// Board B carries the calibration module: two load cells and two
// encoders whose geometry gives the wrench acting on the apparatus. The
// wrench is computed every tick, published as a WrenchStamped, and
// written into each recorded row. See the constants directly below -
// they are the only numbers you should need to touch.

#include <chrono>
#include <cstdlib>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <sys/stat.h>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "geometry_msgs/msg/wrench_stamped.hpp"
#include "load_cell_bridge/msg/sensor_sample.hpp"

using namespace std::chrono_literals;
using SensorSample  = load_cell_bridge::msg::SensorSample;
using WrenchStamped = geometry_msgs::msg::WrenchStamped;

// ============================================================
//  GROUND TRUTH GEOMETRY  -  edit here
// ============================================================
//
// Channel mapping on the calibration module (board B):
//
//     F1      load cell 1   (HX711 on D2/D3)
//     F2      load cell 2   (HX711 on D4/D5)
//     theta1  encoder 1     (CSN on D6)
//     theta2  encoder 2     (CSN on D7)
//
// Wrench, with angles converted from degrees to radians first:
//
// The cells read compression as positive, so the wrench is the negative
// of the tension-positive form:
//
//     Fx  =  F1*cos(theta1) + F2*cos(theta2)
//     Fy  = -F1*sin(theta1) - F2*sin(theta2)
//     tau = -r*F1*cos(theta1) + r*F2*cos(theta2)
//
// The opposite signs in tau are what make it independent of Fx: the two
// cells act on opposite sides of the pivot, so equal pulls cancel in
// torque while adding in force.

// Moment arm in metres, set by the hardware dimensions.
constexpr double DEFAULT_MOMENT_ARM_M = 0.108;

// The load cells report kilograms, so a force in newtons needs g. Set
// this to 1.0 to keep the wrench in kgf and kgf*m instead.
constexpr double DEFAULT_FORCE_SCALE_N_PER_KG = 9.80665;

// Which board carries the calibration module.
constexpr const char * DEFAULT_WRENCH_BOARD = "board_b";
// ============================================================

namespace
{
std::string isoNow()
{
  const auto t = std::time(nullptr);
  char buf[64];
  std::strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%S%z", std::localtime(&t));
  return std::string(buf);
}

std::string fileStamp()
{
  const auto t = std::time(nullptr);
  char buf[32];
  std::strftime(buf, sizeof(buf), "%Y%m%d_%H%M%S", std::localtime(&t));
  return std::string(buf);
}

// ".nan" is YAML's own spelling and PyYAML reads it back as float('nan').
std::string num(double v, int prec = 6)
{
  if (std::isnan(v)) { return ".nan"; }
  if (std::isinf(v)) { return v > 0 ? ".inf" : "-.inf"; }
  std::ostringstream os;
  os << std::fixed << std::setprecision(prec) << v;
  return os.str();
}

std::string vecToYaml(const std::vector<float> & v)
{
  std::ostringstream os;
  os << "[";
  for (size_t i = 0; i < v.size(); ++i) {
    if (i) { os << ", "; }
    os << num(v[i]);
  }
  os << "]";
  return os.str();
}

// A leading "~" only means home when a shell expands it. Passed as a
// launch argument it arrives here literally, and mkdir would cheerfully
// create a directory actually called "~". Expand it ourselves.
std::string expandHome(const std::string & path)
{
  if (path.empty() || path[0] != '~') { return path; }
  const char * home = std::getenv("HOME");
  if (!home) { return path; }
  if (path.size() == 1) { return std::string(home); }
  if (path[1] == '/') { return std::string(home) + path.substr(1); }
  return path;                       // ~user form, not worth handling
}

std::string quote(const std::string & s)
{
  std::string out = "\"";
  for (char c : s) {
    if (c == '"' || c == '\\') { out += '\\'; }
    out += c;
  }
  return out + "\"";
}
}  // namespace

class RecorderNode : public rclcpp::Node
{
public:
  RecorderNode()
  : Node("recorder_node")
  {
    boards_     = declare_parameter<std::vector<std::string>>(
                    "boards", std::vector<std::string>{"board_a", "board_b"});
    output_dir_ = declare_parameter<std::string>("output_dir", ".");
    prefix_     = declare_parameter<std::string>("file_prefix", "calib");
    rate_hz_    = declare_parameter<double>("record_rate_hz", 10.0);
    stale_ms_   = declare_parameter<int>("stale_after_ms", 1000);
    note_       = declare_parameter<std::string>("session_note", "");

    // Overridable at launch, but the defaults above are the ones to edit
    // if the hardware changes - a launch argument is easy to forget.
    moment_arm_   = declare_parameter<double>("moment_arm_m", DEFAULT_MOMENT_ARM_M);
    force_scale_  = declare_parameter<double>("force_scale_n_per_kg",
                                              DEFAULT_FORCE_SCALE_N_PER_KG);
    wrench_board_ = declare_parameter<std::string>("wrench_board",
                                                   DEFAULT_WRENCH_BOARD);

    RCLCPP_INFO(get_logger(),
                "ground truth from %s: r = %.6f m, force scale = %.5f N/kg",
                wrench_board_.c_str(), moment_arm_, force_scale_);

    for (const auto & ns : boards_) {
      // Absolute name. This node lives in the "recorder" namespace, so a
      // relative "board_a/sample" would resolve to
      // "/recorder/board_a/sample" and silently match nothing - which
      // yields header-only files and no wrench, with no error anywhere.
      const std::string topic = "/" + ns + "/sample";
      subs_.push_back(create_subscription<SensorSample>(
        topic, 20,
        [this, ns](SensorSample::SharedPtr msg) { latest_[ns] = msg; }));
      RCLCPP_INFO(get_logger(), "subscribing to %s", topic.c_str());
    }

    merged_pub_ = create_publisher<SensorSample>("merged", 20);
    wrench_pub_ = create_publisher<WrenchStamped>("ground_truth_wrench", 20);

    label_sub_ = create_subscription<std_msgs::msg::String>(
      "label", 10,
      [this](std_msgs::msg::String::SharedPtr msg) {
        label_ = msg->data;
        RCLCPP_INFO(get_logger(), "session label: \"%s\"", label_.c_str());
      });

    start_srv_ = create_service<std_srvs::srv::Trigger>(
      "start", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                      std::shared_ptr<std_srvs::srv::Trigger::Response> r) { start(r); });
    stop_srv_ = create_service<std_srvs::srv::Trigger>(
      "stop", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                     std::shared_ptr<std_srvs::srv::Trigger::Response> r) { stop(r); });
    toggle_srv_ = create_service<std_srvs::srv::Trigger>(
      "toggle", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                       std::shared_ptr<std_srvs::srv::Trigger::Response> r)
                { recording_ ? stop(r) : start(r); });

    const auto period = std::chrono::milliseconds(
      static_cast<int>(1000.0 / (rate_hz_ > 0.0 ? rate_hz_ : 10.0)));
    timer_ = create_wall_timer(period, std::bind(&RecorderNode::tick, this));

    RCLCPP_INFO(get_logger(), "idle - press Enter to start recording at %.1f Hz", rate_hz_);
  }

  ~RecorderNode() override
  {
    if (recording_) { closeFile(); }
  }

private:
  void start(std::shared_ptr<std_srvs::srv::Trigger::Response> res)
  {
    if (recording_) {
      res->success = false;
      res->message = "already recording";
      return;
    }

    const std::string dir = expandHome(output_dir_);
    ::mkdir(dir.c_str(), 0775);                  // harmless if it exists
    path_ = dir + "/" + prefix_ + "_" + fileStamp() + ".yaml";
    file_.open(path_, std::ios::out);
    if (!file_.is_open()) {
      res->success = false;
      res->message = "cannot write " + path_ +
                     "  (does the directory exist and is it writable?)";
      RCLCPP_ERROR(get_logger(), "%s", res->message.c_str());
      return;
    }

    t0_ = now();
    rows_ = 0;
    recording_ = true;

    file_ << "session:\n";
    file_ << "  created: " << quote(isoNow()) << "\n";
    file_ << "  ros_time_start: " << num(t0_.seconds(), 9) << "\n";
    file_ << "  rate_hz: " << num(rate_hz_, 3) << "\n";
    if (!note_.empty())  { file_ << "  note: "  << quote(note_)  << "\n"; }
    if (!label_.empty()) { file_ << "  label: " << quote(label_) << "\n"; }
    file_ << "  boards:\n";
    for (const auto & b : boards_) { file_ << "    - " << b << "\n"; }
    file_ << "  ground_truth:\n";
    file_ << "    source_board: " << wrench_board_ << "\n";
    file_ << "    moment_arm_m: " << num(moment_arm_, 6) << "\n";
    file_ << "    force_scale_n_per_kg: " << num(force_scale_, 6) << "\n";
    file_ << "    force_unit: " << (force_scale_ == 1.0 ? "kgf" : "N") << "\n";
    file_ << "    torque_unit: " << (force_scale_ == 1.0 ? "kgf*m" : "N*m") << "\n";
    file_ << "    channels: {F1: load_cell_1, F2: load_cell_2, "
             "theta1: encoder_1, theta2: encoder_2}\n";
    file_ << "    formula:\n";
    file_ << "      sign_convention: compression positive\n";
    file_ << "      fx: " << quote("F1*cos(theta1) + F2*cos(theta2)") << "\n";
    file_ << "      fy: " << quote("-F1*sin(theta1) - F2*sin(theta2)") << "\n";
    file_ << "      tau: " << quote("-r*F1*cos(theta1) + r*F2*cos(theta2)") << "\n";
    file_ << "  columns:\n";
    file_ << "    load_cells_kg: flattened across boards, in the order above\n";
    file_ << "    encoders_deg: flattened across boards, in the order above\n";
    file_ << "samples:\n";
    file_.flush();

    res->success = true;
    res->message = "recording to " + path_;
    RCLCPP_INFO(get_logger(), "%s", res->message.c_str());
  }

  void stop(std::shared_ptr<std_srvs::srv::Trigger::Response> res)
  {
    if (!recording_) {
      res->success = false;
      res->message = "not recording";
      return;
    }
    const int n = rows_;
    closeFile();
    res->success = true;
    res->message = "stopped, " + std::to_string(n) + " row(s) in " + path_;
    RCLCPP_INFO(get_logger(), "%s", res->message.c_str());
  }

  void closeFile()
  {
    recording_ = false;
    if (file_.is_open()) {
      file_ << "\n# ended " << isoNow() << ", " << rows_ << " row(s)\n";
      file_.close();
    }
  }

  // Returns false when the source board has not reported enough channels
  // yet. NaN inputs propagate to NaN outputs, which is what we want: a
  // dead channel should make the wrench visibly invalid rather than
  // quietly wrong.
  bool computeWrench(double & fx, double & fy, double & tau,
                     double & f1, double & f2, double & th1, double & th2) const
  {
    auto it = latest_.find(wrench_board_);
    if (it == latest_.end()) { return false; }
    const auto & m = it->second;
    if (m->load_cells.size() < 2 || m->encoders.size() < 2) { return false; }

    f1  = static_cast<double>(m->load_cells[0]);
    f2  = static_cast<double>(m->load_cells[1]);
    th1 = static_cast<double>(m->encoders[0]);
    th2 = static_cast<double>(m->encoders[1]);

    // The encoders report degrees; trigonometry needs radians.
    const double r1 = th1 * M_PI / 180.0;
    const double r2 = th2 * M_PI / 180.0;

    const double n1 = f1 * force_scale_;
    const double n2 = f2 * force_scale_;

    // SIGN CONVENTION: the cells read COMPRESSION as positive, tension
    // as negative. The whole wrench is therefore negated relative to the
    // tension-positive derivation.
    fx  =   n1 * std::cos(r1) + n2 * std::cos(r2);
    fy  =  -n1 * std::sin(r1) - n2 * std::sin(r2);
    tau =  moment_arm_ * (n2 * std::cos(r2) - n1 * std::cos(r1));
    return true;
  }

  void tick()
  {
    const rclcpp::Time tnow_pub = now();

    // Publish the wrench whether or not a session is running, so it can
    // be watched live while setting the rig up.
    double fx = 0, fy = 0, tau = 0, f1 = 0, f2 = 0, th1 = 0, th2 = 0;
    const bool wrench_ok = computeWrench(fx, fy, tau, f1, f2, th1, th2);
    if (wrench_ok) {
      WrenchStamped w;
      w.header.stamp = tnow_pub;
      w.header.frame_id = "calibration_module";
      w.wrench.force.x  = fx;
      w.wrench.force.y  = fy;
      w.wrench.force.z  = 0.0;
      w.wrench.torque.x = 0.0;
      w.wrench.torque.y = 0.0;
      w.wrench.torque.z = tau;
      wrench_pub_->publish(w);
    }

    if (!recording_) { return; }

    const rclcpp::Time tnow = now();

    // Flatten across boards in the parameter's order. A board that has
    // sent nothing yet contributes nothing rather than zeros - a zero
    // would be indistinguishable from a real unloaded reading.
    std::vector<float> cells, encs;
    double oldest = 0.0, newest = 0.0;
    bool any = false, all = true;

    for (const auto & ns : boards_) {
      auto it = latest_.find(ns);
      if (it == latest_.end()) { all = false; continue; }
      const auto & m = it->second;
      cells.insert(cells.end(), m->load_cells.begin(), m->load_cells.end());
      encs.insert(encs.end(), m->encoders.begin(), m->encoders.end());

      const double s = rclcpp::Time(m->header.stamp).seconds();
      if (!any) { oldest = newest = s; any = true; }
      else { oldest = std::min(oldest, s); newest = std::max(newest, s); }
    }

    if (!any) {
      // Silence here used to produce an empty file with no explanation.
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
        "recording but no board data has arrived - check that the sensor "
        "nodes are publishing on /<board>/sample");
      return;
    }

    rows_++;

    SensorSample merged;
    merged.header.stamp = tnow;
    merged.header.frame_id = "merged";
    merged.millis_valid = false;
    merged.load_cells = cells;
    merged.encoders = encs;
    merged_pub_->publish(merged);

    file_ << "  - t: " << num((tnow - t0_).seconds(), 6) << "\n";
    file_ << "    ros_time: " << num(tnow.seconds(), 9) << "\n";
    file_ << "    iso_time: " << quote(isoNow()) << "\n";
    file_ << "    complete: " << (all ? "true" : "false") << "\n";
    file_ << "    stamp_spread_ms: " << num((newest - oldest) * 1000.0, 3) << "\n";
    file_ << "    load_cells_kg: " << vecToYaml(cells) << "\n";
    file_ << "    encoders_deg: " << vecToYaml(encs) << "\n";
    file_ << "    age_ms: {";
    bool first = true;
    for (const auto & ns : boards_) {
      auto it = latest_.find(ns);
      if (it == latest_.end()) { continue; }
      if (!first) { file_ << ", "; }
      first = false;
      const double age = (tnow.seconds() - rclcpp::Time(it->second->header.stamp).seconds()) * 1000.0;
      file_ << ns << ": " << num(age, 1);
    }
    file_ << "}\n";

    // Each board's own millis and stamp, so clock drift stays visible and
    // a row can always be traced back to the samples that produced it.
    file_ << "    boards:\n";
    for (const auto & ns : boards_) {
      auto it = latest_.find(ns);
      file_ << "      " << ns << ": {";
      if (it == latest_.end()) {
        file_ << "received: false}\n";
        continue;
      }
      const auto & m = it->second;
      file_ << "received: true, stamp: "
            << num(rclcpp::Time(m->header.stamp).seconds(), 9)
            << ", board_millis: "
            << (m->millis_valid ? std::to_string(m->board_millis)
                                : std::string("null"))
            << ", load_cells_kg: " << vecToYaml(m->load_cells)
            << ", encoders_deg: " << vecToYaml(m->encoders)
            << "}\n";
    }

    file_ << "    ground_truth:\n";
    if (wrench_ok) {
      file_ << "      valid: true\n";
      file_ << "      F1_kg: "      << num(f1)  << "\n";
      file_ << "      F2_kg: "      << num(f2)  << "\n";
      file_ << "      theta1_deg: " << num(th1) << "\n";
      file_ << "      theta2_deg: " << num(th2) << "\n";
      file_ << "      fx: "  << num(fx)  << "\n";
      file_ << "      fy: "  << num(fy)  << "\n";
      file_ << "      tau: " << num(tau) << "\n";
    } else {
      file_ << "      valid: false\n";
    }
    file_.flush();

    if (rows_ % 50 == 0) {
      RCLCPP_INFO(get_logger(), "recording... %d rows", rows_);
    }
  }

  std::vector<std::string> boards_;
  std::string output_dir_, prefix_, note_, label_, path_;
  double rate_hz_{10.0};
  int stale_ms_{1000};
  double moment_arm_{DEFAULT_MOMENT_ARM_M};
  double force_scale_{DEFAULT_FORCE_SCALE_N_PER_KG};
  std::string wrench_board_{DEFAULT_WRENCH_BOARD};

  bool recording_{false};
  int  rows_{0};
  std::ofstream file_;
  rclcpp::Time t0_{0, 0, RCL_ROS_TIME};
  std::map<std::string, SensorSample::SharedPtr> latest_;

  std::vector<rclcpp::Subscription<SensorSample>::SharedPtr> subs_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr label_sub_;
  rclcpp::Publisher<SensorSample>::SharedPtr merged_pub_;
  rclcpp::Publisher<WrenchStamped>::SharedPtr wrench_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_srv_, stop_srv_, toggle_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<RecorderNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("recorder_node"), "%s", e.what());
  }
  rclcpp::shutdown();
  return 0;
}