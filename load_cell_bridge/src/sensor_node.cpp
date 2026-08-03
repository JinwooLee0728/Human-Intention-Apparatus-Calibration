// sensor_node.cpp
//
// Serial bridge between one Arduino board and ROS2. One binary serves
// both boards through parameters:
//
//   board A: 4 load cells, no encoders
//   board B: 2 load cells + 2 absolute encoders
//
// The Arduino emits one machine-readable line per sample:
//
//   DATA,<board_millis>,<cell1>,...,<cellN>,<enc1>,...,<encM>
//
// The leading millis field is optional; set first_field_is_millis to
// false for a sketch that does not send it. Cells are kilograms,
// encoders are degrees, and a channel that failed reads as "nan". Extra
// trailing fields are ignored, so a board that also appends a total
// still parses.
//
// TIMING
// header.stamp is taken the instant the line finishes parsing, from the
// PC's clock. Both boards are stamped by that same clock, which is what
// makes their readings comparable - the two Arduino crystals drift
// relative to each other and to the PC, so their own millis() values
// cannot be compared directly. board_millis is carried through anyway so
// the drift is measurable rather than invisible.
//
// Serial is polled every 2 ms rather than 10, because the polling period
// dominates the stamping error. At 115200 baud a 40-character line takes
// about 3.5 ms to transmit, so total error is a few milliseconds - well
// under the 100 ms sample interval.
//
// PUBLISHES
//   sample       load_cell_bridge/SensorSample   every sample, stamped
//   snapshot     load_cell_bridge/SensorSample   one per capture
//   load_cells   std_msgs/Float32MultiArray      unstamped, kept for
//   encoders     std_msgs/Float32MultiArray      existing subscribers
//
// SERVICES  (std_srvs/Trigger)
//   tare           zero the load cells at their current reading
//   zero_encoders  make the current shaft positions read zero degrees
//   capture        publish the latest values on snapshot

#include <chrono>
#include <cmath>
#include <algorithm>
#include <cstring>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <cerrno>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "load_cell_bridge/msg/sensor_sample.hpp"

using namespace std::chrono_literals;
using SensorSample = load_cell_bridge::msg::SensorSample;

class SensorNode : public rclcpp::Node
{
public:
  SensorNode()
  : Node("sensor_node")
  {
    port_         = declare_parameter<std::string>("port", "/dev/ttyUSB0");
    baud_         = declare_parameter<int>("baud", 115200);
    num_cells_    = declare_parameter<int>("num_cells", 4);
    num_encoders_ = declare_parameter<int>("num_encoders", 0);
    continuous_   = declare_parameter<bool>("publish_continuous", true);
    startup_ms_   = declare_parameter<int>("startup_delay_ms", 2500);
    stale_ms_     = declare_parameter<int>("stale_after_ms", 1000);
    // "auto" works the format out from the data, which is far safer than
    // being told: a wrong setting silently shifts every field by one and
    // produces plausible-looking nonsense rather than an error.
    millis_mode_  = declare_parameter<std::string>("millis_field", "auto");
    debug_lines_  = declare_parameter<int>("log_first_lines", 3);
    frame_id_     = declare_parameter<std::string>("frame_id", "sensors");

    sample_pub_   = create_publisher<SensorSample>("sample", 20);
    snapshot_pub_ = create_publisher<SensorSample>("snapshot", 10);

    if (num_cells_ > 0) {
      cells_pub_ = create_publisher<std_msgs::msg::Float32MultiArray>("load_cells", 10);
    }
    if (num_encoders_ > 0) {
      enc_pub_ = create_publisher<std_msgs::msg::Float32MultiArray>("encoders", 10);
    }

    tare_srv_ = create_service<std_srvs::srv::Trigger>(
      "tare",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
             std::shared_ptr<std_srvs::srv::Trigger::Response> res) { handleTare(res); });

    zero_srv_ = create_service<std_srvs::srv::Trigger>(
      "zero_encoders",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
             std::shared_ptr<std_srvs::srv::Trigger::Response> res) { handleZero(res); });

    capture_srv_ = create_service<std_srvs::srv::Trigger>(
      "capture",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
             std::shared_ptr<std_srvs::srv::Trigger::Response> res) { handleCapture(res); });

    if (!openSerial()) {
      throw std::runtime_error("could not open serial port " + port_);
    }

    // Opening the port toggles DTR, which resets the Nano. Without this
    // pause the first reads come from the bootloader, not the sketch.
    RCLCPP_INFO(get_logger(), "waiting %d ms for the board to boot", startup_ms_);
    rclcpp::sleep_for(std::chrono::milliseconds(startup_ms_));
    tcflush(fd_, TCIFLUSH);

    timer_ = create_wall_timer(2ms, std::bind(&SensorNode::pollSerial, this));

    // The tcflush above throws away the boot banner, including the #ID
    // line the board printed a second ago - so the identity must be
    // ASKED for, not waited for. Without this, checkIdentity() never
    // runs and crossed boards are reported nowhere.
    id_timer_ = create_wall_timer(
      1s,
      [this]() {
        if (!board_name_.empty()) { id_timer_->cancel(); return; }
        if (++id_attempts_ > 10) {
          RCLCPP_WARN(get_logger(),
            "%s never sent an identity line. It is running an older sketch, "
            "so a crossed pair of boards cannot be detected - re-flash it.",
            port_.c_str());
          id_timer_->cancel();
          return;
        }
        sendCommand('i');
        sendCommand('\n');       // board A's parser is line-based
      });


    RCLCPP_INFO(get_logger(), "%s @ %d  -  %d cell(s), %d encoder(s)",
                port_.c_str(), baud_, num_cells_, num_encoders_);
  }

  ~SensorNode() override { if (fd_ >= 0) { close(fd_); } }

private:
  // ---------------- serial ----------------
  bool openSerial()
  {
    // Read-write: tare and zero are commands sent down to the board.
    fd_ = open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
      RCLCPP_ERROR(get_logger(), "open(%s): %s", port_.c_str(), std::strerror(errno));
      return false;
    }

    termios tty{};
    if (tcgetattr(fd_, &tty) != 0) {
      RCLCPP_ERROR(get_logger(), "tcgetattr: %s", std::strerror(errno));
      return false;
    }

    cfmakeraw(&tty);
    const speed_t spd = baudConst(baud_);
    cfsetispeed(&tty, spd);
    cfsetospeed(&tty, spd);
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~CRTSCTS;
    tty.c_cc[VMIN]  = 0;
    tty.c_cc[VTIME] = 0;

    if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
      RCLCPP_ERROR(get_logger(), "tcsetattr: %s", std::strerror(errno));
      return false;
    }
    return true;
  }

  static speed_t baudConst(int b)
  {
    switch (b) {
      case 9600:   return B9600;
      case 19200:  return B19200;
      case 38400:  return B38400;
      case 57600:  return B57600;
      case 115200: return B115200;
      case 230400: return B230400;
      default:     return B115200;
    }
  }

  // The sketches take plain single characters: 't' tares, 'z' zeroes.
  bool sendCommand(char c)
  {
    if (fd_ < 0) { return false; }
    if (write(fd_, &c, 1) != 1) {
      RCLCPP_ERROR(get_logger(), "write('%c'): %s", c, std::strerror(errno));
      return false;
    }
    return true;
  }

  void pollSerial()
  {
    char buf[256];
    const ssize_t n = read(fd_, buf, sizeof(buf));
    if (n <= 0) { return; }

    for (ssize_t i = 0; i < n; ++i) {
      const char c = buf[i];
      if (c == '\n' || c == '\r') {
        if (!line_.empty()) { processLine(line_); line_.clear(); }
      } else {
        line_.push_back(c);
        if (line_.size() > 512) { line_.clear(); }   // runaway-line safety
      }
    }
  }

  void processLine(const std::string & line)
  {
    // The board announces "#ID,<name>,<cells>,<encoders>" after reset.
    // If that contradicts how this node was configured, the ports are
    // crossed - say so loudly, because the numbers would otherwise look
    // plausible and be attributed to the wrong sensors.
    if (line.rfind("#ID,", 0) == 0) {
      checkIdentity(line);
      return;
    }

    if (line.rfind("DATA,", 0) != 0) {
      RCLCPP_DEBUG(get_logger(), "[board] %s", line.c_str());
      return;
    }

    // Stamp as early as possible. Everything after this point is parsing
    // cost we do not want folded into the timestamp.
    const rclcpp::Time stamp = now();

    std::vector<float> vals;
    std::stringstream ss(line.substr(5));
    std::string tok;
    while (std::getline(ss, tok, ',')) {
      try {
        vals.push_back(std::stof(tok));       // "nan" parses to NaN
      } catch (const std::exception &) {
        return;                               // malformed -> drop the line
      }
    }

    const size_t want_vals = static_cast<size_t>(num_cells_ + num_encoders_);
    if (!millis_decided_) {
      decideMillis(vals, want_vals);
      // Until the format is settled, idx could be off by one and every
      // field would be attributed to the wrong channel. Drop these few
      // lines rather than publish shifted data.
      if (!millis_decided_) { return; }
    }

    size_t idx = 0;
    uint32_t board_ms = 0;
    bool ms_valid = false;
    if (has_millis_) {
      if (vals.empty()) { return; }
      board_ms = static_cast<uint32_t>(vals[0]);
      ms_valid = true;
      idx = 1;
    }

    const size_t want = static_cast<size_t>(num_cells_ + num_encoders_);
    if (vals.size() - idx < want) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "line has %zu field(s), need %zu%s - check num_cells/num_encoders "
        "against what the sketch sends", vals.size(), want,
        has_millis_ ? " plus millis" : "");
      return;
    }

    if (logged_ < debug_lines_) {
      logged_++;
      std::ostringstream os;
      os << "raw line " << logged_ << ": \"" << line << "\"  ->";
      for (int i = 0; i < num_cells_; ++i) {
        os << "  cell" << (i + 1) << "=" << vals[idx + i];
      }
      for (int i = 0; i < num_encoders_; ++i) {
        os << "  enc" << (i + 1) << "=" << vals[idx + num_cells_ + i];
      }
      RCLCPP_INFO(get_logger(), "%s", os.str().c_str());
    }

    latest_.assign(vals.begin() + idx, vals.begin() + idx + want);
    latest_stamp_ = stamp;
    latest_millis_ = board_ms;
    latest_millis_valid_ = ms_valid;
    have_data_ = true;

    if (!board_name_.empty() && !identity_ok_) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
        "still reading a mismatched board on %s - the data is being "
        "attributed to the wrong sensors", port_.c_str());
    }

    if (!continuous_) { return; }

    sample_pub_->publish(makeSample(stamp));

    if (cells_pub_ && num_cells_ > 0) {
      std_msgs::msg::Float32MultiArray m;
      m.data.assign(latest_.begin(), latest_.begin() + num_cells_);
      cells_pub_->publish(m);
    }
    if (enc_pub_ && num_encoders_ > 0) {
      std_msgs::msg::Float32MultiArray m;
      m.data.assign(latest_.begin() + num_cells_, latest_.end());
      enc_pub_->publish(m);
    }
  }

  // Work out whether the first field is a millis timestamp.
  //
  // If the field count exactly matches the expected values there is no
  // room for one, and that settles it. Otherwise we watch the first
  // field across two lines: millis is a whole number that climbs by
  // roughly the sample interval, which a load-cell reading in kilograms
  // will not do.
  void decideMillis(const std::vector<float> & vals, size_t want)
  {
    if (millis_mode_ == "yes") { has_millis_ = true;  millis_decided_ = true; }
    else if (millis_mode_ == "no") { has_millis_ = false; millis_decided_ = true; }
    else if (vals.size() == want) { has_millis_ = false; millis_decided_ = true; }
    else if (vals.size() > want) {
      const float f = vals[0];
      const bool integral = (f >= 0.0f) && (f == std::floor(f));
      if (integral && prev_first_ >= 0.0f) {
        const float d = f - prev_first_;
        if (d > 0.0f && d < 5000.0f) { millis_votes_++; }
        else { millis_votes_ = 0; }
      }
      prev_first_ = integral ? f : -1.0f;

      if (millis_votes_ >= 2) { has_millis_ = true; millis_decided_ = true; }
      else if (++undecided_ > 30) {
        // Extra fields but the first one does not behave like a clock -
        // board A appends a total, so treat the extras as trailing.
        has_millis_ = false;
        millis_decided_ = true;
      }
    }

    if (millis_decided_) {
      RCLCPP_INFO(get_logger(), "format: %s, %d cell(s), %d encoder(s)",
                  has_millis_ ? "leading millis field" : "no millis field",
                  num_cells_, num_encoders_);
    }
  }

  void checkIdentity(const std::string & line)
  {
    std::vector<std::string> f;
    std::stringstream ss(line.substr(4));
    std::string tok;
    while (std::getline(ss, tok, ',')) { f.push_back(tok); }
    if (f.size() < 3) { return; }

    board_name_ = f[0];
    int cells = 0, encs = 0;
    try {
      cells = std::stoi(f[1]);
      encs  = std::stoi(f[2]);
    } catch (const std::exception &) { return; }

    if (cells == num_cells_ && encs == num_encoders_) {
      RCLCPP_INFO(get_logger(), "board %s confirmed: %d cell(s), %d encoder(s)",
                  board_name_.c_str(), cells, encs);
      identity_ok_ = true;
      return;
    }

    identity_ok_ = false;
    RCLCPP_ERROR(get_logger(),
      "PORT MISMATCH: this node expects %d cell(s) and %d encoder(s), but the "
      "board on %s reports itself as \"%s\" with %d and %d. The two boards are "
      "crossed - relaunch, or pass auto_detect:=true.",
      num_cells_, num_encoders_, port_.c_str(), board_name_.c_str(), cells, encs);
  }

  SensorSample makeSample(const rclcpp::Time & stamp) const
  {
    SensorSample s;
    s.header.stamp = stamp;
    s.header.frame_id = frame_id_;
    s.board_millis = latest_millis_;
    s.millis_valid = latest_millis_valid_;
    s.load_cells.assign(latest_.begin(), latest_.begin() + num_cells_);
    s.encoders.assign(latest_.begin() + num_cells_, latest_.end());
    return s;
  }

  bool dataIsFresh() const
  {
    if (!have_data_) { return false; }
    return (now() - latest_stamp_).nanoseconds() / 1000000 < stale_ms_;
  }

  // ---------------- services ----------------
  void handleTare(std::shared_ptr<std_srvs::srv::Trigger::Response> res)
  {
    if (num_cells_ == 0) {
      res->success = false;
      res->message = "this board has no load cells";
      return;
    }
    res->success = sendCommand('t');
    res->message = res->success ? "tare command sent" : "serial write failed";
    RCLCPP_INFO(get_logger(), "%s", res->message.c_str());
  }

  void handleZero(std::shared_ptr<std_srvs::srv::Trigger::Response> res)
  {
    if (num_encoders_ == 0) {
      res->success = false;
      res->message = "this board has no encoders";
      return;
    }
    res->success = sendCommand('z');
    res->message = res->success ? "encoder zero command sent" : "serial write failed";
    RCLCPP_INFO(get_logger(), "%s", res->message.c_str());
  }

  void handleCapture(std::shared_ptr<std_srvs::srv::Trigger::Response> res)
  {
    if (!dataIsFresh()) {
      res->success = false;
      res->message = "no fresh data from the board";
      RCLCPP_WARN(get_logger(), "capture: %s", res->message.c_str());
      return;
    }

    // Republish with the sample's ORIGINAL stamp, not the capture time.
    // The reading is from when the board sent it; overwriting the stamp
    // would claim a freshness the data does not have.
    snapshot_pub_->publish(makeSample(latest_stamp_));

    std::ostringstream os;
    for (int i = 0; i < num_cells_; ++i) { os << " c" << (i + 1) << "=" << latest_[i]; }
    for (int i = 0; i < num_encoders_; ++i) {
      os << " e" << (i + 1) << "=" << latest_[num_cells_ + i];
    }
    res->success = true;
    res->message = os.str();
    RCLCPP_INFO(get_logger(), "captured:%s", os.str().c_str());
  }

  // ---------------- state ----------------
  std::string port_, frame_id_;
  int  baud_{115200};
  int  num_cells_{4};
  int  num_encoders_{0};
  bool continuous_{true};
  int  startup_ms_{2500};
  int  stale_ms_{1000};
  std::string millis_mode_{"auto"};
  bool has_millis_{false};
  bool millis_decided_{false};
  float prev_first_{-1.0f};
  int millis_votes_{0};
  int undecided_{0};
  int debug_lines_{3};
  int logged_{0};

  int fd_{-1};
  std::string line_;
  std::vector<float> latest_;
  rclcpp::Time latest_stamp_{0, 0, RCL_ROS_TIME};
  uint32_t latest_millis_{0};
  bool latest_millis_valid_{false};
  bool have_data_{false};
  std::string board_name_;
  bool identity_ok_{false};
  int id_attempts_{0};

  rclcpp::Publisher<SensorSample>::SharedPtr sample_pub_;
  rclcpp::Publisher<SensorSample>::SharedPtr snapshot_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr cells_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr enc_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr tare_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr zero_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr capture_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr id_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<SensorNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("sensor_node"), "%s", e.what());
  }
  rclcpp::shutdown();
  return 0;
}