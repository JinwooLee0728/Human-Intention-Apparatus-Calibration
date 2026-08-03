// keyboard_node.cpp
//
//   Enter   start / stop a recording session
//   t       tare all load cells on every board
//   z       zero all encoders
//   l       label the session (used in the next file's header)
//   q       quit
//
// Board namespaces come from the "boards" parameter, so adding a third
// board is one string rather than a code change.
//
// stdin is put into raw mode so keys act immediately. The terminal is
// restored on exit including Ctrl-C - without that, raw mode leaves the
// shell with no echo. 'l' returns to cooked mode briefly so a whole line
// can be typed and edited normally.

#include <chrono>
#include <csignal>
#include <cstdio>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <termios.h>
#include <unistd.h>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"

using namespace std::chrono_literals;

namespace
{
termios g_saved{};
bool    g_saved_ok = false;

void rawMode()
{
  if (!g_saved_ok) { return; }
  termios raw = g_saved;
  raw.c_lflag &= ~(ICANON | ECHO);
  raw.c_cc[VMIN]  = 0;
  raw.c_cc[VTIME] = 0;
  tcsetattr(STDIN_FILENO, TCSANOW, &raw);
}

void cookedMode() { if (g_saved_ok) { tcsetattr(STDIN_FILENO, TCSANOW, &g_saved); } }

void onSignal(int)
{
  cookedMode();
  rclcpp::shutdown();
  std::_Exit(0);
}
}  // namespace

class KeyboardNode : public rclcpp::Node
{
public:
  KeyboardNode()
  : Node("keyboard_node")
  {
    boards_ = declare_parameter<std::vector<std::string>>(
      "boards", std::vector<std::string>{"board_a", "board_b"});
    recorder_ns_ = declare_parameter<std::string>("recorder_ns", "recorder");

    for (const auto & ns : boards_) {
      // Absolute, so these keep working if this node is ever given a
      // namespace of its own - the same trap that made the recorder
      // silently record nothing.
      tare_[ns] = create_client<std_srvs::srv::Trigger>("/" + ns + "/tare");
      zero_[ns] = create_client<std_srvs::srv::Trigger>("/" + ns + "/zero_encoders");
    }
    toggle_client_ = create_client<std_srvs::srv::Trigger>("/" + recorder_ns_ + "/toggle");
    label_pub_ = create_publisher<std_msgs::msg::String>("/" + recorder_ns_ + "/label", 10);

    timer_ = create_wall_timer(20ms, std::bind(&KeyboardNode::pollKey, this));
    banner();
  }

private:
  void banner()
  {
    std::printf("\n=================================================\n");
    std::printf("  sensor recording\n");
    std::printf("=================================================\n");
    std::printf("  Enter  start / stop recording to YAML\n");
    std::printf("  t      tare all load cells\n");
    std::printf("  z      zero all encoders\n");
    std::printf("  l      label the next session\n");
    std::printf("  q      quit\n");
    std::printf("  boards:");
    for (const auto & b : boards_) { std::printf(" %s", b.c_str()); }
    std::printf("\n\n  status: idle\n\n");
    std::fflush(stdout);
  }

  // Fire and forget. Blocking on a future inside a single-threaded
  // executor deadlocks, since the reply is only processed while this same
  // thread is spinning.
  void callAll(std::map<std::string, rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr> & cs,
               const char * label)
  {
    for (auto & [ns, client] : cs) {
      if (!client->service_is_ready()) {
        RCLCPP_WARN(get_logger(), "%s: %s unavailable", label, ns.c_str());
        continue;
      }
      client->async_send_request(
        std::make_shared<std_srvs::srv::Trigger::Request>(),
        [this, ns, label](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture f) {
          auto r = f.get();
          if (r->success) {
            RCLCPP_INFO(get_logger(), "%s [%s] %s", label, ns.c_str(), r->message.c_str());
          } else {
            RCLCPP_WARN(get_logger(), "%s [%s] FAILED: %s", label, ns.c_str(),
                        r->message.c_str());
          }
        });
    }
  }

  void toggleRecording()
  {
    if (!toggle_client_->service_is_ready()) {
      std::printf("  recorder is not running\n");
      std::fflush(stdout);
      return;
    }
    toggle_client_->async_send_request(
      std::make_shared<std_srvs::srv::Trigger::Request>(),
      [this](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture f) {
        auto r = f.get();
        recording_ = !recording_;
        std::printf("  status: %s  -  %s\n",
                    recording_ ? "RECORDING" : "idle", r->message.c_str());
        std::fflush(stdout);
      });
  }

  void readLabel()
  {
    cookedMode();
    std::printf("  label for the next session: ");
    std::fflush(stdout);
    char buf[256];
    if (std::fgets(buf, sizeof(buf), stdin)) {
      std::string s(buf);
      while (!s.empty() && (s.back() == '\n' || s.back() == '\r')) { s.pop_back(); }
      std_msgs::msg::String m;
      m.data = s;
      label_pub_->publish(m);
      std::printf("  set: \"%s\"\n", s.c_str());
    }
    std::fflush(stdout);
    rawMode();
  }

  void pollKey()
  {
    char c;
    if (read(STDIN_FILENO, &c, 1) != 1) { return; }

    switch (c) {
      case '\n':
      case '\r':
        toggleRecording();
        break;
      case 't': case 'T':
        std::printf("\n>> taring all load cells\n"); std::fflush(stdout);
        callAll(tare_, "tare");
        break;
      case 'z': case 'Z':
        std::printf("\n>> zeroing all encoders\n"); std::fflush(stdout);
        callAll(zero_, "zero");
        break;
      case 'l': case 'L':
        readLabel();
        break;
      case 'q': case 'Q':
        std::printf("\nquitting\n"); std::fflush(stdout);
        cookedMode();
        rclcpp::shutdown();
        break;
      default:
        break;
    }
  }

  std::vector<std::string> boards_;
  std::string recorder_ns_;
  bool recording_{false};
  std::map<std::string, rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr> tare_, zero_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr toggle_client_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr label_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  if (isatty(STDIN_FILENO)) {
    if (tcgetattr(STDIN_FILENO, &g_saved) == 0) { g_saved_ok = true; rawMode(); }
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
  } else {
    RCLCPP_WARN(rclcpp::get_logger("keyboard_node"),
                "stdin is not a terminal - run this node in its own terminal");
  }

  rclcpp::spin(std::make_shared<KeyboardNode>());
  cookedMode();
  rclcpp::shutdown();
  return 0;
}