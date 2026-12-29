#include <algorithm>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <geometry_msgs/msg/twist.hpp>

// Port of line_follow_pid_round1.ino (calibration left out).
// Sim mapping: s0 = left side, motor A = left wheel, motor B = right wheel.
// Helpers are named by the sensor side they turn toward.

class LineFollower : public rclcpp::Node {
public:
  LineFollower() : Node("line_follower") {
    declare_parameter("kp", 0.8);
    declare_parameter("ki", 0.0);
    declare_parameter("kd", 2.2);
    declare_parameter("base_pwm", 170.0);       // .ino: 145 / 190 (motor mismatch)
    declare_parameter("turn_slow", 120.0);      // .ino: Nor - 120
    declare_parameter("turn_fast", 60.0);       // .ino: Nor + 60
    declare_parameter("threshold", 555.0);      // 10-bit, replaces calibration
    declare_parameter("max_speed", 0.25);       // m/s at PWM 255
    declare_parameter("wheel_sep", 0.12);       // m, same as the URDF
    declare_parameter("straight_time", 0.5);    // s, intersection straight
    declare_parameter("exit_turn_time", 0.5);   // s, shape-exit turn

    pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    sub_ = create_subscription<sensor_msgs::msg::Image>(
        "line_camera", rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::Image & img) { step(img); });
  }

private:
  enum class State { FOLLOW, STRAIGHT, SHAPE, EXIT_TURN };

  double p(const std::string & n) { return get_parameter(n).as_double(); }
  double elapsed() { return now().seconds() - t0_; }

  const char * state_name() const {
    switch (state_) {
      case State::FOLLOW: return "FOLLOW";
      case State::STRAIGHT: return "STRAIGHT";
      case State::SHAPE: return "SHAPE";
      default: return "EXIT_TURN";
    }
  }

  // a = motor A (left wheel), b = motor B (right wheel), PWM 0-255
  void set_motors(double a, double b) {
    a_ = std::clamp(a, 0.0, 255.0);
    b_ = std::clamp(b, 0.0, 255.0);
  }

  void go_straight() { set_motors(p("base_pwm"), p("base_pwm")); }

  // .ino motorRightTurn
  void turn_toward_s0() {
    set_motors(p("base_pwm") - p("turn_slow"), p("base_pwm") + p("turn_fast"));
  }

  // .ino motorLeftTurn
  void turn_toward_s4() {
    set_motors(p("base_pwm") + p("turn_fast"), p("base_pwm") - p("turn_slow"));
  }

  // .ino linefollow(): PID from the two inner sensors
  void pid(const int s[5]) {
    P_ = static_cast<int>(s[1] * 0.05 - s[3] * 0.05);
    I_ += P_;
    int D = P_ - preP_;
    int out = static_cast<int>(p("kp") * P_ + p("ki") * I_ + p("kd") * D);
    preP_ = P_;
    set_motors(p("base_pwm") + out, p("base_pwm") - out);
  }

  void step(const sensor_msgs::msg::Image & img) {
    const double thr = p("threshold");
    int s[5];
    bool on[5];
    for (int i = 0; i < 5; ++i) {
      size_t col = img.width * (2 * i + 1) / 10;
      int raw = img.data[img.height / 2 * img.step + col * 3];
      s[i] = raw * 1023 / 255;   // 8-bit camera -> 10-bit ADC scale
      on[i] = s[i] < thr;        // low value = line, same as the .ino
    }

    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 200,
        "%-9s %4d %4d %4d %4d %4d  [%d%d%d%d%d]", state_name(),
        s[0], s[1], s[2], s[3], s[4], on[0], on[1], on[2], on[3], on[4]);

    switch (state_) {
      case State::FOLLOW:
        if (on[0] && on[4]) {            // intersection
          go_straight();
          state_ = State::STRAIGHT;
          t0_ = now().seconds();
        } else if (on[0] && !on[4]) {
          turn_toward_s0();
        } else if (on[4] && !on[0]) {
          turn_toward_s4();
        } else if (on[2]) {
          pid(s);
        }
        // else: nothing matches, motors keep their last command
        break;

      case State::STRAIGHT:
        go_straight();
        if (elapsed() >= p("straight_time")) {
          if (on[2]) {                   // line ahead: carry on
            state_ = State::FOLLOW;
            pid(s);
          } else {                       // no line ahead: shape condition
            turn_toward_s4();
            state_ = State::SHAPE;
          }
        }
        break;

      case State::SHAPE:
        if (on[0]) {                     // exit: turn, then back to normal
          turn_toward_s4();
          state_ = State::EXIT_TURN;
          t0_ = now().seconds();
        } else if (on[2]) {              // s4 side is ignored here
          pid(s);
        } else if (on[1] || on[3]) {   // line between two sensors: keep correcting
          pid(s);
        }
        break;

      case State::EXIT_TURN:
        if (elapsed() >= p("exit_turn_time")) state_ = State::FOLLOW;
        break;
    }

    double vl = a_ / 255.0 * p("max_speed");
    double vr = b_ / 255.0 * p("max_speed");
    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = (vl + vr) / 2.0;
    cmd.angular.z = (vr - vl) / p("wheel_sep");   // right faster = turn left
    pub_->publish(cmd);
  }

  State state_ = State::FOLLOW;
  double t0_ = 0.0;
  double a_ = 0.0, b_ = 0.0;
  int P_ = 0, I_ = 0, preP_ = 0;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LineFollower>());
  rclcpp::shutdown();
}