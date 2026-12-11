#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <string>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

using namespace std::chrono_literals;

class MovementNode : public rclcpp::Node
{
public:
  MovementNode()
  : Node("movement_node")
  {
    host_ = declare_parameter<std::string>("host", "192.168.129.32");
    port_ = declare_parameter<int>("port", 8889);
    cmd_vel_timeout_ = declare_parameter<double>("cmd_vel_timeout", 0.5);

    command_subscription_ = create_subscription<std_msgs::msg::String>(
      "/motor_command", 10,
      [this](const std_msgs::msg::String::SharedPtr msg) {
        send_command(msg->data);
      });

    twist_subscription_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10,
      [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
        handle_twist(*msg);
      });

    stop_timer_ = create_wall_timer(
      100ms, [this]() {
        if (cmd_vel_timeout_ <= 0.0 || !has_twist_) return;

        const auto elapsed = now() - last_twist_;
        if (elapsed.seconds() >= cmd_vel_timeout_ && !stopped_) {
          send_command("STOP");
          stopped_ = true;
        }
      });

    connect_socket();
  }

  ~MovementNode() override
  {
    if (sockfd_ >= 0) {
      send(sockfd_, "STOP\n", 5, 0);
      close(sockfd_);
    }
  }

private:
  void connect_socket()
  {
    if (sockfd_ >= 0) close(sockfd_);

    sockfd_ = socket(AF_INET, SOCK_STREAM, 0);
    if (sockfd_ < 0) {
      RCLCPP_ERROR(get_logger(), "Impossible de creer la socket moteur: %s", strerror(errno));
      return;
    }

    sockaddr_in server_addr{};
    server_addr.sin_family = AF_INET;
    server_addr.sin_port = htons(port_);
    if (inet_pton(AF_INET, host_.c_str(), &server_addr.sin_addr) != 1) {
      RCLCPP_ERROR(get_logger(), "Adresse ESP32 invalide: %s", host_.c_str());
      close(sockfd_);
      sockfd_ = -1;
      return;
    }

    if (connect(sockfd_, reinterpret_cast<sockaddr *>(&server_addr), sizeof(server_addr)) < 0) {
      RCLCPP_WARN(get_logger(), "ESP32 moteur inaccessible sur %s:%d: %s",
                  host_.c_str(), port_, strerror(errno));
      close(sockfd_);
      sockfd_ = -1;
      return;
    }

    timeval tv{1, 0};
    setsockopt(sockfd_, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    RCLCPP_INFO(get_logger(), "Connecte au controle moteur %s:%d", host_.c_str(), port_);
  }

  bool send_command(const std::string & command)
  {
    if (sockfd_ < 0) connect_socket();
    if (sockfd_ < 0) return false;

    std::string line = command;
    line.erase(std::find_if(line.rbegin(), line.rend(), [](unsigned char c) {
      return !std::isspace(c);
    }).base(), line.end());

    if (line.empty()) return false;
    line += '\n';

    if (send(sockfd_, line.c_str(), line.size(), 0) < 0) {
      RCLCPP_WARN(get_logger(), "Erreur d'envoi de la commande moteur: %s", strerror(errno));
      close(sockfd_);
      sockfd_ = -1;
      return false;
    }

    char response[128];
    ssize_t count = recv(sockfd_, response, sizeof(response) - 1, 0);
    if (count > 0) {
      response[count] = '\0';
      RCLCPP_DEBUG(get_logger(), "Reponse ESP32: %s", response);
    }
    return true;
  }

  void handle_twist(const geometry_msgs::msg::Twist & twist)
  {
    last_twist_ = now();
    has_twist_ = true;
    stopped_ = false;

    const double linear_deadband = 0.05;
    const double angular_deadband = 0.05;

    if (std::abs(twist.angular.z) > angular_deadband) {
      int degrees = static_cast<int>(
        std::lround(std::clamp(twist.angular.z * 180.0 / M_PI, -360.0, 360.0)));
      send_command("ROTATE " + std::to_string(degrees));
      return;
    }

    if (std::abs(twist.linear.x) > linear_deadband) {
      int speed = static_cast<int>(std::lround(
        std::clamp(std::abs(twist.linear.x) * 255.0, 0.0, 255.0)));
      const char * direction = twist.linear.x >= 0.0 ? "FORWARD" : "REVERSE";
      send_command("MOVE " + std::to_string(speed) + " " + direction);
      return;
    }

    send_command("STOP");
  }

  std::string host_;
  int port_;
  double cmd_vel_timeout_;
  int sockfd_ = -1;
  bool stopped_ = false;
  bool has_twist_ = false;
  rclcpp::Time last_twist_{0, 0, RCL_ROS_TIME};

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr command_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr twist_subscription_;
  rclcpp::TimerBase::SharedPtr stop_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MovementNode>());
  rclcpp::shutdown();
  return 0;
}
