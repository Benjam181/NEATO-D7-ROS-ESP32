#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

using namespace std::chrono_literals;

namespace {

bool extract_uint(const std::string & json, const std::string & key, uint32_t & value)
{
  const std::string token = "\"" + key + "\":";
  const size_t start = json.find(token);
  if (start == std::string::npos) return false;

  const size_t number_start = start + token.size();
  const char * number = json.c_str() + number_start;
  char * end = nullptr;
  unsigned long parsed = std::strtoul(number, &end, 10);
  if (number == end) return false;

  value = static_cast<uint32_t>(parsed);
  return true;
}

}  // namespace

class EncoderTelemetryNode : public rclcpp::Node
{
public:
  EncoderTelemetryNode()
  : Node("encoder_telemetry_node")
  {
    host_ = declare_parameter<std::string>("host", "192.168.129.32");
    port_ = declare_parameter<int>("port", 8890);

    publisher_ = create_publisher<sensor_msgs::msg::JointState>(
      "/joint_states", 10);
    timer_ = create_wall_timer(100ms, [this]() { read_loop(); });

    connect_socket();
  }

  ~EncoderTelemetryNode() override
  {
    if (sockfd_ >= 0) close(sockfd_);
  }

private:
  void connect_socket()
  {
    if (sockfd_ >= 0) close(sockfd_);
    sockfd_ = socket(AF_INET, SOCK_STREAM, 0);
    if (sockfd_ < 0) {
      RCLCPP_ERROR(get_logger(), "Impossible de creer la socket encodeurs: %s", strerror(errno));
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
      RCLCPP_WARN(get_logger(), "ESP32 telemetrie inaccessible sur %s:%d: %s",
                  host_.c_str(), port_, strerror(errno));
      close(sockfd_);
      sockfd_ = -1;
    }
  }

  void read_loop()
  {
    if (sockfd_ < 0) {
      connect_socket();
      return;
    }

    char chunk[512];
    ssize_t count = recv(sockfd_, chunk, sizeof(chunk), MSG_DONTWAIT);
    if (count > 0) {
      buffer_.append(chunk, static_cast<size_t>(count));
      parse_lines();
    } else if (count == 0) {
      RCLCPP_WARN(get_logger(), "Connexion telemetrie fermée");
      close(sockfd_);
      sockfd_ = -1;
    } else if (errno != EAGAIN && errno != EWOULDBLOCK) {
      RCLCPP_WARN(get_logger(), "Erreur de lecture telemetrie: %s", strerror(errno));
      close(sockfd_);
      sockfd_ = -1;
    }
  }

  void parse_lines()
  {
    size_t newline;
    while ((newline = buffer_.find('\n')) != std::string::npos) {
      std::string line = buffer_.substr(0, newline);
      buffer_.erase(0, newline + 1);

      uint32_t left_pulses = 0;
      uint32_t left_speed = 0;
      uint32_t right_pulses = 0;
      uint32_t right_speed = 0;

      if (extract_uint(line, "left_pulses", left_pulses) &&
          extract_uint(line, "left_speed", left_speed) &&
          extract_uint(line, "right_pulses", right_pulses) &&
          extract_uint(line, "right_speed", right_speed)) {
        publish(left_pulses, left_speed, right_pulses, right_speed);
      }
    }
  }

  void publish(
    uint32_t left_pulses, uint32_t left_speed,
    uint32_t right_pulses, uint32_t right_speed)
  {
    sensor_msgs::msg::JointState msg;
    msg.header.stamp = now();
    msg.name = {"left_wheel", "right_wheel"};
    msg.position = {
      static_cast<double>(left_pulses),
      static_cast<double>(right_pulses)};
    msg.velocity = {
      static_cast<double>(left_speed),
      static_cast<double>(right_speed)};
    msg.effort = {};
    publisher_->publish(msg);
  }

  std::string host_;
  int port_;
  int sockfd_ = -1;
  std::string buffer_;

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<EncoderTelemetryNode>());
  rclcpp::shutdown();
  return 0;
}
