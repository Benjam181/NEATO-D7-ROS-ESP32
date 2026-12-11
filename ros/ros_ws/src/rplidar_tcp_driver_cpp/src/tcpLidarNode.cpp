#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>

#include <vector>
#include <cmath>
#include <cstring>
#include <chrono>

using namespace std::chrono_literals;

constexpr uint8_t START_SCAN[2] = {0xA5, 0x20};
constexpr uint8_t STOP_SCAN[2] = {0xA5, 0x25};
constexpr int NUM_BINS = 360;

class TcpLidarNode : public rclcpp::Node
{
public:
  TcpLidarNode() : Node("tcp_lidar_node")
  {
    host_ = this->declare_parameter<std::string>("host", "192.168.129.32");
    port_ = this->declare_parameter<int>("port", 8888);
    frame_id_ = this->declare_parameter<std::string>("frame_id", "laser_frame");

    publisher_ = this->create_publisher<sensor_msgs::msg::LaserScan>("/scan", 10);
    ranges_.assign(NUM_BINS, std::numeric_limits<float>::infinity());

    connect_socket();

    timer_ = this->create_wall_timer(1ms, std::bind(&TcpLidarNode::read_loop, this));
  }

  ~TcpLidarNode() override
  {
    if (sockfd_ >= 0) {
      send(sockfd_, STOP_SCAN, sizeof(STOP_SCAN), 0);
      close(sockfd_);
    }
  }

private:
  void connect_socket()
  {
    sockfd_ = socket(AF_INET, SOCK_STREAM, 0);
    if (sockfd_ < 0) {
      RCLCPP_FATAL(this->get_logger(), "Impossible de créer la socket");
      return;
    }

    sockaddr_in server_addr{};
    server_addr.sin_family = AF_INET;
    server_addr.sin_port = htons(port_);
    inet_pton(AF_INET, host_.c_str(), &server_addr.sin_addr);

    RCLCPP_INFO(this->get_logger(), "Connexion à %s:%d...", host_.c_str(), port_);
    if (connect(sockfd_, reinterpret_cast<sockaddr *>(&server_addr), sizeof(server_addr)) < 0) {
      RCLCPP_FATAL(this->get_logger(), "Échec de connexion: %s", strerror(errno));
      sockfd_ = -1;
      return;
    }

    // Timeout de lecture pour ne pas bloquer indéfiniment
    timeval tv{1, 0};
    setsockopt(sockfd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    send(sockfd_, START_SCAN, sizeof(START_SCAN), 0);
    RCLCPP_INFO(this->get_logger(), "START_SCAN envoyé.");
  }

  void read_loop()
  {
    if (sockfd_ < 0) return;

    uint8_t chunk[4096];
    ssize_t n = recv(sockfd_, chunk, sizeof(chunk), 0);
    if (n < 0) {
      // Timeout normal, on réessaiera au prochain tick
      return;
    }
    if (n == 0) {
      RCLCPP_WARN(this->get_logger(), "Connexion fermée par l'ESP32.");
      return;
    }

    buffer_.insert(buffer_.end(), chunk, chunk + n);
    parse_buffer();
  }

  void parse_buffer()
  {
    while (buffer_.size() >= 5) {
      uint8_t b0 = buffer_[0], b1 = buffer_[1], b2 = buffer_[2];
      uint8_t b3 = buffer_[3], b4 = buffer_[4];

      int s = b0 & 0x1;
      int s_inv = (b0 >> 1) & 0x1;
      int c = b1 & 0x1;

      if (s == s_inv || c != 1) {
        buffer_.erase(buffer_.begin());  // resynchronisation
        continue;
      }

      uint8_t quality = b0 >> 2;
      uint16_t angle_q6 = (b1 >> 1) | (static_cast<uint16_t>(b2) << 7);
      double angle_deg = angle_q6 / 64.0;
      uint16_t distance_q2 = b3 | (static_cast<uint16_t>(b4) << 8);
      double distance_m = (distance_q2 / 4.0) / 1000.0;

      buffer_.erase(buffer_.begin(), buffer_.begin() + 5);

      if (s == 1) {
        publish_scan();
        std::fill(ranges_.begin(), ranges_.end(), std::numeric_limits<float>::infinity());
      }

      if (quality > 0 && distance_m > 0.0) {
        int idx = static_cast<int>(angle_deg) % NUM_BINS;
        ranges_[idx] = static_cast<float>(distance_m);
      }
    }
  }

  void publish_scan()
  {
    auto msg = sensor_msgs::msg::LaserScan();
    msg.header.stamp = this->get_clock()->now();
    msg.header.frame_id = frame_id_;
    msg.angle_min = 0.0;
    msg.angle_max = 2.0 * M_PI;
    msg.angle_increment = (2.0 * M_PI) / NUM_BINS;
    msg.range_min = 0.1;
    msg.range_max = 12.0;
    msg.ranges = ranges_;
    publisher_->publish(msg);
  }

  std::string host_;
  int port_;
  std::string frame_id_;
  int sockfd_ = -1;
  std::vector<uint8_t> buffer_;
  std::vector<float> ranges_;

  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TcpLidarNode>());
  rclcpp::shutdown();
  return 0;
}