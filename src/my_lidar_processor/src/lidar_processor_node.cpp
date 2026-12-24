//Dec 23, 26
//lidar_processor_node.cpp - production
//Notes: Before turn incement changes to +/-6.25 degrees
//
#include <rclcpp/rclcpp.hpp> 
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/char.hpp>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <algorithm>

struct SectorReading {
  float minDist;
  float angleDeg;
};

class LidarProcessorNode : public rclcpp::Node {
public:
  LidarProcessorNode() : Node("my_lidar_processor"), stopSent_(false), lastCmd_('-')
  {
    cmd_pub_ = this->create_publisher<std_msgs::msg::Char>("/robot_cmd", 10);
    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(),
      std::bind(&LidarProcessorNode::scanCallback, this, std::placeholders::_1));
    udp_sock_ = socket(AF_INET, SOCK_DGRAM, 0);
    memset(&hud_addr_, 0, sizeof(hud_addr_));
    hud_addr_.sin_family = AF_INET;
    hud_addr_.sin_port = htons(9999);
    inet_pton(AF_INET, "127.0.0.1", &hud_addr_.sin_addr);
    
    RCLCPP_INFO(this->get_logger(), 
    "LidarProcessorNode ready: Front [-30..30], Left [45..90], Right [-90..-45]");
  }

  ~LidarProcessorNode() { // (not)LidarProcessorNode()
    if (udp_sock_ >= 0) close(udp_sock_);
  }

private:
  const float OBSTACLE_THRESH_M = 0.30f; // 30 cm front trigger
  const float MIN_VALID_M       = 0.14f; // Ignore self-hits inside 14 cm

  void sendCmd(char c) {
    lastCmd_ = c;
    std_msgs::msg::Char msg;
    msg.data = c;
    //Sends to 'sub_ = ' in serial_bridge_node.cpp
    cmd_pub_->publish(msg); //Sends to serial_bridge_node
  }

  void sendHudTelemetry(float front, float left, float right, const char* status) {
    if (udp_sock_ < 0) return;
    char buf[256];
    int len = snprintf(buf, sizeof(buf),
      "{\"front\":%.2f,\"left\":%.2f,\"right\":%.2f,\"cmd\":\"%c\",\"status\":\"%s\"}",
      front, left, right, lastCmd_, status);
    if (len > 0) {
      sendto(udp_sock_, buf, len, 0, (struct sockaddr*)&hud_addr_, sizeof(hud_addr_));
    }
  }

  SectorReading analyzeSector(const sensor_msgs::msg::LaserScan::SharedPtr& scan,
  float minDeg, float maxDeg)
  {
    SectorReading res{25.0f, 0.0f};
    int count = static_cast<int>(scan->ranges.size());

    for (int i = 0; i < count; ++i) {
      float r = scan->ranges[i];
      if (!std::isfinite(r) || r < MIN_VALID_M || r > scan->range_max) continue;

      float angleRad = scan->angle_min + i * scan->angle_increment;
      float normDeg  = angleRad * 180.0f / static_cast<float>(M_PI);
      
      while (normDeg >  180.0f) normDeg -= 360.0f;
      while (normDeg <= -180.0f) normDeg += 360.0f;

      if (normDeg >= minDeg && normDeg <= maxDeg) {
        if (r < res.minDist) {
          res.minDist  = r; //a new minDist is assigned
          res.angleDeg = normDeg;
        }
      }
    }
    return res;
  }

  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr scan) {  
    SectorReading front = analyzeSector(scan, -30.0f,  30.0f);
    SectorReading left  = analyzeSector(scan,  45.0f,  90.0f);
    SectorReading right = analyzeSector(scan, -90.0f, -45.0f);

    if (front.minDist <= OBSTACLE_THRESH_M) {
      bool goRight = (right.minDist >= left.minDist);

      if (!stopSent_) {
        sendCmd(goRight ? 'R' : 'L'); // 'R' -> "24415555144\n", 'L' -> "25514444155\n"
        stopSent_ = true;
      }

      sendHudTelemetry(front.minDist, left.minDist, right.minDist,
        goRight ? "DETOUR RIGHT (24415555144)" : "DETOUR LEFT (25514444155)");
    } else {
      if (stopSent_) {
        sendCmd('C'); // Notify ATmega2560 that front cone is clear (> 30 cm)
        stopSent_ = false;
      }
      sendHudTelemetry(front.minDist, left.minDist, right.minDist, "CLEAR / MONITORING");
    }
  }

  bool stopSent_;
  char lastCmd_;
  int udp_sock_;
  struct sockaddr_in hud_addr_;
  rclcpp::Publisher<std_msgs::msg::Char>::SharedPtr cmd_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LidarProcessorNode>());
  rclcpp::shutdown();
  return 0;
}
