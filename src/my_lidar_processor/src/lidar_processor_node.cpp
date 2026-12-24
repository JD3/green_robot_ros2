// lidar_processor_node.cpp - Stop & Wait Indefinitely via 'D' Interrupt
// Dec 24, 26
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
  static constexpr int OA_CLEAR           = 0;
  static constexpr int OA_STOP_UNTIL_GONE = 1;

  LidarProcessorNode()
  : Node("my_lidar_processor"), obstacleStatus_(OA_CLEAR), clearFrames_(0), lastCmd_('-')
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
      "LidarProcessorNode ready: OA_STOP_UNTIL_GONE ('D' stop <= 0.30m, '1' resume > 0.45m x 5 scans)");
  }

  ~LidarProcessorNode() {
    if (udp_sock_ >= 0) close(udp_sock_);
  }

private:
  const float OBSTACLE_THRESH_M = 0.43f; // 43 cm front trigger
  const float CLEAR_HYST_M      = 0.45f; // 45 cm clear threshold
  const int   CLEAR_FRAMES_REQ  = 5;     // Require 5 consecutive clear scans (~0.5s)
  const float MIN_VALID_M       = 0.14f; // Ignore self-hits inside 14 cm

  void sendCmd(char c) {
    lastCmd_ = c;
    std_msgs::msg::Char msg;
    msg.data = c;
    cmd_pub_->publish(msg);
  }

  void sendHudTelemetry(float front, float left, float right, const char* status) {
    if (udp_sock_ < 0) return;
    char buf[256];
    int len = snprintf(buf, sizeof(buf),
      "{\"front\":%.2f,\"left\":%.2f,\"right\":%.2f,\"state\":%d,\"cmd\":\"%c\",\"status\":\"%s\"}",
      front, left, right, obstacleStatus_, lastCmd_, status);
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
          res.minDist  = r;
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

    if (obstacleStatus_ == OA_CLEAR) {
      if (front.minDist <= OBSTACLE_THRESH_M) {
        sendCmd('D');
        obstacleStatus_ = OA_STOP_UNTIL_GONE;
        clearFrames_ = 0;
        RCLCPP_INFO(this->get_logger(),
          "OBSTACLE DETECTED (front=%.2fm) -> Sent 'D' (OA_STOP_UNTIL_GONE)", front.minDist);
        sendHudTelemetry(front.minDist, left.minDist, right.minDist, "STOPPED ('D') - WAITING FOR CLEAR");
      } else {
        sendHudTelemetry(front.minDist, left.minDist, right.minDist, "CLEAR / MONITORING");
      }
    }
    else if (obstacleStatus_ == OA_STOP_UNTIL_GONE) {
      if (front.minDist > CLEAR_HYST_M) {
        clearFrames_++;
        if (clearFrames_ >= CLEAR_FRAMES_REQ) {
          sendCmd('1');
          obstacleStatus_ = OA_CLEAR;
          clearFrames_ = 0;
          RCLCPP_INFO(this->get_logger(),
            "PATH CLEAR (front=%.2fm) -> Sent '1' (RESUMING)", front.minDist);
        }
      } else {
        clearFrames_ = 0;
      }
      sendHudTelemetry(front.minDist, left.minDist, right.minDist,
        (obstacleStatus_ == OA_CLEAR) ? "PATH CLEAR - RESUMING" : "STOPPED ('D') - WAITING FOR CLEAR");
    }
  }

  int obstacleStatus_;
  int clearFrames_;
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
