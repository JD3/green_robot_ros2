#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/char.hpp>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <cstring>
#include <string>

static int openSerialPort(const char* dev) {
  int fd = open(dev, O_RDWR | O_NOCTTY | O_SYNC);
  if (fd < 0) return -1;

  struct termios tty{};
  tcgetattr(fd, &tty);
  cfsetospeed(&tty, B9600);
  cfsetispeed(&tty, B9600);
  tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
  tty.c_cflag |= (CLOCAL | CREAD);
  tty.c_cflag &= ~(PARENB | PARODD | CSTOPB | CRTSCTS);
  tty.c_iflag &= ~(IXON | IXOFF | IXANY | IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);
  tty.c_lflag = 0;
  tty.c_oflag = 0;
  tty.c_cc[VMIN]  = 0;
  tty.c_cc[VTIME] = 0;
  tcsetattr(fd, TCSANOW, &tty);
  tcflush(fd, TCIOFLUSH);
  return fd;
}

class SerialBridgeNode : public rclcpp::Node {
public:
  // In constructor initializer list:
  //SerialBridgeNode() : Node("my_serial_bridge"), waitingForAck_(false), pendingSeq_("2441555144\n") {  
  SerialBridgeNode() : Node("my_serial_bridge"), waitingForAck_(false), pendingSeq_("24444444415555555555555555144444444\n") {

    fd_ = openSerialPort("/dev/serial0");
    if (fd_ < 0) {
      RCLCPP_ERROR(this->get_logger(), "Failed to open /dev/serial0: %s", strerror(errno));
    } else {
      RCLCPP_INFO(this->get_logger(), "SerialBridge ready on /dev/serial0 (Dynamic L/R macros)");
    }

    sub_ = this->create_subscription<std_msgs::msg::Char>(
      "/robot_cmd", 10,
      std::bind(&SerialBridgeNode::cmdCallback, this, std::placeholders::_1));

    rx_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(20),
      std::bind(&SerialBridgeNode::pollSerialRx, this));
  }

  ~SerialBridgeNode() {
    if (fd_ >= 0) close(fd_);
  }

private:
  void cmdCallback(const std_msgs::msg::Char::SharedPtr msg) {
    if (fd_ < 0) return;
    char c = static_cast<char>(msg->data);

    if (c == 'R' || c == 'L') {
      if (waitingForAck_) return; // Ignore duplicate triggers while waiting for 'A'

      //pendingSeq_ = (c == 'R') ? "24415555144\n" : "25514444155\n";
      // Inside cmdCallback when (c == 'R' || c == 'L'):
      pendingSeq_ = (c == 'R') ? "24444444415555555555555555144444444\n" : "25555555514444444444444444155555555\n";
      char trigger = 'D';
      write(fd_, &trigger, 1);
      waitingForAck_ = true;
      RCLCPP_INFO(this->get_logger(), "TX Serial3 -> 'D' (Queued %s detour)", (c == 'R') ? "RIGHT" : "LEFT");
    } else {
      if (c == 'C') waitingForAck_ = false;
      write(fd_, &c, 1);
      RCLCPP_INFO(this->get_logger(), "TX Serial3 -> '%c'", c);
    }
  }

  void pollSerialRx() {
    if (fd_ < 0) return;
    char rx = 0;
    while (read(fd_, &rx, 1) > 0) {
      if (rx == 'A') {
        RCLCPP_INFO(this->get_logger(), "RX Serial3 <- 'A' (Ack received)");
        if (waitingForAck_) {
          waitingForAck_ = false;
          write(fd_, pendingSeq_.c_str(), pendingSeq_.size());
          RCLCPP_INFO(this->get_logger(), "TX Avoidance String -> %s", pendingSeq_.c_str());
        }
      }
    }
  }

  int fd_;
  bool waitingForAck_;
  std::string pendingSeq_;
  rclcpp::Subscription<std_msgs::msg::Char>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr rx_timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SerialBridgeNode>());
  rclcpp::shutdown();
  return 0;
}
