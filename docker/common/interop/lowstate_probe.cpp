// Interop probe: publishes a SYNTHETIC unitree_hg LowState_ (robot *state*, not a command) on
// DDS domain 1 so a ROS 2 node (Jazzy or Humble) can verify it receives /lowstate.
// Safety: refuses domain 0 (real robots) and never creates a LowCmd publisher.
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>

#include <chrono>
#include <cstdlib>
#include <iostream>
#include <thread>

using unitree::robot::ChannelFactory;
using unitree::robot::ChannelPublisher;

int main(int argc, char** argv) {
  const int domain = argc > 1 ? std::atoi(argv[1]) : 1;
  const int count = argc > 2 ? std::atoi(argv[2]) : 100;
  if (domain == 0) {
    std::cerr << "refusing DDS domain 0 (real-robot domain); simulation uses 1\n";
    return 2;
  }
  // Empty interface → CycloneDDS uses CYCLONEDDS_URI (container loopback config).
  ChannelFactory::Instance()->Init(domain, "");
  ChannelPublisher<unitree_hg::msg::dds_::LowState_> pub("rt/lowstate");
  pub.InitChannel();

  unitree_hg::msg::dds_::LowState_ msg{};
  for (int i = 1; i <= count; ++i) {
    msg.tick(static_cast<uint32_t>(i));
    msg.mode_machine(42);  // marker value checked by the ROS 2 subscriber
    pub.Write(msg);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  std::cout << "published " << count << " synthetic LowState_ samples on domain " << domain << "\n";
  return 0;
}
