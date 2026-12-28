#include "SmplLiveInput.h"
#include "PoseSubscriber.h"
#include <iostream>
#include <thread>
#include <chrono>
int main(int argc, char ** argv)
{
  if(argc != 2) return 2;
  SmplLiveInput live; live.configure(argv[1],true);
  smpl_nlf::PoseSubscriber subscriber(std::getenv("SMPL_NLF_ROS_TOPIC"));
  const auto latestPacket = subscriber.latestPacket();
  std::string command;
  while(std::getline(std::cin,command))
  {
    if(command == "quit") break;
    std::this_thread::sleep_for(std::chrono::milliseconds(20)); live.poll(latestPacket());
    std::cout << "{\"fresh\":" << (live.fresh()?"true":"false")
              << ",\"valid\":" << (live.valid?"true":"false")
              << ",\"have_pose\":" << (live.havePose?"true":"false")
              << ",\"sequence\":" << live.sequence << ",\"revision\":" << live.revision
              << ",\"continuity\":" << live.continuity
              << ",\"rejected\":" << live.rejectedFrames << ",\"root_x\":" << live.pose[0] << "}" << std::endl;
  }
}
