#include "SmplLiveInput.h"
#include <iostream>
#include <thread>
#include <chrono>
int main(int argc, char ** argv)
{
  if(argc != 2) return 2;
  SmplLiveInput live; live.configure(argv[1],true);
  std::string command;
  while(std::getline(std::cin,command))
  {
    if(command == "quit") break;
    std::this_thread::sleep_for(std::chrono::milliseconds(20)); live.poll();
    std::cout << "{\"fresh\":" << (live.fresh()?"true":"false")
              << ",\"valid\":" << (live.valid?"true":"false")
              << ",\"have_pose\":" << (live.havePose?"true":"false")
              << ",\"sequence\":" << live.sequence << ",\"revision\":" << live.revision
              << ",\"rejected\":" << live.rejectedFrames << ",\"root_x\":" << live.pose[0] << "}" << std::endl;
  }
}
