#include "SmplhBridge.h"
#include "PoseSubscriber.h"
#include <chrono>
#include <iostream>
#include <thread>
int main(int argc,char ** argv)
{
  if(argc != 2) return 2;
  char error[2048]{};
  mjModel * model=mj_loadXML(argv[1],nullptr,error,sizeof(error));
  if(!model) { std::cerr << error; return 3; }
  mjData * data=mj_makeData(model);
  try
  {
    SmplhBridge bridge;
    smpl_nlf::PoseSubscriber subscriber(std::getenv("SMPL_NLF_ROS_TOPIC"));
    const auto latestPacket = subscriber.latestPacket();
    const int root=mj_name2id(model,mjOBJ_JOINT,"smplh_root");
    mju_zero(data->qpos+model->jnt_qposadr[root],7);data->qpos[model->jnt_qposadr[root]+3]=1;
    std::string command;
    while(std::getline(std::cin,command))
    {
      if(command=="quit") break;
      std::this_thread::sleep_for(std::chrono::milliseconds(25));
      data->time+=command=="advance" ? .3 : .01;bridge.update(model,data,latestPacket());
      const auto & input = bridge.liveInput();
      const auto velocity = bridge.skeletonVelocitySample();
      const int geom=mj_name2id(model,mjOBJ_GEOM,"smplh_surface");
      // Reproduce an independent forward-kinematics update from a measured robot pose.
      mj_forward(model,data);
      bridge.restoreSurfacePose(data);
      const int surfaceBody=model->geom_bodyid[geom];
      for(int k=0;k<3;++k)
        if(std::abs(data->geom_xpos[3*geom+k]-data->xpos[3*surfaceBody+k])>1e-9)
          throw std::runtime_error("Live mesh translation changed after forward kinematics");
      for(int k=0;k<9;++k)
        if(std::abs(data->geom_xmat[9*geom+k]-data->xmat[9*surfaceBody+k])>1e-9)
          throw std::runtime_error("Live mesh orientation changed after forward kinematics");
      const int vertex=model->mesh_vertadr[model->geom_dataid[geom]];
      const double vx = velocity.previous ? (velocity.current[0] - velocity.previous[0]) / velocity.period : 0;
      std::cout << "{\"held\":" << (bridge.humanPoseHeld()?"true":"false")
                << ",\"velocity_valid\":" << (velocity.previous?"true":"false") << ",\"velocity_x\":" << vx
                << ",\"ready\":" << (bridge.skeletonPoseAcquired() && bridge.skeletonPoseFresh()?"true":"false")
                << ",\"frame\":" << input.poseRevision
                << ",\"alpha\":" << model->geom_rgba[4*geom+3] << ",\"vertex0\":[";
      for(int k=0;k<3;++k) { if(k) std::cout << ','; std::cout << model->mesh_vert[3*vertex+k]; }
      std::cout << "],\"joints\":[";
      for(int joint=0;joint<24;++joint)
      {
        const auto name="smplh_body_"+std::to_string(joint);
        const int body=mj_name2id(model,mjOBJ_BODY,name.c_str());
        for(int k=0;k<3;++k) { if(joint || k) std::cout << ','; std::cout << data->xpos[3*body+k]; }
      }
      std::cout << "]}" << std::endl;
    }
  }
  catch(const std::exception & e) { std::cerr << e.what(); return 1; }
  mj_deleteData(data);mj_deleteModel(model);
}
