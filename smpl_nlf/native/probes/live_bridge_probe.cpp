#include "SmplhBridge.h"
#include <chrono>
#include <iostream>
#include <thread>
struct MeshControllerConfig
{
  bool has(const char * key) const { return std::string(key)=="SSMPFL"; }
  struct Safety
  {
    void operator()(const char * key,std::string & value) const
    { if(std::string(key)=="SeparationGeometry") value="mesh"; }
    void operator()(const char * key,double & value) const
    { if(std::string(key)=="MaxSampleAgeSeconds") value=.25; }
  };
  Safety operator()(const char *) const { return {}; }
};
int main(int argc,char ** argv)
{
  if(argc != 2 && (argc != 3 || std::string(argv[2]) != "mesh")) return 2;
  char error[2048]{};
  mjModel * model=mj_loadXML(argv[1],nullptr,error,sizeof(error));
  if(!model) { std::cerr << error; return 3; }
  mjData * data=mj_makeData(model);
  try
  {
    SmplhBridge bridge;
    if(argc == 3) bridge.configureDistanceGeometry(MeshControllerConfig{});
    const int root=mj_name2id(model,mjOBJ_JOINT,"smplh_root");
    mju_zero(data->qpos+model->jnt_qposadr[root],7);data->qpos[model->jnt_qposadr[root]+3]=1;
    std::string command;
    while(std::getline(std::cin,command))
    {
      if(command=="quit") break;
      std::this_thread::sleep_for(std::chrono::milliseconds(25));
      data->time+=command=="advance" ? .3 : .01;bridge.update(model,data);
      auto sample=bridge.snapshot();
      const auto visual=bridge.visualSnapshot();
      const int geom=mj_name2id(model,mjOBJ_GEOM,"smplh_surface");
      const int vertex=model->mesh_vertadr[model->geom_dataid[geom]];
      size_t velocityValid = 0;
      for(const auto & region : sample.regions) if(region.human_velocity_valid) ++velocityValid;
      const double vx = velocityValid ? sample.regions.front().human_velocity[0] : 0;
      std::cout << "{\"geometry_ready\":" << (visual.ready?"true":"false")
                << ",\"distance_geometry\":\"" << bridge.distanceGeometry() << "\""
                << ",\"distance_total_pairs\":" << sample.total_pairs
                << ",\"distance_sequence\":" << sample.sequence
                << ",\"distance_age_s\":" << data->time-sample.sample_simulation_time
                << ",\"distance_query_s\":" << sample.worker_duration_seconds
                << ",\"held\":" << (bridge.humanPoseHeld()?"true":"false")
                << ",\"velocity_valid_pairs\":" << velocityValid << ",\"velocity_x\":" << vx << ",\"ready\":" << (sample.ready?"true":"false")
                << ",\"frame\":" << sample.motion_frame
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
