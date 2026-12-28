// Headless native bridge validation. No controller or physical robot connection.
#include "SmplhBridge.h"
#include <chrono>
#include <iostream>
#include <thread>

int main(int argc, char ** argv)
{
  if(argc < 2 || argc > 3) return 2;
  std::cout << std::unitbuf;
  char error[2048] = {};
  mjModel * model = mj_loadXML(argv[1], nullptr, error, sizeof(error));
  if(!model) { std::cerr << error << '\n'; return 3; }
  mjData * data = mj_makeData(model);
  try
  {
    SmplhBridge bridge;
    // Restore identity scene placement before the bridge initializes.
    const int root = mj_name2id(model, mjOBJ_JOINT, "smplh_root");
    mju_zero(data->qpos + model->jnt_qposadr[root], 7);
    data->qpos[model->jnt_qposadr[root] + 3] = 1;
    struct Sample { double time; int frame; bool ready; };
    std::vector<Sample> samples = {{0.,0,true},{.10,2,true},{.22,4,false},{.26,5,false},{.55,7,true},{0.,0,true}};
    if(argc == 3)
    {
      samples.clear(); std::ifstream schedule(argv[2]);
      if(!schedule) throw std::runtime_error("Cannot open replay validation schedule");
      double time; int frame, ready;
      while(schedule >> time >> frame >> ready) samples.push_back({time, frame, ready != 0});
      if(samples.empty()) throw std::runtime_error("Empty replay validation schedule");
    }
    for(const auto & sample : samples)
    {
      const double time = sample.time;
      data->time = time;
      bridge.update(model, data);
      const bool ready = bridge.skeletonPoseAcquired() && bridge.skeletonPoseFresh();
      std::cout << time << ',' << ready << ',' << bridge.skeletonFrame() << '\n';
      if(sample.ready != ready) throw std::runtime_error("Playback readiness differs from the schedule");
      if(ready && bridge.skeletonFrame() != static_cast<uint32_t>(sample.frame))
        throw std::runtime_error("Playback frame differs from the schedule");
      for(int joint = 1; joint <= 7; ++joint)
      {
        const auto name = "kinova_joint_" + std::to_string(joint);
        const int id = mj_name2id(model, mjOBJ_JOINT, name.c_str());
        if(data->qpos[model->jnt_qposadr[id]] != 0) throw std::runtime_error("Kinova moved");
      }
    }
    // A filtered free-root pose must be transformed by the same scene
    // placement as a raw pose, including both translation and rotation.
    const int surface = mj_name2id(model, mjOBJ_GEOM, "smplh_surface");
    const int body = model->geom_bodyid[surface];
    const double half = std::sqrt(.5);
    mjtNum translation[] = {4., 5., 6.};
    mjtNum rotation[] = {half, 0., 0., half};
    mju_copy3(model->body_pos + 3*body, translation);
    mju_copy4(model->body_quat + 4*body, rotation);
    mjtNum filteredRoot[] = {1., 2., 3., half, half, 0., 0.};
    bridge.placeRoot(model, filteredRoot);
    const mjtNum expected[] = {2., 6., 9., .5, .5, .5, .5};
    for(size_t k = 0; k < 7; ++k)
      if(std::abs(filteredRoot[k]-expected[k]) > 1e-9)
        throw std::runtime_error("Filtered root scene placement failed");

  }
  catch(const std::exception & e)
  {
    std::cerr << e.what() << '\n'; mj_deleteData(data); mj_deleteModel(model); return 1;
  }
  mj_deleteData(data); mj_deleteModel(model);
}
