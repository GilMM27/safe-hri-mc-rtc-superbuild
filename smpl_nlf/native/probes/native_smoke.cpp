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
    std::ofstream pairs;
    if(const char * path = std::getenv("SMPL_VALIDATION_DISTANCES"))
    {
      pairs.open(path); pairs << "time,frame,region,link,distance,hx,hy,hz,rx,ry,rz\n";
    }
    for(const auto & sample : samples)
    {
      const double time = sample.time;
      data->time = time;
      bridge.update(model, data);
      // Wait for this frame's asynchronous query while keeping the robot fixed.
      for(int wait = 0; wait < 12000; ++wait)
      {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        if(bridge.snapshot().ready && bridge.snapshot().motion_frame == static_cast<uint32_t>(sample.frame)) break;
        if(!sample.ready) break;
      }
      const auto snapshot = bridge.snapshot();
      std::cout << time << ',' << snapshot.ready << ',' << snapshot.motion_frame << ','
                << snapshot.regions.size() << ',' << snapshot.worker_duration_seconds;
      double minimum = std::numeric_limits<double>::infinity();
      for(const auto & region : snapshot.regions)
      {
        if(!std::isfinite(region.distance)) throw std::runtime_error("Nonfinite distance");
        minimum = std::min(minimum, region.distance);
        if(snapshot.ready && region.closest_points_valid && !region.intersecting)
        {
          double squared = 0;
          for(int k = 0; k < 3; ++k) squared += std::pow(region.human_point[k]-region.robot_point[k],2);
          if(std::abs(std::sqrt(squared)-region.distance) > 1e-5)
            throw std::runtime_error("Closest points and separation distance disagree");
        }
        if(pairs && snapshot.ready)
        {
          pairs << time << ',' << snapshot.motion_frame << ',' << region.region << ',' << region.link << ',' << region.distance;
          for(double value : region.human_point) pairs << ',' << value;
          for(double value : region.robot_point) pairs << ',' << value;
          pairs << '\n';
        }
      }
      std::cout << ',' << minimum << '\n';
      if(!sample.ready && snapshot.ready) throw std::runtime_error("Gap distance was available");
      if(sample.ready && !snapshot.ready) throw std::runtime_error("Available frame has no distance: " + snapshot.error);
      if(sample.ready && snapshot.motion_frame != static_cast<uint32_t>(sample.frame)) throw std::runtime_error("Snapshot did not match the scheduled observation");
      for(int joint = 1; joint <= 7; ++joint)
      {
        const auto name = "kinova_joint_" + std::to_string(joint);
        const int id = mj_name2id(model, mjOBJ_JOINT, name.c_str());
        if(data->qpos[model->jnt_qposadr[id]] != 0) throw std::runtime_error("Kinova moved");
      }
    }
  }
  catch(const std::exception & e)
  {
    std::cerr << e.what() << '\n'; mj_deleteData(data); mj_deleteModel(model); return 1;
  }
  mj_deleteData(data); mj_deleteModel(model);
}
