#pragma once
#include <fcl/fcl.h>
#include <human_robot_distance_api/DistanceSnapshot.h>
#include <Eigen/Geometry>
#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <condition_variable>
#include <thread>

namespace human_capsules {
struct Capsule { std::string region; Eigen::Vector3d a,b; double radius=0; bool valid=false; };
struct RobotGeometry {
 std::string name,body,link;
 std::shared_ptr<fcl::CollisionGeometryd> shape;
 Eigen::Isometry3d world=Eigen::Isometry3d::Identity();
};
struct Query { uint64_t sequence=0; double time=0; bool stale=false; std::vector<Capsule> human; std::vector<RobotGeometry> robot; };
inline std::array<double,3> array(const Eigen::Vector3d &p) {return {p.x(),p.y(),p.z()};}
inline human_robot_distance::Snapshot compute(const Query &q) {
 auto start=std::chrono::steady_clock::now();
 human_robot_distance::Snapshot out;out.sequence=q.sequence;out.sample_simulation_time=q.time;
 out.ready=!q.stale && !q.human.empty() && !q.robot.empty();out.total_pairs=q.human.size()*q.robot.size();
 for(const auto &h:q.human) {
  if(!h.valid || !h.a.allFinite() || !h.b.allFinite() || !std::isfinite(h.radius) || h.radius<=0) {out.ready=false;out.error="invalid or unavailable human region";continue;}
  const Eigen::Vector3d delta=h.b-h.a;
  auto shape=std::make_shared<fcl::Capsuled>(h.radius,delta.norm());
  Eigen::Isometry3d pose=Eigen::Isometry3d::Identity();pose.translation()=(h.a+h.b)/2;
  if(delta.norm()>1e-10) pose.linear()=Eigen::Quaterniond::FromTwoVectors(Eigen::Vector3d::UnitZ(),delta).toRotationMatrix();
  fcl::CollisionObjectd human(shape,pose);
  for(const auto &r:q.robot) {
   if(!r.shape || !r.world.matrix().allFinite()) {out.ready=false;out.error="invalid robot geometry";continue;}
   fcl::CollisionObjectd robot(r.shape,r.world);
   human_robot_distance::RegionDistance sample; sample.region=h.region;sample.link=r.link;sample.robot_body=r.body;sample.robot_geometry=r.name;
   fcl::CollisionResultd collision;fcl::CollisionRequestd cr;
   sample.intersecting=fcl::collide(&human,&robot,cr,collision)>0;
   if(!sample.intersecting) {
    fcl::DistanceRequestd request(true);request.gjk_solver_type=fcl::GST_LIBCCD;
    fcl::DistanceResultd result;fcl::distance(&human,&robot,request,result);
    sample.distance=std::max(0.,result.min_distance);
    sample.human_point=array(result.nearest_points[0]);sample.robot_point=array(result.nearest_points[1]);
    Eigen::Vector3d separation=result.nearest_points[1]-result.nearest_points[0];
    sample.closest_points_valid=result.nearest_points[0].allFinite() && result.nearest_points[1].allFinite();
    sample.direction_valid=sample.closest_points_valid && separation.norm()>1e-9;
    if(sample.direction_valid) sample.direction=array(separation.normalized());
   }
   ++out.queried_pairs;out.regions.push_back(sample);
  }
 }
 out.worker_duration_seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();return out;
}
class Worker {
 std::mutex mutex;std::condition_variable cv;bool stop=false;std::optional<Query> pending;std::optional<human_robot_distance::Snapshot> result;
 std::thread thread;
public:
 Worker():thread([this]{for(;;){ Query q;{std::unique_lock<std::mutex> lock(mutex);cv.wait(lock,[this]{return stop||pending.has_value();});if(stop)return;q=std::move(*pending);pending.reset();}
 auto output=compute(q);{std::lock_guard<std::mutex> lock(mutex);result=std::move(output);}}}){}
 ~Worker(){{std::lock_guard<std::mutex> lock(mutex);stop=true;}cv.notify_one();thread.join();}
 void submit(Query q){{std::lock_guard<std::mutex> lock(mutex);pending=std::move(q);}cv.notify_one();}
 std::optional<human_robot_distance::Snapshot> latest(){std::lock_guard<std::mutex> lock(mutex);return result;}
};
}
