#pragma once
#include "DistanceCore.h"
#include <mc_rbdyn/Robot.h>
namespace human_capsules {
// Geometry is configured once, independently of the pose source. Each local
// transform is expressed in the named mc_rtc body frame, not a simulator frame.
struct BodyGeometry {RobotGeometry geometry;Eigen::Isometry3d body_from_geometry=Eigen::Isometry3d::Identity();};
inline std::vector<RobotGeometry> robotSnapshot(const mc_rbdyn::Robot &robot,const std::vector<BodyGeometry> &profile) {
 std::vector<RobotGeometry> output;
 for(const auto &entry:profile) {
  auto geometry=entry.geometry;
  const auto &pose=robot.bodyPosW(geometry.body);
  Eigen::Isometry3d world_from_body=Eigen::Isometry3d::Identity();
  world_from_body.linear()=pose.rotation().transpose();world_from_body.translation()=pose.translation();
  geometry.world=world_from_body*entry.body_from_geometry;output.push_back(std::move(geometry));
 }
 return output;
}
}
