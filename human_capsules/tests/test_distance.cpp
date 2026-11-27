#include "DistanceCore.h"
#include <cassert>
int main(){using namespace human_capsules;Query q;
 q.human.push_back({"arm",{0,0,-.5},{0,0,.5},.1,true});
 RobotGeometry r;r.name="sphere";r.body="link";r.link="joint_1";r.shape=std::make_shared<fcl::Sphered>(.1);r.world.translation()=Eigen::Vector3d(1,0,0);q.robot.push_back(r);
 auto s=compute(q);assert(s.ready);assert(std::abs(s.regions[0].distance-.8)<1e-6);assert(s.regions[0].direction[0]>.99);
 q.robot[0].world.translation()=Eigen::Vector3d(.1,0,0);s=compute(q);assert(s.regions[0].intersecting && s.regions[0].distance==0 && !s.regions[0].direction_valid);
 q.human[0].valid=false;assert(!compute(q).ready);
 q.human[0].valid=true;q.stale=true;assert(!compute(q).ready);
}
