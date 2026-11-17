#include "aims_longitudinal_control/control.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
using namespace aims_longitudinal_control;
int main() {
  Config uncapped;
  // The generator keeps the historical model ID while paired messages use the uncapped ID.
  assert(uncapped.model_identity()=="bc_pd_v1-bda11df32faac175");
  assert(uncapped.identity()=="bc_pd_v1-87f74f5c1968020e");
  Reference r{1,10.,.02,10.1,5.4,1.};
  uncapped.validate();assert(valid_reference(r,uncapped));
  auto wire=canonical_reference(r,uncapped);
  auto sample=reference_sample(wire,10.01,uncapped);
  assert(sample.valid && sample.speed>5.4 && sample.acceleration>0.);
  auto current=control(uncapped,sample,5.2);
  assert(std::isfinite(current.current));
  assert(current.current>=uncapped.current_min && current.current<=uncapped.current_max);
  r.speed=4.99;r.acceleration=1.;
  assert(valid_reference(r,uncapped));
  assert(valid_reference(canonical_reference(r,uncapped),uncapped));
  assert(!reference_sample(wire,10.11,uncapped).valid);
  r.speed=0.;r.acceleration=-1.;assert(!valid_reference(r,uncapped));
  // The existing turn compensation uses the same 5 m/s gain-scheduling input.
  uncapped.steering_compensation_enabled=true;
  assert(uncapped.model_identity()=="bc_pd_v1-278d4401af883855");
  assert(uncapped.identity()=="bc_pd_v1-d507a8996d786a6e");
  ReferenceSample fixed{5.4,0.,true,""};
  assert(control(uncapped,fixed,5.,0.,false,.2).steering==control(uncapped,fixed,8.,0.,false,.2).steering);
  Config larger=uncapped;larger.max_speed=6.;larger.validate();
  assert(valid_reference(wire,larger));
  std::cout<<"uncapped mode4 reference sampling and current control PASS\n";
}
