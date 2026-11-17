#include "aims_longitudinal_control/control.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
using namespace aims_longitudinal_control;
int main() {
  Config legacy;
  Reference r{1,10.,.02,10.1,5.4,1.};
  assert(!valid_reference(r,legacy));
  Config uncapped=legacy;uncapped.reference_speed_cap=false;
  uncapped.validate();assert(uncapped.identity()!=legacy.identity());
  auto wire=canonical_reference(r,uncapped);
  auto sample=reference_sample(wire,10.01,uncapped);
  assert(sample.valid && sample.speed>5.4 && sample.acceleration>0.);
  auto current=control(uncapped,sample,5.2);
  assert(std::isfinite(current.current));
  assert(current.current>=uncapped.current_min && current.current<=uncapped.current_max);
  r.speed=4.99;r.acceleration=1.;
  assert(!valid_reference(r,legacy));
  assert(valid_reference(canonical_reference(r,uncapped),uncapped));
  assert(!reference_sample(wire,10.11,uncapped).valid);
  r.speed=0.;r.acceleration=-1.;assert(!valid_reference(r,uncapped));
  // The existing turn compensation uses the same 5 m/s gain-scheduling input.
  uncapped.steering_compensation_enabled=true;
  ReferenceSample fixed{5.4,0.,true,""};
  assert(control(uncapped,fixed,5.,0.,false,.2).steering==control(uncapped,fixed,8.,0.,false,.2).steering);
  Config larger=legacy;larger.max_speed=6.;larger.validate();
  assert(valid_reference(wire,larger));
  std::cout<<"uncapped mode4 reference sampling and current control PASS\n";
}
