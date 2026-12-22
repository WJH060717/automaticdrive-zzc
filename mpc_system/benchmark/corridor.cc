// Standalone numerical experiment, using Apollo 9.0's path subproblem.
#include <cmath>
#include <iostream>
#include <iomanip>
#include "modules/planning/planning_base/math/piecewise_jerk/piecewise_jerk_path_problem.h"
int main() {
  constexpr int n=85;
  constexpr double ds=.25;
  apollo::planning::PiecewiseJerkPathProblem qp(n,ds,{0.,0.,0.});
  std::vector<double> ref;
  for (int i=0;i<n;i++) {
    const double t=std::clamp((i*ds-1.)/12.,0.,1.);
    ref.push_back(2.1*t*t*t*(10.-15.*t+6.*t*t));
  }
  qp.set_x_bounds(-.28,2.38); qp.set_dx_bounds(-.43,.43);
  qp.set_ddx_bounds(-.36,.36); qp.set_dddx_bound(.35);
  qp.set_weight_x(0.); qp.set_weight_dx(.2);
  qp.set_weight_ddx(2.); qp.set_weight_dddx(.5);
  qp.set_x_ref(3.,ref); qp.set_end_state_ref({90.,90.,90.},{2.1,0,0});
  if (!qp.Optimize(5000)) return 2;
  std::cout<<std::setprecision(12)<<"s,x,y,dl,ddl,ref\n";
  for (int i=0;i<n;i++)
    std::cout<<i*ds<<","<<23-i*ds<<","<<-qp.opt_x()[i]<<","<<qp.opt_dx()[i]<<","<<qp.opt_ddx()[i]<<","<<ref[i]<<"\n";
}
