#include "bspline_opt/terminal_constraints.hpp"
#include <iostream>
#include <random>
#include <stdexcept>
#include <cstring>

namespace
{
int checks = 0;
void check(bool ok) { ++checks; if (!ok) throw std::runtime_error("terminal check " + std::to_string(checks)); }
void near(const Eigen::Vector3d& a, const Eigen::Vector3d& b) { check((a-b).norm() < 1e-8); }
template<class F> void throws(F fn)
{
  bool caught = false;
  try { fn(); } catch (const std::exception&) { caught = true; }
  check(caught);
}
}

int main()
{
  using namespace ego_planner;
  try
  {
    check(goalOccupancyReason(0,0)==nullptr);
    check(std::strcmp(goalOccupancyReason(-1,-1),"outside_map")==0);
    check(std::strcmp(goalOccupancyReason(1,1),"occupied")==0);
    check(std::strcmp(goalOccupancyReason(0,1),"inflation_only")==0);
    check(std::strcmp(goalOccupancyReason(0,-1),"outside_map")==0);
    check(std::strcmp(goalOccupancyReason(1,0),"occupied")==0);
    std::mt19937 rng(49017);
    std::uniform_real_distribution<double> value(-2.,2.), interval(.1,2.);
    for (int n = 0; n < 200; ++n)
    {
      const int count = 7 + n % 20;
      Eigen::MatrixXd points(3,count);
      for (int j = 0; j < count; ++j) points.col(j) = Eigen::Vector3d(value(rng),value(rng),value(rng));
      const Eigen::MatrixXd start = points.leftCols(3);
      const Eigen::Vector3d p(value(rng),value(rng),value(rng));
      const Eigen::Vector3d v(value(rng),value(rng),value(rng)), a(value(rng),value(rng),value(rng));
      const double h = interval(rng);
      constrainCubicTerminal(points,h,p,v,a);
      check((points.leftCols(3)-start).norm()==0.);
      // Simulate arbitrary updates to every free optimization variable.
      for (int j = 3; j < count-3; ++j) points.col(j) += Eigen::Vector3d(value(rng),value(rng),value(rng));
      UniformBspline curve(points,3,h);
      const double t = curve.getTimeSum();
      near(curve.evaluateDeBoorT(t),p);
      near(curve.getDerivative().evaluateDeBoorT(t),v);
      near(curve.getDerivative().getDerivative().evaluateDeBoorT(t),a);
      // A refit after time allocation must reapply the desired boundary.
      const double new_h = h * 1.4;
      constrainCubicTerminal(points,new_h,p,Eigen::Vector3d::Zero(),Eigen::Vector3d::Zero());
      UniformBspline stopped(points,3,new_h);
      near(stopped.evaluateDeBoorT(stopped.getTimeSum()),p);
      near(stopped.getDerivative().evaluateDeBoorT(stopped.getTimeSum()),Eigen::Vector3d::Zero());
      near(stopped.getDerivative().getDerivative().evaluateDeBoorT(stopped.getTimeSum()),Eigen::Vector3d::Zero());
    }
    Eigen::MatrixXd line(3,8); line.setZero();
    for (int i=0;i<8;++i) line(0,i)=i*.2;
    UniformBspline curve(line,3,1.);
    check(completeSplineClear(curve,.1,[](const Eigen::Vector3d&){return false;}));
    // Collision only in the last third/at the endpoint must be rejected.
    check(!completeSplineClear(curve,.1,[](const Eigen::Vector3d& p){return p.x() > 1.1;}));
    const Eigen::Vector3d end = curve.evaluateDeBoorT(curve.getTimeSum());
    check(!completeSplineClear(curve,.1,[&end](const Eigen::Vector3d& p){return (p-end).norm()<1e-9;}));
    check(!completeSplineClear(curve,.1,[](const Eigen::Vector3d& p){return p.x()<.3;}));
    check(!completeSplineClear(curve,0.,[](const Eigen::Vector3d&){return false;}));
    check(!completeSplineClear(curve,NAN,[](const Eigen::Vector3d&){return false;}));
    throws([&]{constrainCubicTerminal(line,0.,end,end,end);});
    throws([&]{constrainCubicTerminal(line,1.,Eigen::Vector3d(NAN,0.,0.),end,end);});
    throws([&]{Eigen::MatrixXd small(3,6);small.setZero();constrainCubicTerminal(small,1.,end,end,end);});
    std::cout << checks << " terminal and complete-collision checks passed\n";
  }
  catch (const std::exception& error) { std::cerr << error.what() << '\n'; return 1; }
}
