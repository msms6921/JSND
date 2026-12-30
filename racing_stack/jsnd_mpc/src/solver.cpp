#include "ocp.hpp"
#include <chrono>
#include <stdexcept>
#include <tuple>
#include <vector>
#include <limits>
#include <pybind11/pybind11.h>
#include <pybind11/eigen.h>

namespace py = pybind11;
namespace jsnd {
using Matrix = Eigen::MatrixXd;
using Vector = Eigen::VectorXd;
using Clock = std::chrono::steady_clock;
using Reference = Eigen::Matrix<double, Eigen::Dynamic, 8>;

struct Trajectory {
  Matrix states;
  Vector controls;
  double cost=0, peak=0;
  explicit Trajectory(int n) : states(n+1,7), controls(2*n) {}
};

class Solver {
  const Vehicle p;
  const Vector dt;
  const int n;
  const double vmax, steer, rate, amin, amax, da, dw, substep, friction;
  const double lag, contour, heading, speed, terminal, progress, coupling;
  const double half_width, half_length;
  const Input effort, change;
  Ocp ocp;
  Clock::time_point deadline;

  void check_time() const {
    if (Clock::now() > deadline) throw std::runtime_error("solver timeout");
  }

  // Vehicle-level friction circle at shooting nodes. Use sum of absolute
  // lateral forces so opposing axle forces cannot hide lateral demand.
  double lateral_accel(const State& x) const {
    const auto f=forces(x,p);
    return f.weight*(std::abs(f.front)+std::abs(f.rear))/p.m;
  }

  bool rollout(Trajectory& t, const State& x0, const Vector& request,
               const Input& previous, bool stabilize=false, const Reference* guide=nullptr,
               double lookahead=0., double merge_speed=0.) const {
    State x=x0;
    double distance=0.;
    t.states.row(0)=x;
    t.peak=0;
    const double radius=friction*p.mu*9.81;
    for (int i=0; i<n; ++i) {
      check_time();
      const double h=dt[i], ay=lateral_accel(x);
      if (ay>radius) return false;
      const double capacity=std::sqrt(std::max(0.,radius*radius-ay*ay));
      double lo=std::max(amin,-capacity), hi=std::min(amax,capacity);
      double left=std::max(-rate,(-steer-x[6])/h), right=std::min(rate,(steer-x[6])/h);
      if (i==0) {
        lo=std::max(lo,previous[0]-da);
        hi=std::min(hi,previous[0]+da);
        left=std::max(left,previous[1]-dw);
        right=std::min(right,previous[1]+dw);
      }
      if (lo>hi || left>right) return false;
      Input demand=request.segment<2>(3*i);
      if (guide) {
        const auto target=sample(*guide,distance+lookahead);
        const double dx=target[0]-x[0], dy=target[1]-x[1];
        const double forward=std::cos(x[2])*dx+std::sin(x[2])*dy;
        const double lateral=-std::sin(x[2])*dx+std::cos(x[2])*dy;
        if (forward<=0.) return false;
        const double angle=std::atan2(2.*(p.lf+p.lr)*lateral, dx*dx+dy*dy);
        const double cap=std::min(merge_speed,sample(*guide,distance)[3]);
        demand << (cap-x[3])/std::max(.18,h), (angle-x[6])/std::max(.12,h);
      }
      // Stabilize the nonlinear rollout around the multiple-shooting solution.
      // The first move is unchanged. Future controls correct integration drift
      // using only predicted state errors in the QP vehicle frame.
      if(stabilize && i>0) {
        X target=ocp.state(i);
        if(!target.allFinite()) return false;
        const double lateral=(target[1]-x[1])*std::cos(target[2])
                            -(target[0]-x[0])*std::sin(target[2]);
        const double correction=.85*lateral+.95*(target[2]-x[2])+target[6]-x[6];
        demand[1]+=correction/std::max(.12,h);
        demand[0]+=3.*(target[3]-x[3]);
      }
      Input u(std::clamp(demand[0],lo,hi), std::clamp(demand[1],left,right));
      // Enforce the next speed bound by adjusting the input, never by
      // clamping the integrated state. A curved trajectory also loses speed.
      u[0]=std::clamp(u[0], std::clamp(-x[3]/h,lo,hi),
                     std::clamp((vmax-x[3])/h,lo,hi));
      State next=step(x,u,h,p,substep);
      for (int k=0; k<3 && (next[3]<-1e-8 || next[3]>vmax+1e-8); ++k) {
        const double target=next[3]<0 ? 1e-6 : vmax-1e-6;
        u[0]=std::clamp(u[0]+(target-next[3])/h,lo,hi);
        next=step(x,u,h,p,substep);
      }
      if (!next.allFinite() || next[3]<-1e-7 || next[3]>vmax+1e-7 ||
          std::abs(next[6])>steer+1e-8) return false;
      t.peak=std::max(t.peak,std::hypot(u[0],ay)/radius);
      t.controls.segment<2>(2*i)=u;
      t.states.row(i+1)=next;
      if (guide) distance+=(next.head<2>()-x.head<2>()).norm();
      x=next;
    }
    t.peak=std::max(t.peak,lateral_accel(x)/radius);
    return t.peak<=1.0+1e-9;
  }

  using Point = Eigen::Matrix<double,8,1>;
  // Path columns are x, y, unwrapped yaw, speed envelope, curvature,
  // relative geometric arc, left and right distance. Never wrap an open path.
  static Point sample(const Reference& path, double theta) {
    auto arc=path.col(5);
    theta=std::clamp(theta,0.,arc[arc.size()-1]);
    const int j=std::clamp<int>(std::upper_bound(arc.data(),arc.data()+arc.size(),theta)
                                 -arc.data(),1,arc.size()-1);
    const double t=(theta-arc[j-1])/(arc[j]-arc[j-1]);
    return (1-t)*path.row(j-1)+t*path.row(j);
  }
  double body(double angle) const {
    return half_width*std::abs(std::cos(angle))+half_length*std::abs(std::sin(angle));
  }
  double clearance(const State& x, const Point& r) const {
    const double lateral=(x[1]-r[1])*std::cos(r[2])-(x[0]-r[0])*std::sin(r[2]);
    return std::min(r[6]-lateral,r[7]+lateral)-body(x[2]-r[2]);
  }

  // Linearize the spatial contour and lag at the shifted progress guess.
  // The virtual speed is rewarded by -progress*vtheta and coupled to vx.
  // The path tangent rotates with theta (the curvature terms below).
  void stage(int i, X& x, U& u, const Point& r, double end) {
    const double c=std::cos(r[2]), s=std::sin(r[2]);
    const double dx=x[0]-r[0], dy=x[1]-r[1];
    const double ec=-s*dx+c*dy, el=c*dx+s*dy;
    int ny=i<n?NY:4;
    Matrix V=Matrix::Zero(ny,NX), B=Matrix::Zero(ny,NU);
    Vector target=Vector::Zero(ny), w(ny);
    V(0,0)=-s; V(0,1)=c; V(0,7)=-r[4]*el;
    V(1,0)=c; V(1,1)=s; V(1,7)=r[4]*ec-1;
    V(2,2)=1; V(2,7)=-r[4];
    V(3,3)=1;
    target.head<4>() << -s*r[0]+c*r[1]+V(0,7)*r[5],
                        c*r[0]+s*r[1]+V(1,7)*r[5],r[2]-r[4]*r[5],r[3];
    w.head<4>() << contour,lag,heading,speed;
    ocp.seed(i,"x",x.data());
    if(!i) {
      ocp.bounds(i,"lbx",x.data()); ocp.bounds(i,"ubx",x.data());
    } else {
      U lo(0,-steer,0), hi(vmax,steer,end);
      ocp.bounds(i,"lbx",lo.data()); ocp.bounds(i,"ubx",hi.data());
      Eigen::Matrix<double,1,NX> C=V.row(0);
      const double width=body(x[2]-r[2]);
      double lower=target[0]-r[7]+width, upper=target[0]+r[6]-width;
      if (lower>=upper) throw std::runtime_error("track too narrow");
      ocp.bounds(i,"C",C.data());
      ocp.bounds(i,"lg",&lower); ocp.bounds(i,"ug",&upper);
    }
    if(i<n) {
      B(4,0)=B(6,0)=B(5,1)=B(7,1)=1;
      V(6,8)=V(7,9)=-1;
      B(8,2)=B(9,2)=1; V(8,3)=-1;
      // 0.5 * q * (vtheta - progress/q)^2 gives a linear reward
      // with a small positive quadratic regularizer for HPIPM.
      constexpr double q=.02;
      target[9]=progress/q;
      w.tail<6>() << effort,change,coupling,q;
      U lo(amin,-rate,0), hi(amax,rate,std::min(vmax*1.2,r[3]*1.2));
      if(!i) {
        lo.head<2>()=lo.head<2>().cwiseMax(x.tail<2>()-Input(da,dw));
        hi.head<2>()=hi.head<2>().cwiseMin(x.tail<2>()+Input(da,dw));
      }
      ocp.bounds(i,"lbu",lo.data()); ocp.bounds(i,"ubu",hi.data());
      ocp.seed(i,"u",u.data());
      ocp.cost(i,"Vu",B.data());
    }
    Matrix W=w.asDiagonal();
    double scaling=i<n?dt[i]:terminal*dt[n-1];
    ocp.cost(i,"scaling",&scaling);
    ocp.cost(i,"W",W.data()); ocp.cost(i,"Vx",V.data()); ocp.cost(i,"yref",target.data());
  }

  void evaluate(Trajectory& result, const Input& previous, const Reference& path,
                double end, const Vector& req, Vector& arcs, Matrix& ref, double& margin) const {
    // Validate the projected controls with the nonlinear plant, not just the QP states.
    result.cost=0.;
    arcs.setZero();
    margin=std::numeric_limits<double>::infinity();
    Input last=previous;
    for(int i=0;i<=n;++i) {
      Point r=sample(path,arcs[i]);
      ref.row(i)=r.head<5>();
      State x=result.states.row(i);
      double dx=x[0]-r[0],dy=x[1]-r[1],a=x[2]-r[2];
      double ec=dy*std::cos(r[2])-dx*std::sin(r[2]);
      double el=dx*std::cos(r[2])+dy*std::sin(r[2]);
      margin=std::min(margin,std::min(r[6]-ec,r[7]+ec)-body(a));

      double cost=contour*ec*ec+lag*el*el+heading*a*a+speed*std::pow(x[3]-r[3],2);
      if(i<n) {
        Input u=result.controls.segment<2>(2*i);
        const double v=std::clamp(req[3*i+2],0.,(end-arcs[i])/dt[i]);
        arcs[i+1]=std::min(end,arcs[i]+v*dt[i]);
        cost+=effort.dot(u.cwiseProduct(u))+change.dot((u-last).cwiseAbs2())
              +coupling*std::pow(v-x[3],2)+.02*v*v-2*progress*v;
        last=u;
      }
      result.cost+=.5*cost*(i<n?dt[i]:terminal*dt[n-1]);
    }
  }

 public:
  Solver(const py::object& v,const py::dict& cfg,const Vector& times)
#define VEH(k) v.attr(#k).cast<double>()
#define CFG(k) cfg[#k].cast<double>()
    : p{VEH(lf),VEH(lr),VEH(m),VEH(iz),VEH(mu),VEH(bf),VEH(br),VEH(cf),
        VEH(cr),VEH(df),VEH(dr),VEH(low),VEH(high)},
      dt(times), n(dt.size()), vmax(CFG(speed_max)), steer(CFG(steer_max)),
      rate(CFG(rate_max)), amin(CFG(accel_min)), amax(CFG(accel_max)),
      da(CFG(delta_accel)), dw(CFG(delta_rate)), substep(CFG(max_step)), friction(CFG(friction)),
      lag(CFG(lag)), contour(CFG(contour)), heading(CFG(heading)), speed(CFG(speed)),
      terminal(CFG(terminal)), progress(CFG(progress)), coupling(CFG(coupling)),
      half_width(.5*CFG(body_width)+CFG(margin)), half_length(.5*CFG(body_length)+CFG(margin)),
      effort(CFG(accel),CFG(steer_rate)), change(CFG(accel_change),CFG(rate_change)),
      ocp(p,dt,substep) {}
#undef CFG
#undef VEH
  Reference prepare(const State& x0,const Matrix& data,const Input& previous,
                    const Vector& warm,double budget_s) {
    if(!(budget_s>0)) throw std::runtime_error("solver timeout");
    deadline=Clock::now()+std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(budget_s));
    if(data.cols()!=8 || data.rows()<2 || !data.allFinite() || !x0.allFinite() ||
       !previous.allFinite() || warm.size()!=3*n || !warm.allFinite() ||
       x0[3]<0 || x0[3]>vmax+1e-6 || std::abs(x0[6])>steer+1e-6)
      throw std::invalid_argument("invalid or out-of-bounds initial state or path");
    const Reference path=data;
    const double end=path(path.rows()-1,5);
    if(end<=0 || path(0,5)>1e-8 ||
       (path.col(5).tail(path.rows()-1)-path.col(5).head(path.rows()-1)).minCoeff()<=0 ||
       path.col(3).minCoeff()<0 || path.rightCols(2).minCoeff()<=0)
      throw std::invalid_argument("invalid arc or track bounds");
    return path;
  }

  // Evaluate a time-shifted plan independently of the failed QP. No QP
  // state, old position, path projection or previously computed cost is reused.
  auto assess(const State& x0,const Matrix& data,const Input& previous,
              const Vector& warm,double budget_s) {
    const Reference path=prepare(x0,data,previous,warm,budget_s);
    Trajectory result(n);
    Vector req=warm, arcs(n+1);
    Matrix ref(n+1,5);
    double margin;
    if (!rollout(result,x0,req,previous))
      throw std::domain_error("fallback dynamics");
    double distance=0.;
    for(int i=0;i<n;++i) {
      if(result.controls[2*i]>0.) throw std::domain_error("fallback acceleration");
      // Measure progress from this rollout, never from the old virtual speed.
      const double ds=(result.states.row(i+1).head<2>()-result.states.row(i).head<2>()).norm();
      distance+=ds;
      req[3*i+2]=ds/dt[i];
    }
    const double end=path(path.rows()-1,5);
    if(distance>=end) throw std::domain_error("fallback beyond path");
    evaluate(result,previous,path,end,req,arcs,ref,margin);
    check_time();
    if(!(margin>=0.) || !std::isfinite(result.cost) ||
       (result.states.col(3).array()>ref.col(3).array()+1e-7).any())
      throw std::domain_error("fallback track or speed limit");
    return std::make_tuple(result.controls,result.states,result.cost,result.peak,arcs,ref,margin,0);
  }

  // Try a low-speed steer back toward the reference. It can start with a
  // negative track margin, but must recover clearance. The caller also checks
  // the entire re-integrated footprint against the current occupancy grid.
  auto reenter_boundary(const State& x0,const Matrix& data,const Input& previous,
                        double lookahead,double merge_speed,double budget_s) {
    Vector req=Vector::Zero(3*n), arcs(n+1);
    const Reference path=prepare(x0,data,previous,req,budget_s);
    const double end=path(path.rows()-1,5);
    Trajectory result(n);
    Matrix ref(n+1,5);
    double margin, distance=0.;
    if (!rollout(result,x0,req,previous,false,&path,lookahead,merge_speed))
      throw std::domain_error("boundary re-entry dynamics");
    for (int i=0; i<n; ++i) {
      const double ds=(result.states.row(i+1).head<2>()-result.states.row(i).head<2>()).norm();
      distance+=ds;
      req[3*i+2]=ds/dt[i];
    }
    if (distance<=.01 || distance>=end)
      throw std::domain_error("boundary re-entry progress");
    evaluate(result,previous,path,end,req,arcs,ref,margin);
    check_time();
    const double start_margin=clearance(x0,sample(path,0.));
    const double final_margin=clearance(result.states.row(n),sample(path,arcs[n]));
    const double worst_allowed=start_margin<0. ? start_margin-.015 : 0.;
    const double final_required=std::min(0.,start_margin+.015);
    if (!(margin>=worst_allowed && final_margin>=final_required && std::isfinite(result.cost)))
      throw std::domain_error("boundary re-entry does not improve clearance");
    return std::make_tuple(result.controls,result.states,result.cost,result.peak,arcs,ref,margin,0);
  }

  auto solve(const State& x0,const Matrix& data,const Input& previous,const Vector& warm,double budget_s) {
    const Reference path=prepare(x0,data,previous,warm,budget_s);
    const double end=path(path.rows()-1,5);
    Trajectory seed(n), result(n);
    Vector guess=warm;
    if(!rollout(seed,x0,guess,previous)) {
      guess.setZero();
      if(!rollout(seed,x0,guess,previous)) throw std::runtime_error("infeasible initial state");
    }
    // Reject an invalid initial footprint before asking HPIPM to merge.
    if(clearance(x0,sample(path,0.))<0.)
      throw std::runtime_error("initial track boundary violation");
    Vector req(3*n);
    Trajectory best(n);
    best.cost=std::numeric_limits<double>::infinity();
    Vector arcs(n+1), best_arc;
    Matrix ref(n+1,5), best_ref;
    double margin, best_margin=0;
    int passes=0;
    for (;;) {
      ++passes;
      double theta=0;
      for(int i=0;i<=n;++i) {
        X x;
        x.head<7>()=seed.states.row(i);
        x[7]=theta;
        x.tail<2>()=i?Input(seed.controls.segment<2>(2*i-2)):previous;
        U u=U::Zero();
        if(i<n) u << seed.controls.segment<2>(2*i),guess[3*i+2];
        stage(i,x,u,sample(path,theta),end);
        if(i<n) theta=std::min(end,theta+dt[i]*u[2]);
      }
      check_time();
      int status=ocp.solve();
      check_time();
      if(status) throw std::runtime_error("acados SQP_RTI status "+std::to_string(status)+
                                          " pass "+std::to_string(passes));
      for(int i=0;i<n;++i) req.segment<3>(3*i)=ocp.input(i);
      if(!req.allFinite() || !rollout(result,x0,req,previous,true))
        throw std::runtime_error("infeasible nonlinear rollout");
      // After a large move (especially cold starts), refine the RTI
      // linearization at the true nonlinear trajectory, within the same budget.
      double mismatch=0.;
      for(int i=1;i<=n;++i) {
        const X qp=ocp.state(i);
        mismatch=std::max(mismatch,(qp.head<2>()-result.states.row(i).head<2>().transpose()).norm());
      }
      evaluate(result,previous,path,end,req,arcs,ref,margin);
      if(margin>=0. && result.cost<best.cost) {
        best=result;
        best_ref=ref;
        best_arc=arcs;
        best_margin=margin;
      }
      if((mismatch<.04 && margin>=0.) || passes>=4) break;
      guess=req;
      seed=result;
    }
    check_time();
    if(!std::isfinite(best.cost)) throw std::runtime_error("predicted track boundary violation");
    return std::make_tuple(best.controls,best.states,best.cost,best.peak,best_arc,best_ref,best_margin,passes);
  }
};
}  // namespace jsnd

PYBIND11_MODULE(_jsnd_mpcc, m) {
  py::class_<jsnd::Solver>(m,"Solver")
    .def(py::init<const py::object&,const py::dict&,const jsnd::Vector&>())
    .def("reenter_boundary",&jsnd::Solver::reenter_boundary,py::call_guard<py::gil_scoped_release>())
    .def("assess",&jsnd::Solver::assess,py::call_guard<py::gil_scoped_release>())
    .def("solve",&jsnd::Solver::solve,py::call_guard<py::gil_scoped_release>());
}
