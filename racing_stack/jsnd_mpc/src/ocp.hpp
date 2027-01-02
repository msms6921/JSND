#pragma once
#include "model.hpp"
#include <acados_c/ocp_nlp_interface.h>
#include <blasfeo_d_aux.h>
#include <vector>
#include <stdexcept>

namespace jsnd {
// Multiple shooting state: physical bicycle, arc coordinate theta, previous a and
// steering rate. Controls: a, steering rate, virtual forward speed dtheta/dt.
constexpr int NX=10, NU=3, NY=10;
using X = Eigen::Matrix<double,NX,1>;
using U = Eigen::Vector3d;

struct Dynamics : external_function_generic {
  Vehicle p;
  double dt, max_step;
  const ResidualGP* residual;

  X advance(const X& x, const U& u) const {
    X y;
    y << corrected_step(x.head<7>(),u.head<2>(),dt,p,max_step,*residual),
         x[7]+dt*u[2], u.head<2>();
    return y;
  }

  // Native acados discrete dynamics ABI. Jacobian is [B A]^T, including
  // sensitivities through every internal RK4 step and the virtual dynamics.
  template<bool jac>
  static void evaluate_native(void* ptr, ext_fun_arg_t*, void** in, ext_fun_arg_t*, void** out) {
    const auto& f=*static_cast<Dynamics*>(static_cast<external_function_generic*>(ptr));
    auto vec=[](void* v) {
      auto* a=static_cast<blasfeo_dvec_args*>(v);
      return a->x->pa+a->xi;
    };
    X x=Eigen::Map<X>(vec(in[0]));
    U u=Eigen::Map<U>(vec(in[1]));
    const X y=f.advance(x,u);
    Eigen::Map<X> dest(vec(out[0]));
    dest=y;
    if constexpr (jac) {
      auto* m=static_cast<blasfeo_dmat_args*>(out[1]);
      Eigen::Matrix<double,NU+NX,NX> J=Eigen::Matrix<double,NU+NX,NX>::Zero();
      constexpr double eps=1.e-6;
      for (int i=0;i<2;++i) {
        U v=u; v[i]+=eps;
        J.row(i).head<7>()=((f.advance(x,v)-y)/eps).head<7>();
      }
      for (int i=2;i<7;++i) {
        X z=x; z[i]+=eps;
        J.row(NU+i).head<7>()=((f.advance(z,u)-y)/eps).head<7>();
      }
      J(NU,0)=J(NU+1,1)=J(NU+7,7)=1;
      J(2,7)=f.dt;
      J(0,8)=J(1,9)=1;
      blasfeo_pack_dmat(NU+NX,NX,J.data(),NU+NX,m->A,m->ai,m->aj);
    }
  }
};

class Ocp {
  ocp_nlp_plan_t* plan;
  ocp_nlp_config* config;
  ocp_nlp_dims* dims;
  ocp_nlp_in* in;
  ocp_nlp_out* out;
  void* opts;
  ocp_nlp_solver* solver;
  std::vector<Dynamics> fun, jac;
 public:
  Ocp(const Ocp&)=delete;
  Ocp& operator=(const Ocp&)=delete;
  void bounds(int i, const char* field, void* data) {
    ocp_nlp_constraints_model_set(config,dims,in,out,i,field,data);
  }
  void cost(int i, const char* field, void* data) {
    ocp_nlp_cost_model_set(config,dims,in,i,field,data);
  }
  void seed(int i, const char* field, double* data) {
    ocp_nlp_out_set(config,dims,out,in,i,field,data);
  }
  X state(int i) const {
    X x;
    ocp_nlp_out_get(config,dims,out,i,"x",x.data());
    return x;
  }
  U input(int i) const {
    U u;
    ocp_nlp_out_get(config,dims,out,i,"u",u.data());
    return u;
  }
  int solve() { return ocp_nlp_solve(solver,in,out); }

  Ocp(const Vehicle& p, const Eigen::VectorXd& dt, double max_step, const ResidualGP& residual)
      : fun(dt.size()), jac(dt.size()) {
    const int n=dt.size();
    plan=ocp_nlp_plan_create(n);
    plan->nlp_solver=SQP_RTI;
    plan->regularization=NO_REGULARIZE;
    plan->globalization=FIXED_STEP;
    plan->ocp_qp_solver_plan.qp_solver=PARTIAL_CONDENSING_HPIPM;
    for(int i=0;i<=n;++i) {
      plan->nlp_cost[i]=LINEAR_LS;
      plan->nlp_constraints[i]=BGH;
      if(i<n) plan->nlp_dynamics[i]=DISCRETE_MODEL;
    }
    config=ocp_nlp_config_create(*plan);
    dims=ocp_nlp_dims_create(config);
    std::vector<int> nx(n+1,NX), nu(n+1,NU), zero(n+1,0);
    nu.back()=0;
    ocp_nlp_dims_set_opt_vars(config,dims,"nx",nx.data());
    ocp_nlp_dims_set_opt_vars(config,dims,"nu",nu.data());
    ocp_nlp_dims_set_opt_vars(config,dims,"nz",zero.data());
    ocp_nlp_dims_set_opt_vars(config,dims,"ns",zero.data());
    ocp_nlp_dims_set_opt_vars(config,dims,"np",zero.data());
    for(int i=0;i<=n;++i) {
      int ny=i<n?NY:4, nbx=i?3:NX, ng=i?1:0;
      ocp_nlp_dims_set_cost(config,dims,i,"ny",&ny);
      ocp_nlp_dims_set_constraints(config,dims,i,"nbx",&nbx);
      ocp_nlp_dims_set_constraints(config,dims,i,"nbu",&nu[i]);
      ocp_nlp_dims_set_constraints(config,dims,i,"ng",&ng);
    }
    in=ocp_nlp_in_create(config,dims);
    out=ocp_nlp_out_create(config,dims);
    for(int i=0;i<=n;++i) {
      int initial[]={0,1,2,3,4,5,6,7,8,9}, state[]={3,6,7}, input[]={0,1,2};
      bounds(i,"idxbx",i?state:initial);
      if(i==n) break;
      bounds(i,"idxbu",input);
      double h=dt[i];
      ocp_nlp_in_set(config,dims,in,i,"Ts",&h);
      fun[i]={{Dynamics::evaluate_native<false>,[](void*) -> size_t {return 0;},[](void*,void*) {}},p,h,max_step,&residual};
      jac[i]={{Dynamics::evaluate_native<true>,[](void*) -> size_t {return 0;},[](void*,void*) {}},p,h,max_step,&residual};
      ocp_nlp_dynamics_model_set(config,dims,in,i,"disc_dyn_fun",&fun[i]);
      ocp_nlp_dynamics_model_set(config,dims,in,i,"disc_dyn_fun_jac",&jac[i]);
    }
    opts=ocp_nlp_solver_opts_create(config,dims);
    int condensed=std::min(n,8);
    ocp_nlp_solver_opts_set(config,opts,"qp_cond_N",&condensed);
    solver=ocp_nlp_solver_create(config,dims,opts,in);
    if(ocp_nlp_precompute(solver,in,out)) throw std::runtime_error("acados precompute failed");
  }
  ~Ocp() {
    ocp_nlp_solver_destroy(solver);
    ocp_nlp_solver_opts_destroy(opts);
    ocp_nlp_out_destroy(out);
    ocp_nlp_in_destroy(in);
    ocp_nlp_dims_destroy(dims);
    ocp_nlp_config_destroy(config);
    ocp_nlp_plan_destroy(plan);
  }
};
}  // namespace jsnd
