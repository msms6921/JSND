#pragma once
#include <algorithm>
#include <cmath>
#include <limits>
#include <Eigen/Core>

namespace jsnd {
using State = Eigen::Matrix<double, 7, 1>;
using Input = Eigen::Vector2d;

struct Vehicle {
  double lf, lr, m, iz, mu, bf, br, cf, cr, df, dr, low, high;
};

struct Forces {
  double front, rear, weight;
};

inline Forces forces(const State& x, const Vehicle& p) {
  const double v = std::max(x[3], p.low);
  const double af = x[6] - std::atan2(x[4] + p.lf*x[5], v);
  const double ar = -std::atan2(x[4] - p.lr*x[5], v);
  const double t = std::clamp((x[3]-p.low)/(p.high-p.low), 0., 1.);
  return {p.df*std::sin(p.cf*std::atan(p.bf*af)),
          p.dr*std::sin(p.cr*std::atan(p.br*ar)), t*t*(3-2*t)};
}

inline State rhs(const State& x, const Input& u, const Vehicle& p) {
  const auto [front, rear, w] = forces(x, p);
  const double vx=x[3], vy=x[4], r=x[5], steer=x[6];
  const double rk = vx*std::tan(steer)/(p.lf+p.lr);
  const double lateral = w*vy + (1-w)*p.lr*rk;
  const double c = std::cos(x[2]), s = std::sin(x[2]);
  const double fy = front*std::cos(steer);
  State dx;
  dx << vx*c-lateral*s, vx*s+lateral*c, w*r+(1-w)*rk,
        u[0]+w*(r*vy-front*std::sin(steer)/p.m),
        w*((fy+rear)/p.m-r*vx)+(1-w)*(p.lr*rk-vy)/0.04,
        w*(p.lf*fy-p.lr*rear)/p.iz+(1-w)*(rk-r)/0.04, u[1];
  return dx;
}

inline State step(State x, const Input& u, double dt, const Vehicle& p, double max_step) {
  const int n = static_cast<int>(std::ceil(dt/max_step));
  const double h = dt/n;
  for (int i=0; i<n; ++i) {
    const State a=rhs(x,u,p);
    const State b=rhs(x+0.5*h*a,u,p);
    const State c=rhs(x+0.5*h*b,u,p);
    const State d=rhs(x+h*c,u,p);
    x += (h/6)*(a+2*b+2*c+d);
  }
  return x;
}
struct ResidualGP {
  using Features = Eigen::Matrix<double, 5, 1>;
  double dt = 0.;
  double gain = 0.;
  Features center = Features::Zero(), scale = Features::Ones();
  Eigen::Matrix<double, Eigen::Dynamic, 5, Eigen::RowMajor> points;
  Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor> weights;
  Eigen::Vector3d clip = Eigen::Vector3d::Zero();

  Eigen::Vector3d rate(const State& x, const Input& u, const Vehicle& p) const {
    if (points.rows() == 0 || x[3] <= p.low) return Eigen::Vector3d::Zero();
    Features f;
    f << x.segment<3>(3), x[6]+.5*dt*u[1], u[0];
    f = (f-center).cwiseQuotient(scale);
    double nearest = std::numeric_limits<double>::infinity();
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    for (Eigen::Index i=0; i<points.rows(); ++i) {
      const double distance = (f-points.row(i).transpose()).squaredNorm();
      nearest = std::min(nearest, distance);
      mean += std::exp(-.5*distance)*weights.row(i).transpose();
    }
    const double confidence = std::clamp((std::exp(-.5*nearest)-.1)/.4, 0., 1.);
    const double moving = std::clamp((x[3]-p.low)/(p.high-p.low), 0., 1.);
    return confidence*confidence*(3.-2.*confidence)*moving*moving*(3.-2.*moving)
           * mean.cwiseMax(-clip).cwiseMin(clip);
  }
};

inline State corrected_step(const State& x, const Input& u, double dt, const Vehicle& p,
                            double max_step, const ResidualGP& residual) {
  State next = step(x,u,dt,p,max_step);
  // The learned label covers one control period. Let the nominal model
  // carry the rest of a longer interval without amplifying that correction.
  next.segment<3>(3) += residual.gain*std::min(dt,residual.dt)*residual.rate(x,u,p);
  return next;
}
}  // namespace jsnd
