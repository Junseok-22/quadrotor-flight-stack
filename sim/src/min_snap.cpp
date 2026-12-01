#include "qsim/min_snap.hpp"

#include <Eigen/Dense>
#include <cmath>
#include <stdexcept>

namespace qsim {

namespace {

constexpr int K = 8;          // coefficients per segment
constexpr int kContinuity = 4;  // velocity .. snap continuous at the knots

// d-th derivative of tau^k at tau, as a factor: k!/(k-d)! tau^(k-d).
double dpow(int k, int d, double tau) {
  if (d > k) return 0.0;
  double f = 1.0;
  for (int i = 0; i < d; ++i) f *= static_cast<double>(k - i);
  return f * std::pow(tau, k - d);
}

}  // namespace

std::vector<std::array<double, 8>> min_snap_axis(const std::vector<double>& w, const std::vector<double>& T,
                                                 bool periodic, double* cost) {
  const int M = static_cast<int>(T.size());
  const int n = K * M;
  // Cost: int_0^T (p'''')^2 dt = T^-7 sum_{j,k>=4} c_j c_k a_j a_k / (j + k - 7),
  // a_k = k!/(k-4)!  (time normalized per segment).
  Eigen::MatrixXd Q = Eigen::MatrixXd::Zero(n, n);
  for (int s = 0; s < M; ++s) {
    const double scale = std::pow(T[s], -7.0);
    for (int j = 4; j < K; ++j) {
      for (int k = 4; k < K; ++k) {
        Q(K * s + j, K * s + k) = scale * dpow(j, 4, 1.0) * dpow(k, 4, 1.0) / static_cast<double>(j + k - 7);
      }
    }
  }
  // Equality constraints.
  std::vector<Eigen::VectorXd> rows;
  std::vector<double> rhs;
  auto row = [&]() { return Eigen::VectorXd::Zero(n).eval(); };
  for (int s = 0; s < M; ++s) {  // waypoints at both ends of every segment
    Eigen::VectorXd a = row();
    a(K * s) = 1.0;
    rows.push_back(a);
    rhs.push_back(w[s]);
    Eigen::VectorXd b = row();
    for (int k = 0; k < K; ++k) b(K * s + k) = 1.0;
    rows.push_back(b);
    rhs.push_back(w[(s + 1) % w.size()]);
  }
  const int knots = periodic ? M : M - 1;
  for (int s = 0; s < knots; ++s) {  // continuity, derivatives in real time
    const int s1 = (s + 1) % M;
    for (int d = 1; d <= kContinuity; ++d) {
      Eigen::VectorXd a = row();
      for (int k = 0; k < K; ++k) {
        a(K * s + k) += dpow(k, d, 1.0) / std::pow(T[s], d);
        a(K * s1 + k) -= dpow(k, d, 0.0) / std::pow(T[s1], d);
      }
      rows.push_back(a);
      rhs.push_back(0.0);
    }
  }
  if (!periodic) {  // rest to rest
    for (int d = 1; d <= 3; ++d) {
      Eigen::VectorXd a = row(), b = row();
      for (int k = 0; k < K; ++k) {
        a(k) = dpow(k, d, 0.0);
        b(K * (M - 1) + k) = dpow(k, d, 1.0);
      }
      rows.push_back(a);
      rhs.push_back(0.0);
      rows.push_back(b);
      rhs.push_back(0.0);
    }
  }
  const int m = static_cast<int>(rows.size());
  // KKT: [Q A^T; A 0] [c; lambda] = [0; b].
  Eigen::MatrixXd KKT = Eigen::MatrixXd::Zero(n + m, n + m);
  Eigen::VectorXd r = Eigen::VectorXd::Zero(n + m);
  KKT.topLeftCorner(n, n) = Q;
  for (int i = 0; i < m; ++i) {
    KKT.block(n + i, 0, 1, n) = rows[i].transpose();
    KKT.block(0, n + i, n, 1) = rows[i];
    r(n + i) = rhs[i];
  }
  const Eigen::VectorXd x = KKT.fullPivLu().solve(r);
  const Eigen::VectorXd c = x.head(n);
  if (!((KKT * x - r).norm() <= 1e-8 * (1.0 + r.norm()))) {
    throw std::runtime_error("min_snap: KKT system singular (duplicate waypoints?)");
  }
  if (cost) *cost = c.dot(Q * c);
  std::vector<std::array<double, 8>> out(M);
  for (int s = 0; s < M; ++s)
    for (int k = 0; k < K; ++k) out[s][k] = c(K * s + k);
  return out;
}

double MinSnapTrajectory::duration() const {
  double d = 0.0;
  for (double t : T) d += t;
  return d;
}

Vec3 MinSnapTrajectory::eval(double t, int order) const {
  const double total = duration();
  double tau;
  size_t s = 0;
  if (periodic) {
    t = std::fmod(t, total);
    if (t < 0) t += total;
  }
  if (t <= 0.0) {
    tau = 0.0;
  } else if (t >= total) {
    s = T.size() - 1;
    tau = 1.0;
    if (!periodic && order > 0) return Vec3::Zero();
  } else {
    double t0 = 0.0;
    while (s + 1 < T.size() && t >= t0 + T[s]) t0 += T[s++];
    tau = (t - t0) / T[s];
  }
  Vec3 out;
  for (int ax = 0; ax < 3; ++ax) {
    double v = 0.0;
    for (int k = 0; k < K; ++k) v += c[s][ax][k] * dpow(k, order, tau);
    out(ax) = v / std::pow(T[s], order);
  }
  return out;
}

double MinSnapTrajectory::max_speed() const {
  double m = 0.0;
  const double total = duration();
  for (int i = 0; i <= 4000; ++i) m = std::max(m, eval(total * i / 4000.0, 1).cwiseAbs().maxCoeff());
  return m;
}

double MinSnapTrajectory::max_accel() const {
  double m = 0.0;
  const double total = duration();
  for (int i = 0; i <= 4000; ++i) m = std::max(m, eval(total * i / 4000.0, 2).cwiseAbs().maxCoeff());
  return m;
}

qr_traj_t MinSnapTrajectory::to_qr_traj() const {
  qr_traj_t tr{};
  tr.n = static_cast<uint8_t>(T.size());
  tr.periodic = periodic;
  const Vec3 origin = eval(0.0);
  for (size_t s = 0; s < T.size(); ++s) {
    tr.seg[s].duration = static_cast<float>(T[s]);
    for (int ax = 0; ax < 3; ++ax)
      for (int k = 0; k < K; ++k)
        tr.seg[s].c[ax][k] = static_cast<float>(c[s][ax][k] - (k == 0 ? origin(ax) : 0.0));
  }
  return tr;
}

MinSnapTrajectory plan_min_snap(const std::vector<Vec3>& wp, const MinSnapConfig& cfg) {
  const size_t M = cfg.periodic ? wp.size() : wp.size() - 1;
  if (wp.size() < (cfg.periodic ? 3u : 2u)) throw std::invalid_argument("min_snap: too few waypoints");
  if (M > QR_TRAJ_MAX_SEG) throw std::invalid_argument("min_snap: more segments than the vehicle holds");
  MinSnapTrajectory tr;
  tr.periodic = cfg.periodic;
  for (size_t s = 0; s < M; ++s) {
    const double d = (wp[(s + 1) % wp.size()] - wp[s]).norm();
    if (d < 1e-6) throw std::invalid_argument("min_snap: repeated waypoint");
    tr.T.push_back(d / cfg.nominal_speed);
  }
  auto solve = [&]() {
    tr.c.assign(M, {});
    tr.snap_cost = 0.0;
    for (int ax = 0; ax < 3; ++ax) {
      std::vector<double> w;
      for (const Vec3& p : wp) w.push_back(p(ax));
      double cost = 0.0;
      const auto c = min_snap_axis(w, tr.T, cfg.periodic, &cost);
      tr.snap_cost += cost;
      for (size_t s = 0; s < M; ++s) tr.c[s][ax] = c[s];
    }
  };
  solve();
  // Uniform time scaling for the limits (coefficients unchanged in normalized time).
  double s = 1.0;
  if (cfg.max_speed > 0) s = std::max(s, tr.max_speed() / cfg.max_speed);
  if (cfg.max_accel > 0) s = std::max(s, std::sqrt(tr.max_accel() / cfg.max_accel));
  if (s > 1.0) {
    for (double& t : tr.T) t *= s;
    solve();
  }
  tr.time_scale = s;
  return tr;
}

std::vector<Vec3> figure8_waypoints(const Vec3& center, int n) {
  std::vector<Vec3> wp;
  for (int i = 0; i < n; ++i) {
    const double ph = 2.0 * M_PI * i / n;
    wp.push_back(center + Vec3(2.0 * std::sin(ph), 1.0 * std::sin(2.0 * ph), 0.0));
  }
  return wp;
}

MinSnapTrajectory plan_figure8(const Vec3& center, int n_waypoints) {
  MinSnapConfig cfg;
  cfg.periodic = true;
  cfg.nominal_speed = 1.5;  // the 1.6 m/s limit then binds: an ~8 s lap, like figure8()
  cfg.max_speed = 1.6;
  cfg.max_accel = 2.5;
  return plan_min_snap(figure8_waypoints(center, n_waypoints), cfg);
}

}  // namespace qsim
