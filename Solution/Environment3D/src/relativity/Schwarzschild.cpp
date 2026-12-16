#include "relativity/Schwarzschild.h"

#include <cmath>
#include <ostream>

namespace env3d {

SchwarzschildOrbit::SchwarzschildOrbit(double mass, double r0, double L, double vr0)
    : M_(mass), L_(L), r_(r0), vr_(vr0) {
    // 時間的測地線の規格化 g_{mu nu} u^mu u^nu = -1 から E を決める
    const double f = 1 - 2 * M_ / r0;
    E_ = std::sqrt(vr0 * vr0 + f * (1 + L * L / (r0 * r0)));
}

SchwarzschildOrbit::State SchwarzschildOrbit::Deriv(const State& s) const {
    const double r = s.r;
    return {
        s.vr,
        -M_ / (r * r) + L_ * L_ / (r * r * r) - 3 * M_ * L_ * L_ / (r * r * r * r),
        L_ / (r * r),
        E_ / (1 - 2 * M_ / r),
    };
}

void SchwarzschildOrbit::Step(double h) {
    if (Captured()) return; // 事象の地平面に到達したら停止
    const State s{r_, vr_, phi_, t_};
    auto add = [](const State& a, const State& k, double c) {
        return State{a.r + c * k.r, a.vr + c * k.vr, a.phi + c * k.phi, a.t + c * k.t};
    };
    const State k1 = Deriv(s);
    const State k2 = Deriv(add(s, k1, h / 2));
    const State k3 = Deriv(add(s, k2, h / 2));
    const State k4 = Deriv(add(s, k3, h));
    r_ += h / 6 * (k1.r + 2 * k2.r + 2 * k3.r + k4.r);
    vr_ += h / 6 * (k1.vr + 2 * k2.vr + 2 * k3.vr + k4.vr);
    phi_ += h / 6 * (k1.phi + 2 * k2.phi + 2 * k3.phi + k4.phi);
    t_ += h / 6 * (k1.t + 2 * k2.t + 2 * k3.t + k4.t);
}

double SchwarzschildOrbit::Energy() const {
    // 現在の状態から E を再計算 (規格化条件の破れ = 数値誤差の指標)
    const double f = 1 - 2 * M_ / r_;
    return std::sqrt(vr_ * vr_ + f * (1 + L_ * L_ / (r_ * r_)));
}

void SchwarzschildOrbit::WriteHeader(std::ostream& os) const { os << "tau,t,r,phi,x,y,z\n"; }

void SchwarzschildOrbit::WriteSnapshot(std::ostream& os, double tau) const {
    os << tau << ',' << t_ << ',' << r_ << ',' << phi_ << ',' << r_ * std::cos(phi_) << ','
       << r_ * std::sin(phi_) << ",0\n";
}

} // namespace env3d
