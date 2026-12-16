// シュワルツシルト時空 (質量 M, G = c = 1) 中のテスト粒子の測地線。
// 赤道面 (theta = pi/2) に限定し、保存量 E, L を用いて固有時 tau で RK4 積分する。
//   d^2r/dtau^2 = -M/r^2 + L^2/r^3 - 3 M L^2 / r^4
//   dphi/dtau   = L / r^2
//   dt/dtau     = E / (1 - 2M/r)
// 近日点移動・ISCO・捕獲軌道などを確認できる。
// TODO: 一般の 3 次元測地線 (クリストッフェル記号から直接)、カー時空、光線追跡
#pragma once
#include "sim/System.h"

namespace env3d {

class SchwarzschildOrbit : public System {
public:
    // r0: 初期半径, L: 単位質量あたり角運動量, vr0: 初期 dr/dtau (内向きは負)
    SchwarzschildOrbit(double mass, double r0, double L, double vr0 = 0);

    std::string Name() const override { return "schwarzschild"; }
    void Step(double dtau) override;
    // 監視量: 単位質量あたりエネルギー E (保存されるべき)
    double Energy() const override;
    void WriteHeader(std::ostream& os) const override;
    void WriteSnapshot(std::ostream& os, double tau) const override;

    bool Captured() const { return r_ <= 2 * M_; }

private:
    struct State { double r, vr, phi, t; };
    State Deriv(const State& s) const;

    double M_, L_, E_;
    double r_, vr_, phi_ = 0, t_ = 0;
};

} // namespace env3d
