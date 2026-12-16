// ニュートン重力による多体系 (直接総和 O(N^2), velocity Verlet)。
// TODO: 1PN (EIH) 補正、Barnes-Hut / FMM による高速化、衝突・合体
#pragma once
#include <vector>
#include "core/Vec3.h"
#include "sim/System.h"

namespace env3d {

struct Body {
    double mass = 1;
    Vec3 pos, vel;
};

class NBodySystem : public System {
public:
    explicit NBodySystem(std::vector<Body> bodies, double softening = 1e-3);

    std::string Name() const override { return "nbody"; }
    void Step(double dt) override;
    double Energy() const override;
    void WriteHeader(std::ostream& os) const override;
    void WriteSnapshot(std::ostream& os, double t) const override;

    const std::vector<Body>& Bodies() const { return bodies_; }

private:
    void ComputeAccelerations();

    std::vector<Body> bodies_;
    std::vector<Vec3> acc_;
    double eps2_;
};

} // namespace env3d
