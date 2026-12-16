#include "bodies/NBody.h"

#include <cmath>
#include <ostream>
#include "core/Units.h"

namespace env3d {

NBodySystem::NBodySystem(std::vector<Body> bodies, double softening)
    : bodies_(std::move(bodies)), acc_(bodies_.size()), eps2_(softening * softening) {
    ComputeAccelerations();
}

void NBodySystem::ComputeAccelerations() {
    for (auto& a : acc_) a = {};
    for (size_t i = 0; i < bodies_.size(); ++i) {
        for (size_t j = i + 1; j < bodies_.size(); ++j) {
            const Vec3 d = bodies_[j].pos - bodies_[i].pos;
            const double r2 = Norm2(d) + eps2_;
            const double inv3 = units::G / (r2 * std::sqrt(r2));
            acc_[i] += d * (bodies_[j].mass * inv3);
            acc_[j] -= d * (bodies_[i].mass * inv3);
        }
    }
}

void NBodySystem::Step(double dt) {
    for (size_t i = 0; i < bodies_.size(); ++i) {
        bodies_[i].vel += acc_[i] * (0.5 * dt);
        bodies_[i].pos += bodies_[i].vel * dt;
    }
    ComputeAccelerations();
    for (size_t i = 0; i < bodies_.size(); ++i) bodies_[i].vel += acc_[i] * (0.5 * dt);
}

double NBodySystem::Energy() const {
    double e = 0;
    for (size_t i = 0; i < bodies_.size(); ++i) {
        e += 0.5 * bodies_[i].mass * Norm2(bodies_[i].vel);
        for (size_t j = i + 1; j < bodies_.size(); ++j) {
            const double r = std::sqrt(Norm2(bodies_[j].pos - bodies_[i].pos) + eps2_);
            e -= units::G * bodies_[i].mass * bodies_[j].mass / r;
        }
    }
    return e;
}

void NBodySystem::WriteHeader(std::ostream& os) const {
    os << "t";
    for (size_t i = 0; i < bodies_.size(); ++i) os << ",x" << i << ",y" << i << ",z" << i;
    os << '\n';
}

void NBodySystem::WriteSnapshot(std::ostream& os, double t) const {
    os << t;
    for (const auto& b : bodies_) os << ',' << b.pos.x << ',' << b.pos.y << ',' << b.pos.z;
    os << '\n';
}

} // namespace env3d
