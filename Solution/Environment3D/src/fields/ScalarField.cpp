#include "fields/ScalarField.h"

#include <cmath>
#include <ostream>

namespace env3d {

ScalarField3D::ScalarField3D(int n, double dx, double mass, double lambda)
    : n_(n), dx_(dx), m2_(mass * mass), lambda_(lambda),
      phi_(static_cast<size_t>(n) * n * n), pi_(phi_.size()) {}

size_t ScalarField3D::Idx(int i, int j, int k) const {
    i = (i + n_) % n_; j = (j + n_) % n_; k = (k + n_) % n_;
    return (static_cast<size_t>(i) * n_ + j) * n_ + k;
}

double ScalarField3D::Laplacian(int i, int j, int k) const {
    const double c = phi_[Idx(i, j, k)];
    const double s = phi_[Idx(i + 1, j, k)] + phi_[Idx(i - 1, j, k)] + phi_[Idx(i, j + 1, k)] +
                     phi_[Idx(i, j - 1, k)] + phi_[Idx(i, j, k + 1)] + phi_[Idx(i, j, k - 1)];
    return (s - 6 * c) / (dx_ * dx_);
}

void ScalarField3D::AddGaussian(double amplitude, double width) {
    const double c = 0.5 * (n_ - 1) * dx_;
    for (int i = 0; i < n_; ++i)
        for (int j = 0; j < n_; ++j)
            for (int k = 0; k < n_; ++k) {
                const double x = i * dx_ - c, y = j * dx_ - c, z = k * dx_ - c;
                phi_[Idx(i, j, k)] += amplitude * std::exp(-(x * x + y * y + z * z) / (width * width));
            }
}

void ScalarField3D::Step(double dt) {
    // pi += dt * F(phi); phi += dt * pi   (CFL: dt < dx / sqrt(3))
    for (int i = 0; i < n_; ++i)
        for (int j = 0; j < n_; ++j)
            for (int k = 0; k < n_; ++k) {
                const double p = phi_[Idx(i, j, k)];
                pi_[Idx(i, j, k)] += dt * (Laplacian(i, j, k) - m2_ * p - lambda_ * p * p * p);
            }
    for (size_t q = 0; q < phi_.size(); ++q) phi_[q] += dt * pi_[q];
}

double ScalarField3D::Energy() const {
    double e = 0;
    for (int i = 0; i < n_; ++i)
        for (int j = 0; j < n_; ++j)
            for (int k = 0; k < n_; ++k) {
                const double p = phi_[Idx(i, j, k)];
                const double gx = (phi_[Idx(i + 1, j, k)] - p) / dx_;
                const double gy = (phi_[Idx(i, j + 1, k)] - p) / dx_;
                const double gz = (phi_[Idx(i, j, k + 1)] - p) / dx_;
                const double pi = pi_[Idx(i, j, k)];
                e += 0.5 * (pi * pi + gx * gx + gy * gy + gz * gz + m2_ * p * p) + 0.25 * lambda_ * p * p * p * p;
            }
    return e * dx_ * dx_ * dx_;
}

void ScalarField3D::WriteHeader(std::ostream& os) const {
    os << "t";
    for (int i = 0; i < n_; ++i) os << ",phi" << i;
    os << '\n';
}

void ScalarField3D::WriteSnapshot(std::ostream& os, double t) const {
    os << t;
    for (int i = 0; i < n_; ++i) os << ',' << phi_[Idx(i, n_ / 2, n_ / 2)];
    os << '\n';
}

} // namespace env3d
