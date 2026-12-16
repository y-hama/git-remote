// 3 次元格子上の実スカラー場 (クライン-ゴルドン方程式, c = 1)。
//   d^2 phi/dt^2 = laplacian(phi) - m^2 phi - lambda phi^3
// 周期境界、2 次中心差分、leapfrog (symplectic Euler の半ステップ形) で時間発展する。
// TODO: 吸収境界、複素場/ゲージ場 (電磁場・Yee 格子)、曲がった時空上の場
#pragma once
#include <vector>
#include "sim/System.h"

namespace env3d {

class ScalarField3D : public System {
public:
    ScalarField3D(int n, double dx, double mass, double lambda = 0);

    std::string Name() const override { return "scalarfield"; }
    void Step(double dt) override;
    double Energy() const override;
    // 時系列出力は z = n/2 断面上の x 軸に沿った値
    void WriteHeader(std::ostream& os) const override;
    void WriteSnapshot(std::ostream& os, double t) const override;

    // 中心にガウス型の波束を置く
    void AddGaussian(double amplitude, double width);

private:
    size_t Idx(int i, int j, int k) const;
    double Laplacian(int i, int j, int k) const;

    int n_;
    double dx_, m2_, lambda_;
    std::vector<double> phi_, pi_; // 場とその共役運動量 (= d phi/dt)
};

} // namespace env3d
