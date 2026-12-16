#include "scenarios/Scenarios.h"

#include <cmath>
#include "bodies/NBody.h"
#include "fields/ScalarField.h"
#include "relativity/Schwarzschild.h"

namespace env3d {

namespace {

// 図形 8 の字解 (Chenciner-Montgomery) の 3 体周期軌道
std::unique_ptr<System> MakeFigureEight() {
    const Vec3 p1{0.97000436, -0.24308753, 0};
    const Vec3 v3{-0.93240737, -0.86473146, 0};
    std::vector<Body> b = {
        {1, p1, v3 * -0.5},
        {1, -p1, v3 * -0.5},
        {1, {0, 0, 0}, v3},
    };
    return std::make_unique<NBodySystem>(std::move(b), 0.0);
}

// M = 1 のブラックホールの周りの離心軌道 (近日点移動が見える)
std::unique_ptr<System> MakeBlackHoleOrbit() {
    return std::make_unique<SchwarzschildOrbit>(1.0, 20.0, 4.2, 0.0);
}

// 質量 m = 1 のスカラー場のガウス波束の拡散
std::unique_ptr<System> MakeScalarWave() {
    auto f = std::make_unique<ScalarField3D>(48, 0.25, 1.0, 0.0);
    f->AddGaussian(1.0, 1.0);
    return f;
}

} // namespace

const std::vector<Scenario>& AllScenarios() {
    static const std::vector<Scenario> list = {
        {"figure8", "Newtonian 3-body figure-eight orbit (N-body)",
         {1e-3, 6326, 10, "output"}, MakeFigureEight},
        {"blackhole", "Test particle geodesic around a Schwarzschild black hole (GR)",
         {0.5, 40000, 20, "output"}, MakeBlackHoleOrbit},
        {"scalarwave", "Klein-Gordon scalar field wave packet on a 3D grid (field theory)",
         {0.05, 200, 5, "output"}, MakeScalarWave},
    };
    return list;
}

const Scenario* FindScenario(const std::string& name) {
    for (const auto& s : AllScenarios())
        if (s.name == name) return &s;
    return nullptr;
}

} // namespace env3d
