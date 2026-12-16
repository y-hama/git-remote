#include "sim/Simulation.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>

namespace env3d {

int RunSimulation(System& system, const RunConfig& cfg, const std::string& label) {
    std::error_code ec;
    std::filesystem::create_directories(cfg.outputDir, ec);
    const auto path = cfg.outputDir / (label + ".csv");
    std::ofstream out(path);
    if (!out) {
        std::fprintf(stderr, "cannot open %s\n", path.string().c_str());
        return 1;
    }

    const double e0 = system.Energy();
    std::printf("[%s] dt=%g steps=%lld  E0=%.10e\n", label.c_str(), cfg.dt, cfg.steps, e0);

    const auto start = std::chrono::steady_clock::now();
    system.WriteHeader(out);
    double t = 0;
    system.WriteSnapshot(out, t);
    for (long long i = 1; i <= cfg.steps; ++i) {
        system.Step(cfg.dt);
        t += cfg.dt;
        if (i % cfg.outputEvery == 0) system.WriteSnapshot(out, t);
    }
    const double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();

    const double e1 = system.Energy();
    const double rel = e0 != 0 ? std::fabs((e1 - e0) / e0) : std::fabs(e1 - e0);
    std::printf("[%s] t=%g  E=%.10e  |dE/E|=%.3e  (%.2f s)\n", label.c_str(), t, e1, rel, sec);
    std::printf("[%s] -> %s\n", label.c_str(), path.string().c_str());
    return 0;
}

} // namespace env3d
