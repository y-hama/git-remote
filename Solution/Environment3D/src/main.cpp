// Environment3D: 相対論・場の理論を取り入れた物理シミュレーター (エントリポイント)
//
// 使い方:
//   Environment3D list                     シナリオ一覧
//   Environment3D <scenario> [options]     シナリオを実行し output/ に CSV を出力
//   Environment3D all                      全シナリオを実行
// オプション:
//   --dt <value>  --steps <n>  --every <n>  --out <dir>
#include <cstdio>
#include <cstdlib>
#include <string>
#include "scenarios/Scenarios.h"

using namespace env3d;

namespace {

void PrintUsage() {
    std::printf("Environment3D - relativistic / field-theoretic physics simulator\n\n");
    std::printf("usage: Environment3D <scenario|list|all> [--dt x] [--steps n] [--every n] [--out dir]\n\n");
    std::printf("scenarios:\n");
    for (const auto& s : AllScenarios()) std::printf("  %-12s %s\n", s.name.c_str(), s.description.c_str());
}

bool ParseOptions(int argc, char** argv, int first, RunConfig& cfg) {
    for (int i = first; i < argc; ++i) {
        const std::string a = argv[i];
        if (i + 1 >= argc) { std::fprintf(stderr, "missing value for %s\n", a.c_str()); return false; }
        const char* v = argv[++i];
        if (a == "--dt") cfg.dt = std::atof(v);
        else if (a == "--steps") cfg.steps = std::atoll(v);
        else if (a == "--every") cfg.outputEvery = std::atoll(v);
        else if (a == "--out") cfg.outputDir = v;
        else { std::fprintf(stderr, "unknown option %s\n", a.c_str()); return false; }
    }
    if (cfg.dt <= 0 || cfg.steps <= 0 || cfg.outputEvery <= 0) {
        std::fprintf(stderr, "dt, steps and every must be positive\n");
        return false;
    }
    return true;
}

int RunOne(const Scenario& s, int argc, char** argv) {
    RunConfig cfg = s.defaults;
    if (!ParseOptions(argc, argv, 2, cfg)) return 2;
    auto system = s.create();
    return RunSimulation(*system, cfg, s.name);
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 2 || std::string(argv[1]) == "list" || std::string(argv[1]) == "--help") {
        PrintUsage();
        return 0;
    }
    const std::string name = argv[1];
    if (name == "all") {
        int rc = 0;
        for (const auto& s : AllScenarios()) rc |= RunOne(s, argc, argv);
        return rc;
    }
    const Scenario* s = FindScenario(name);
    if (!s) {
        std::fprintf(stderr, "unknown scenario: %s\n\n", name.c_str());
        PrintUsage();
        return 2;
    }
    return RunOne(*s, argc, argv);
}
