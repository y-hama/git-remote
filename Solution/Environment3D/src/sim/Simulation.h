// System を時間発展させ、診断値の表示と CSV 出力を行う実行器。
#pragma once
#include <filesystem>
#include <string>
#include "sim/System.h"

namespace env3d {

struct RunConfig {
    double dt = 1e-3;
    long long steps = 10000;
    long long outputEvery = 100;           // 何ステップごとにスナップショットを出すか
    std::filesystem::path outputDir = "output";
};

// 実行して CSV を outputDir/<label>.csv に書く。成功で 0
int RunSimulation(System& system, const RunConfig& cfg, const std::string& label);

} // namespace env3d
