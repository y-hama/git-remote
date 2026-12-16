// 名前付きシナリオ (初期条件 + 実行設定) の登録簿。
#pragma once
#include <functional>
#include <memory>
#include <string>
#include <vector>
#include "sim/Simulation.h"

namespace env3d {

struct Scenario {
    std::string name;
    std::string description;
    RunConfig defaults;
    std::function<std::unique_ptr<System>()> create;
};

const std::vector<Scenario>& AllScenarios();
const Scenario* FindScenario(const std::string& name);

} // namespace env3d
