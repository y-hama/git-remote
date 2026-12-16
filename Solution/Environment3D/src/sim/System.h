// シミュレーション対象の共通インターフェース。
// 多体系・相対論的軌道・場など、すべての物理モデルはこれを実装する。
#pragma once
#include <iosfwd>
#include <string>

namespace env3d {

class System {
public:
    virtual ~System() = default;

    virtual std::string Name() const = 0;
    // 時刻 t から dt だけ状態を進める
    virtual void Step(double dt) = 0;
    // 保存量 (エネルギー等) の監視用。数値誤差の確認に使う
    virtual double Energy() const = 0;
    // 現在の状態を CSV に書き出す (ヘッダは WriteHeader)
    virtual void WriteHeader(std::ostream& os) const = 0;
    virtual void WriteSnapshot(std::ostream& os, double t) const = 0;
};

} // namespace env3d
