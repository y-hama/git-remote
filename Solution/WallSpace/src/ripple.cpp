// 水面の波紋 (最初の PoC を移植)
#include "effect.h"

namespace {
class Ripple : public Effect {
    Buffer b;
    struct R { float x, y, age; };
    std::vector<R> rs;
    int scale = 3;
public:
    const wchar_t* Name() const override { return L"ripple"; }
    const Buffer& Pixels() const override { return b; }
    int FrameMs() const override { return rs.empty() ? 200 : 33; }
    void Init(int w, int h) override { b.Resize(std::max(64, w / scale), std::max(36, h / scale)); rs.clear(); }
    void Click(float wx, float wy) override { if (rs.size() < 16) rs.push_back({wx / scale, wy / scale, 0}); }
    void Update(float dt) override {
        for (auto& r : rs) r.age += dt;
        rs.erase(std::remove_if(rs.begin(), rs.end(), [](const R& r) { return r.age > 2.5f; }), rs.end());
    }
    void Render() override {
        for (auto& p : b.px) p = (10 << 16) | (20 << 8) | 40;
        for (auto& r : rs) {
            float rad = r.age * 160 / scale;
            int v = (int)(255 * (1.f - r.age / 2.5f)), n = std::max(16, (int)(6.28f * rad));
            for (int i = 0; i < n; i++) {
                float a = i * 6.2831853f / n;
                int X = (int)(r.x + std::cos(a) * rad), Y = (int)(r.y + std::sin(a) * rad);
                if ((unsigned)X < (unsigned)b.w && (unsigned)Y < (unsigned)b.h)
                    b.px[(size_t)Y * b.w + X] = ((v / 3) << 16) | ((v * 2 / 3) << 8) | v;
            }
        }
    }
};
}  // namespace

Effect* CreateRipple() { return new Ripple; }
