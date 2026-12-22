using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Validation;

/// <summary>
/// 隔膜を外した後の、光速に近い速さで動く理想気体の流れの厳密解（Martí–Müller）。光速を1とする。
/// 左へ膨張波、右へ衝撃波が進み、面に沿う速さが無い場合だけを扱う。
/// </summary>
public sealed record RelativisticRiemannProblem(double HeatRatio, RelativisticState Left, RelativisticState Right)
{
    /// <summary>接触面の両側の密度、圧力と速さ、衝撃波の速さ。</summary>
    public (double LeftDensity, double RightDensity, double Pressure, double Speed, double ShockSpeed) Middle { get; } = Solve(HeatRatio, Left, Right);

    private static double Sound(double ratio, double density, double pressure) => Math.Sqrt(ratio * pressure / (density + ratio / (ratio - 1) * pressure));

    /// <summary>左の状態から、圧力が pressure になるまで膨張した所の、密度と速さ。</summary>
    private static (double Density, double Speed) Expand(double ratio, RelativisticState left, double pressure)
    {
        var root = Math.Sqrt(ratio - 1);
        double Curve(double sound) => Math.Pow((root + sound) / (root - sound), 2 / root);
        var density = left.Density * Math.Pow(pressure / left.Pressure, 1 / ratio);
        var v = left.Velocity.X;
        var kept = (1 + v) / (1 - v) * Curve(Sound(ratio, left.Density, left.Pressure)) / Curve(Sound(ratio, density, pressure));
        return (density, (kept - 1) / (kept + 1));
    }

    /// <summary>右の状態を衝撃波が押し縮め、圧力が pressure になった所の、密度、速さ、衝撃波の速さ。</summary>
    private static (double Density, double Speed, double Shock) Compress(double ratio, RelativisticState right, double pressure)
    {
        var (rho, p, v, w) = (right.Density, right.Pressure, right.Velocity.X, right.Gamma);
        var heat = 1 + ratio / (ratio - 1) * p / rho;
        var (rise, share) = (pressure - p, (ratio - 1) / ratio);
        // 質量、運動量、エネルギーの流れがつり合う条件（Taub の断熱曲線）。
        var (a, b, c) = (1 - share * rise / pressure, share * rise / pressure, -heat * heat - heat * rise / rho);
        var after = (-b + Math.Sqrt(b * b - 4 * a * c)) / (2 * a);
        var density = pressure / (share * (after - 1));
        var flow = Math.Sqrt(-rise / (after / density - heat / rho));
        var held = rho * rho * w * w;
        var shock = (held * v + flow * Math.Sqrt(flow * flow + held * (1 - v * v))) / (held + flow * flow);
        var turn = 1 / Math.Sqrt(1 - shock * shock);
        return (density, (heat * w * v + turn * rise / flow) / (heat * w + rise * (turn * v / flow + 1 / (rho * w))), shock);
    }

    private static (double, double, double, double, double) Solve(double ratio, RelativisticState left, RelativisticState right)
    {
        // 膨張波と衝撃波の後の速さが一致する圧力を探す。
        var (low, high) = (right.Pressure * (1 + 1e-9), left.Pressure);
        for (var i = 0; i < 200; i++)
        {
            var middle = (low + high) / 2;
            if (Expand(ratio, left, middle).Speed > Compress(ratio, right, middle).Speed) low = middle;
            else high = middle;
        }
        var (density, speed, shock) = Compress(ratio, right, low);
        return (Expand(ratio, left, low).Density, density, low, speed, shock);
    }

    /// <summary>隔膜からの距離 ÷ 時間が at の所の状態。</summary>
    public RelativisticState At(double at)
    {
        double Edge(double pressure)
        {
            var (density, speed) = Expand(HeatRatio, Left, pressure);
            var sound = Sound(HeatRatio, density, pressure);
            return (speed - sound) / (1 - speed * sound);
        }
        if (at >= Middle.ShockSpeed)
            return Right;
        if (at >= Middle.Speed)
            return new(Middle.RightDensity, new(Middle.Speed, 0, 0), Middle.Pressure);
        if (at >= Edge(Middle.Pressure))
            return new(Middle.LeftDensity, new(Middle.Speed, 0, 0), Middle.Pressure);
        if (at <= Edge(Left.Pressure))
            return Left;
        var (low, high) = (Middle.Pressure, Left.Pressure);
        for (var i = 0; i < 100; i++)
        {
            var middle = (low + high) / 2;
            if (Edge(middle) > at) low = middle;
            else high = middle;
        }
        var state = Expand(HeatRatio, Left, low);
        return new(state.Density, new(state.Speed, 0, 0), low);
    }
}
