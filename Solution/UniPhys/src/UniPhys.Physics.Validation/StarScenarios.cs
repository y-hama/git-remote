using ILGPU.Runtime;
using UniPhys.Core;
using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Validation;

/// <summary>星の集まりの検証に使う場面。重力定数、全質量、Plummer 球の大きさを1とする単位。</summary>
public static class StarScenarios
{
    /// <summary>つり合った星団（Plummer 球）。位置と速度を、分布の式から引く（Aarseth–Hénon–Wielen 1974）。</summary>
    public static Star[] Plummer(int count, int seed = 1)
    {
        var dice = new Random(seed);
        Vector3D Any(double length)
        {
            var (z, angle) = (2 * dice.NextDouble() - 1, 2 * Math.PI * dice.NextDouble());
            var side = Math.Sqrt(1 - z * z);
            return length * new Vector3D(side * Math.Cos(angle), side * Math.Sin(angle), z);
        }
        var stars = new Star[count];
        for (var i = 0; i < count; i++)
        {
            // 内側にある質量の割合を等間隔に取り、星の数による偏りを減らす。ごく遠くの星は除く。
            var inside = (i + 0.5) / count * 0.999;
            var r = 1 / Math.Sqrt(Math.Pow(inside, -2.0 / 3) - 1);
            double share;
            do
                share = dice.NextDouble();
            while (0.1 * dice.NextDouble() > share * share * Math.Pow(1 - share * share, 3.5));
            stars[i] = new(1.0 / count, Any(r), Any(share * Math.Sqrt(2) * Math.Pow(1 + r * r, -0.25)));
        }
        var (center, drift) = (Vector3D.Zero, Vector3D.Zero);
        foreach (var s in stars)
            (center, drift) = (center + s.Position * s.Mass, drift + s.Velocity * s.Mass);
        return [.. stars.Select(s => s with { Position = s.Position - center, Velocity = s.Velocity - drift })];
    }

    /// <summary>星団を time だけ進めた時の、2 × 運動エネルギー ÷ 位置エネルギーの大きさ（つり合っていれば 1）の時間の平均、エネルギーのずれ、半分の質量が入る半径 ÷ 理論値の時間の平均。</summary>
    public static (double Virial, double Energy, double HalfRadius) Cluster(Accelerator accelerator, int count = 4096, double time = 10)
    {
        const double dt = 0.01;
        using var solver = new StarSolver(accelerator, Plummer(count), softening: 0.02);
        var (kinetic, potential, _) = solver.Totals();
        var first = kinetic + potential;
        double virial = 0, half = 0, worst = 0;
        const int looks = 20;
        for (var i = 0; i < looks; i++)
        {
            solver.Step(dt, (int)(time / dt / looks));
            (kinetic, potential, _) = solver.Totals();
            virial += -2 * kinetic / potential / looks;
            worst = Math.Max(worst, Math.Abs((kinetic + potential) / first - 1));
            half += solver.Read().Select(s => s.Position.Length).Order().ElementAt(count / 2) / looks;
        }
        return (virial, worst, half / (1 / Math.Sqrt(Math.Pow(0.5 * 0.999, -2.0 / 3) - 1)));
    }

    /// <summary>離心率 0.5 の楕円を回る2つの星が、10 周した後の位置のずれ ÷ 長半径。</summary>
    public static double Pair(Accelerator accelerator)
    {
        const double e = 0.5;
        var v = Math.Sqrt((1 + e) / (1 - e));
        Star[] stars = [new(0.6, new(0.4 * (1 - e), 0, 0), new(0, 0.4 * v, 0)), new(0.4, new(-0.6 * (1 - e), 0, 0), new(0, -0.6 * v, 0))];
        using var solver = new StarSolver(accelerator, stars);
        const int steps = 20000;
        solver.Step(20 * Math.PI / steps, steps);
        return (solver.Read()[0].Position - stars[0].Position).Length;
    }
}
