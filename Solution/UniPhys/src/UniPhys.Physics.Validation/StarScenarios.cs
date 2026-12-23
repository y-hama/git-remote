using ILGPU.Runtime;
using UniPhys.Core;
using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Validation;

/// <summary>星の集まりの検証に使う場面。重力定数、全質量、Plummer 球の大きさを1とする単位。</summary>
public static class StarScenarios
{
    /// <summary>つり合った星団（Plummer 球）。</summary>
    public static Star[] Plummer(int count, int seed = 1) => [.. StarField.Cluster(count, seed).Select(p => new Star(p.Mass, p.Position, p.Velocity))];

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
