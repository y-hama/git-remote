using System.Numerics;
using ILGPU.Runtime;
using UniPhys.Core;
using UniPhys.Physics.Micro;

namespace UniPhys.Physics.Validation;

/// <summary>波動関数の検証に使う場面。単位は ħ = m = 1。</summary>
public static class WaveScenarios
{
    private static WaveGrid Line(int count, double length) => new(count, 1, 1, new(length / count, 1, 1));

    /// <summary>幅 width、波数 k の、最も広がりの小さい波束。粒子1個分。</summary>
    private static Func<Vector3D, Complex> Packet(double center, double width, double k) => p =>
        Math.Pow(2 * Math.PI * width * width, -0.25) * Math.Exp(-(p.X - center) * (p.X - center) / (4 * width * width)) * Complex.FromPolarCoordinates(1, k * p.X);

    /// <summary>|ψ|² で平均した位置と、広がり（標準偏差）。x の向き。</summary>
    public static (double Center, double Width) Spread(WaveSolver solver)
    {
        var (norm, first, second) = (0.0, 0.0, 0.0);
        var values = solver.Read();
        for (var i = 0; i < values.Length; i++)
        {
            var (density, x) = (values[i].Magnitude * values[i].Magnitude, solver.Grid.Position(i).X);
            (norm, first, second) = (norm + density, first + density * x, second + density * x * x);
        }
        return (first / norm, Math.Sqrt(second / norm - first / norm * (first / norm)));
    }

    /// <summary>何も無い所を進む波束の、位置と広がり。それぞれ理論で割った値。</summary>
    public static (double Center, double Width, double Norm) FreePacket(Accelerator accelerator, int count = 512, double time = 4)
    {
        const double width = 1, k = 3;
        using var solver = new WaveSolver(accelerator, Line(count, 60), Packet(-6, width, k), _ => 0);
        solver.Step(0.01, (int)Math.Round(time / 0.01));
        var (center, spread) = Spread(solver);
        return ((center + 6) / (k * time), spread / (width * Math.Sqrt(1 + time * time / (4 * Math.Pow(width, 4)))), solver.Totals().Norm);
    }

    /// <summary>ばねの中のコヒーレント状態を cycles 周させた時の、古典の軌道 x₀cos t とのずれの最大 ÷ x₀ と、広がりの変化の最大。</summary>
    public static (double Path, double Width, double Energy) CoherentState(Accelerator accelerator, int count = 256, double dt = 0.01, int cycles = 3)
    {
        const double start = 4;
        var still = Math.Sqrt(0.5);
        using var solver = new WaveSolver(accelerator, Line(count, 24), Packet(start, still, 0), p => p.X * p.X / 2);
        var first = solver.Totals().Energy;
        var steps = (int)Math.Ceiling(2 * Math.PI / 16 / dt);
        dt = 2 * Math.PI / 16 / steps;
        double path = 0, width = 0;
        for (var i = 1; i <= 16 * cycles; i++)
        {
            solver.Step(dt, steps);
            var (center, spread) = Spread(solver);
            path = Math.Max(path, Math.Abs(center / start - Math.Cos(2 * Math.PI * i / 16)));
            width = Math.Max(width, Math.Abs(spread / still - 1));
        }
        return (path, width, solver.Totals().Energy / first - 1);
    }

    /// <summary>高さ height、厚さ thick の壁に波束を当てた時に、通り抜けた割合と、その理論値。</summary>
    public static (double Passed, double Theory) Tunneling(Accelerator accelerator, double k = 2, double height = 2.5, double thick = 0.75, int fineness = 16)
    {
        const double width = 6, length = 256;
        var count = (int)length * fineness;
        var h = length / count;
        // 壁の端が、格子の点と点のちょうど間に来るようにする。
        using var solver = new WaveSolver(accelerator, Line(count, length), Packet(-40, width, k), p => p.X > -h / 2 && p.X < thick - h / 2 ? height : 0);
        // 当たって分かれるまで進める。
        solver.Step(0.005, (int)(2 * 40 / k / 0.005));
        var values = solver.Read();
        var passed = values.Select((c, i) => solver.Grid.Position(i).X > thick / 2 ? c.Magnitude * c.Magnitude * h : 0).Sum();
        // 波束に含まれる波数ごとの、通り抜ける割合の平均。
        double Through(double q)
        {
            var energy = q * q / 2;
            var inside = Complex.Sqrt(2 * (energy - height));
            var s = inside.Magnitude < 1e-9 ? thick * thick : (Complex.Sin(inside * thick) / inside * (Complex.Sin(inside * thick) / inside)).Real;
            return 1 / (1 + height * height * s / (q * q));
        }
        double sum = 0, weight = 0;
        for (var i = -4000; i <= 4000; i++)
        {
            var q = k + i / 4000.0 * 5 / (2 * width);
            var w = Math.Exp(-2 * width * width * (q - k) * (q - k));
            (sum, weight) = (sum + w * Through(q), weight + w);
        }
        return (passed, sum / weight);
    }

    /// <summary>ばねで閉じ込めた BEC の基底状態の、化学ポテンシャルと半径。それぞれ Thomas–Fermi の式で割った値。</summary>
    /// <param name="strength">相互作用の強さ × 粒子の数。</param>
    public static (double Chemical, double Radius, double Spread) ThomasFermi(Accelerator accelerator, double strength = 20_000, int count = 32)
    {
        var chemical = Math.Pow(15 * strength / (4 * Math.PI), 0.4) / 2;
        var radius = Math.Sqrt(2 * chemical);
        var h = 2.5 * radius / count;
        var grid = new WaveGrid(count, count, count, Vector3D.One * h);
        double Trap(Vector3D p) => Vector3D.Dot(p, p) / 2;
        using var solver = new WaveSolver(accelerator, grid, p => Math.Sqrt(Math.Max(0, chemical - Trap(p)) / strength + 1e-9), Trap, strength);
        // 虚時間の刻みが粗いと、分割の誤差で状態がゆがむ。粗い刻みで近づけてから、細かくする。
        foreach (var (dt, steps) in ((double, int)[])[(0.01, 60), (0.003, 150), (0.001, 200)])
            solver.Relax(dt, steps, 1);
        var density = solver.Read().Select(c => c.Magnitude * c.Magnitude).ToArray();
        // 広がり ⟨r²⟩ = 3R²/7 から半径を求める。
        var mean = density.Select((d, i) => d * Vector3D.Dot(grid.Position(i), grid.Position(i))).Sum() / density.Sum();
        var before = solver.Totals();
        solver.Step(0.002, 200);
        return (before.Chemical / chemical, Math.Sqrt(7 * mean / 3) / radius, solver.Totals().Energy / before.Energy - 1);
    }
}
