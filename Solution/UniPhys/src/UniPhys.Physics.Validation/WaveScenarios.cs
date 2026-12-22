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
        return (passed, Transmission(k, height, thick, width));
    }

    /// <summary>位置の広がり width、波数 k の波束が、高さ height、厚さ thick の壁を通り抜ける割合の厳密解。波束に含まれる波数ごとの割合を平均する。</summary>
    public static double Transmission(double k, double height, double thick, double width)
    {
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
        return sum / weight;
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

    /// <summary>ばねで閉じ込めた平らな BEC を、角速度 spin の回る見方で基底状態に近づける。</summary>
    /// <returns>中心から半径の 7 割までにある量子渦の数と、ファインマン則（面積あたり Ω/π）の数。波動関数。</returns>
    public static (int Vortices, double Feynman, WaveGrid Grid, Complex[] Wave) Vortices(Accelerator accelerator, double spin = 0.85, double strength = 1000, int count = 128, int steps = 4000)
    {
        // 遠心力の分だけ、ばねが弱くなったように広がる。
        var hold = 1 - spin * spin;
        var chemical = Math.Sqrt(strength * hold / Math.PI);
        var radius = Math.Sqrt(2 * chemical / hold);
        var grid = new WaveGrid(count, count, 1, new(2.6 * radius / count, 2.6 * radius / count, 1));
        var random = new Random(7);
        Complex Start(Vector3D p) => Math.Sqrt(Math.Max(0, chemical - hold * Vector3D.Dot(p, p) / 2) / strength + 1e-6) * new Complex(1 + random.NextDouble() - 0.5, random.NextDouble() - 0.5);
        using var solver = new WaveSolver(accelerator, grid, Start, p => Vector3D.Dot(p, p) / 2, strength, spin);
        solver.Relax(0.01, steps, 1);
        solver.Relax(0.002, steps / 10, 1);
        var wave = solver.Read();
        var inner = 0.7 * radius;
        var found = 0;
        for (var y = 0; y + 1 < count; y++)
        for (var x = 0; x + 1 < count; x++)
        {
            var i = y * count + x;
            var p = grid.Position(i) + grid.Spacing * 0.5;
            if (p.X * p.X + p.Y * p.Y > inner * inner)
                continue;
            // 格子の1マスを1周した時に、位相が何回転するか。
            int[] loop = [i, i + 1, i + 1 + count, i + count, i];
            var turn = Enumerable.Range(0, 4).Sum(k => (wave[loop[k + 1]] / wave[loop[k]]).Phase);
            found += (int)Math.Round(turn / (2 * Math.PI));
        }
        return (found, spin * inner * inner, grid, wave);
    }

    /// <summary>2成分を一様に混ぜ、小さなむらを加えて時間を進めた時に、むらが何倍になるか。分かれる時は大きく育つ。</summary>
    /// <param name="ratio">違う成分の間の相互作用 ÷ 同じ成分の間の相互作用の幾何平均。1 が混ざるかどうかの境目。</param>
    public static double Unmixing(Accelerator accelerator, double ratio, double unequal = 1.5, double time = 20)
    {
        const int count = 256;
        const double length = 64, strength = 20, seed = 1e-3;
        var random = new Random(2);
        var phases = Enumerable.Range(1, 40).Select(_ => 2 * Math.PI * random.NextDouble()).ToArray();
        double Noise(double x) => phases.Select((a, k) => Math.Cos(2 * Math.PI * (k + 1) * x / length + a)).Sum() * seed / Math.Sqrt(phases.Length / 2.0);
        // 混ざった状態がつり合うように、g が違う2成分の密度を、押し合う力が同じになる比にする。
        var (g1, g2) = (strength, strength * unequal);
        using var solver = new WaveSolver(accelerator, Line(count, length), [p => Math.Sqrt(1 + Noise(p.X)), p => Math.Sqrt(1 - Noise(p.X))], _ => 0, new(g1, g2, ratio * Math.Sqrt(g1 * g2)));
        double Uneven()
        {
            var density = solver.Read().Take(count).Select(c => c.Magnitude * c.Magnitude).ToArray();
            var mean = density.Average();
            return Math.Sqrt(density.Average(d => (d - mean) * (d - mean))) / mean;
        }
        var first = Uneven();
        var most = 0.0;
        for (var i = 0; i < 20; i++)
        {
            solver.Step(0.002, (int)(time / 20 / 0.002));
            most = Math.Max(most, Uneven());
        }
        return most / first;
    }

    /// <summary>2つの井戸の右側に BEC を全部入れて動かした時の、（右 − 左）÷ 全体 の最小値。左へ移れば −1 に近づき、移れなければ正のままになる。</summary>
    /// <param name="ratio">平均場の2準位の理論での Λ（相互作用 ÷ 行き来の速さ）。2 を超えると、反対側へ移れなくなる（自己捕獲）。</param>
    /// <param name="height">壁の高さ。井戸の間を移る速さが遅いほど、2準位の理論が前提とする状態に近い。</param>
    /// <param name="half">井戸の中心までの距離。</param>
    public static double SelfTrapping(Accelerator accelerator, double ratio, double height = 5, double half = 1.8)
    {
        const int count = 64;
        double Wells(Vector3D p) => height * Math.Pow(p.X * p.X / (half * half) - 1, 2);
        var line = Line(count, 9);
        // 相互作用の無い時の、左右対称な状態と反対称な状態。
        (Complex[] Wave, double Energy) Level(bool odd)
        {
            using var solver = new WaveSolver(accelerator, line, p => Math.Exp(-(p.X - half) * (p.X - half)) + (odd ? -1 : 1) * Math.Exp(-(p.X + half) * (p.X + half)), Wells);
            solver.Relax(0.01, 1500, 1);
            solver.Relax(0.002, 1000, 1);
            return (solver.Read(), solver.Totals().Energy);
        }
        var (even, uneven) = (Level(false), Level(true));
        var right = even.Wave.Zip(uneven.Wave, (a, b) => (a + b) / Math.Sqrt(2)).ToArray();
        var gap = uneven.Energy - even.Energy;
        // Λ = g N ∫φ⁴ / ΔE。
        var strength = ratio * gap / (right.Sum(c => Math.Pow(c.Magnitude, 4)) * line.Cell);
        using var moving = new WaveSolver(accelerator, line, p => right[(int)Math.Round(p.X / line.Spacing.X) + count / 2], Wells, strength);
        var least = 1.0;
        const double dt = 0.02;
        // 行き来の周期の1.5倍まで動かす。境目に近いほど、移るのに時間がかかる。
        var stride = (int)Math.Ceiling(2 * Math.PI / gap / 40 / dt);
        for (var i = 0; i < 60 && least > -0.5; i++)
        {
            moving.Step(dt, stride);
            var density = moving.Read().Select(c => c.Magnitude * c.Magnitude * line.Cell).ToArray();
            var side = density.Select((d, k) => line.Position(k).X >= 0 ? d : -d).Sum() / density.Sum();
            least = Math.Min(least, side);
        }
        return least;
    }

    /// <summary>温度 temperature の周りとつり合った、相互作用の無い波の粒子の数と運動エネルギー。どちらも、成分ごとに T/(ε−μ) になるという厳密な値で割る。</summary>
    public static (double Norm, double Kinetic) Equipartition(Accelerator accelerator, int count = 16, double temperature = 0.7, double chemical = -0.5, int samples = 100)
    {
        var grid = new WaveGrid(count, count, count, new(1, 1, 1));
        using var solver = new WaveSolver(accelerator, grid, _ => 0, _ => 0);
        solver.Thermalize(temperature, chemical, 1, 0.01, 800);
        var (norm, kinetic) = (0.0, 0.0);
        for (var i = 0; i < samples; i++)
        {
            solver.Thermalize(temperature, chemical, 1, 0.01, 20);
            var now = solver.Totals();
            (norm, kinetic) = (norm + now.Norm / samples, kinetic + now.Kinetic / samples);
        }
        var levels = Levels(grid);
        return (norm / levels.Sum(e => temperature / (e - chemical)), kinetic / levels.Sum(e => e * temperature / (e - chemical)));
    }

    /// <summary>
    /// 弱く反発し合う波を冷やした時の、全体の密度と、1つの状態にそろった粒子の割合。
    /// 弱い極限では、割合は 1 − （そろわずにいられる密度の上限）÷ 密度 になり、密度が上限より低ければ 0 になる。
    /// </summary>
    /// <param name="chemical">上限の密度での反発の分を引いた化学ポテンシャル ÷ 相互作用の強さ。正なら、およそその密度がそろう。</param>
    public static (double Density, double Fraction, double Theory) Condensation(Accelerator accelerator, double chemical, int count = 16, double temperature = 1, double strength = 0.05, int samples = 200)
    {
        var grid = new WaveGrid(count, count, count, new(1, 1, 1));
        var most = Levels(grid).Where(e => e > 0).Sum(e => temperature / e) / grid.Count;
        using var solver = new WaveSolver(accelerator, grid, _ => Math.Sqrt(Math.Max(0, chemical)), _ => 0, strength);
        var level = strength * (2 * most + chemical);
        solver.Thermalize(temperature, level, 1, 0.01, 8000);
        var (density, still) = (0.0, 0.0);
        for (var i = 0; i < samples; i++)
        {
            solver.Thermalize(temperature, level, 1, 0.01, 50);
            var now = solver.Read();
            var mean = now.Aggregate(Complex.Zero, (a, b) => a + b) / now.Length;
            density += now.Average(c => c.Real * c.Real + c.Imaginary * c.Imaginary) / samples;
            still += (mean.Real * mean.Real + mean.Imaginary * mean.Imaginary) / samples;
        }
        return (density, still / density, Math.Max(0, 1 - most / density));
    }

    /// <summary>周期的な箱に入る波の、成分ごとの運動エネルギー。</summary>
    private static double[] Levels(WaveGrid grid)
    {
        static double Of(int i, int n, double h) => Math.Pow(2 * Math.PI * (i < n / 2 ? i : i - n) / (n * h), 2) / 2;
        return [.. from z in Enumerable.Range(0, grid.Z) from y in Enumerable.Range(0, grid.Y) from x in Enumerable.Range(0, grid.X)
                   select Of(x, grid.X, grid.Spacing.X) + Of(y, grid.Y, grid.Spacing.Y) + Of(z, grid.Z, grid.Spacing.Z)];
    }
}
