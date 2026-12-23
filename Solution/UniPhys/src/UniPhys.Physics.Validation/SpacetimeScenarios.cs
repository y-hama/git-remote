using ILGPU.Runtime;
using UniPhys.Core;
using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Validation;

/// <summary>時空そのものを動かす計算（数値相対論）を、厳密解と比べる。単位は G = c = 1。</summary>
public static class SpacetimeScenarios
{
    private static readonly double[] flat = [1, 0, 0, 1, 0, 1], still = [0, 0, 0, 0, 0, 0];

    /// <summary>止まったブラックホールを並べた、始めの瞬間の時空（Brill–Lindquist の厳密解）。</summary>
    public static Func<Vector3D, SpacetimePoint> Holes(params (double Mass, Vector3D Position)[] holes) => p =>
    {
        var psi = 1 + holes.Sum(h => h.Mass / (2 * Math.Max((p - h.Position).Length, 1e-9)));
        return new(Math.Pow(psi, -4), flat, 1 / (psi * psi), Vector3D.Zero, 0, still, 0);
    };

    /// <summary>平らな時空を z の向きに進む弱い重力波。進んだ後の形と、同じ形をずらした厳密解との差 ÷ 高さ。</summary>
    /// <param name="cells">波の幅 1 の中の格子の数。</param>
    public static double WaveError(Accelerator accelerator, int cells, double height = 1e-3, double time = 0.5)
    {
        const double width = 0.2;
        double Wave(double s) => height * Math.Exp(-s * s / (width * width));
        double Rise(double s) => -2 * s / (width * width) * Wave(s);
        // 端の影響が、測る場所へ届かない広さにする。
        var half = time + 0.75;
        var n = 2 * (int)Math.Ceiling(half * cells);
        var grid = new SpacetimeGrid(n, 2 * half / n, half);
        using var solver = new SpacetimeSolver(accelerator, grid, p =>
        {
            var (h, slope) = (Wave(p.Z + time / 2), Rise(p.Z + time / 2));
            // 波は形を変えずに +z へ進むので、∂t = −∂z。K = −∂t γ / 2。
            return new(1, [1 + h, 0, 0, 1 - h, 0, 1], 1, Vector3D.Zero, 0, [slope / 2, 0, 0, -slope / 2, 0, 0], 0);
        });
        solver.Advance(time);
        var state = solver.Read();
        var worst = 0.0;
        for (var k = 0; k < n; k++)
        {
            var z = solver.Center(n / 2, n / 2, k).Z;
            if (Math.Abs(z) < 0.7)
                worst = Math.Max(worst, Math.Abs(state(n / 2, n / 2, k).Shape[0] - 1 - Wave(z - time / 2)));
        }
        return worst / height;
    }

    /// <summary>球の面積 ÷ 4π の平方根が R の場所での、落ち着いた後の時計の進み α（1+log の定常解、Hannam ほか 2008）。質量は 1。</summary>
    public static double SettledLapse(double radius)
    {
        const double flux = 1.5543095902183302;
        // α² = 1 − 2/R + C² e^α / R⁴ の解。
        // 流れの速さが 1+log の波の速さを超える所（R ≈ 1.543）の内側では、0 に近い側の解。
        var lapse = radius > 1.543 ? 1.2 : 0;
        for (var i = 0; i < 100; i++)
        {
            var f = lapse * lapse - 1 + 2 / radius - flux * Math.Exp(lapse) / Math.Pow(radius, 4);
            lapse -= f / (2 * lapse - flux * Math.Exp(lapse) / Math.Pow(radius, 4));
        }
        return lapse;
    }

    /// <summary>1つのブラックホールの x 軸の上の値。面積から決めた半径 R と、時計の進み α。</summary>
    public static IReadOnlyList<(double X, double Radius, double Lapse, double Theta)> Settle(Accelerator accelerator, int cells, double finest, double time, double reach = 40)
    {
        using var solver = new SpacetimeSolver(accelerator, new(cells, finest, reach, 0, true, true, true), Holes((1, Vector3D.Zero)));
        solver.Advance(time);
        var state = solver.Read();
        return [.. Enumerable.Range(0, cells / 2).Select(i =>
        {
            // 軸にいちばん近い列。軸からのずれは、向きを使って除く。
            var (p, v) = (solver.Center(i, 0, 0), state(i, 0, 0));
            var radius = p.Length;
            // 半径の向き n について、面に沿う長さの2乗は (跡 − nn の成分) / 2。
            var n = p * (1 / radius);
            var g = v.Shape;
            var along = g[0] * n.X * n.X + g[3] * n.Y * n.Y + g[5] * n.Z * n.Z + 2 * (g[1] * n.X * n.Y + g[2] * n.X * n.Z + g[4] * n.Y * n.Z);
            return (radius, radius * Math.Sqrt((g[0] + g[3] + g[5] - along) / 2 / v.Shrink), v.Lapse, v.Theta);
        })];
    }

    /// <summary>近くを回り合うところから始める、同じ重さの2つのブラックホール（QC-0、Baker ほか 2002）。全質量はほぼ 1。</summary>
    public static Puncture[] Binary { get; } = [new(0.453, new(1.1685, 0, 0), new(0, 0.3331, 0)), new(0.453, new(-1.1685, 0, 0), new(0, -0.3331, 0))];

    /// <summary>QC-0 が合体した後の自転と、失った質量の割合。cells は端から端までの格子の数。</summary>
    public static (double Turn, double Lost) Merge(Accelerator accelerator, int cells)
    {
        var data = new PunctureData(Binary);
        using var solver = new SpacetimeSolver(accelerator, new(cells, 5.76 / cells, 32, 1.4, MirrorZ: true, Depth: 0.2), data.At);
        solver.Advance(40);
        var whole = Horizon.Find(solver.Snapshot(), Vector3D.Zero, Horizon.Sphere(1.2));
        return whole is null ? (double.NaN, double.NaN) : (whole.Turn, 1 - whole.Mass / data.Mass);
    }

    /// <summary>止まって始まる2つが正面からぶつかった後の、鳴り終わりの角振動数と弱まる速さ。波の山が測る場所を過ぎてから読む。</summary>
    public static (double Turn, double Fade) HeadOn(Accelerator accelerator, int cells = 112)
    {
        var (_, moments) = Collide(accelerator, new(cells, 13.44 / cells, 50, 1.5, true, true, true), Still(3), 18, 75, 1, false);
        return Ringdown([.. moments.Where(m => m.Time > 48).Select(m => (m.Time, m.Wave.Plus))]);
    }

    /// <summary>止まって始まる、同じ重さの2つのブラックホール。</summary>
    public static Puncture[] Still(double apart) => [new(0.5, new(0, 0, apart / 2)), new(0.5, new(0, 0, -apart / 2))];

    /// <summary>ブラックホールの衝突の、時刻ごとの値。</summary>
    /// <param name="Wave">x 軸の上で測った Ψ4 × 距離。</param>
    /// <param name="Whole">全体を囲む地平面。まだ無ければ null。</param>
    public sealed record Moment(double Time, (double Plus, double Cross) Wave, Vector3D First, Horizon? Whole);

    /// <summary>ブラックホールの衝突を解く。radius は、波を測る距離。</summary>
    public static (double Radius, IReadOnlyList<Moment> Moments) Collide(Accelerator accelerator, SpacetimeGrid grid, Puncture[] holes, double radius, double end, double pause = 0.5, bool horizons = true, double damping = 1)
    {
        var data = new PunctureData(holes);
        using var solver = new SpacetimeSolver(accelerator, grid, data.At, damping: damping);
        var (middle, down) = (grid.MirrorY ? 0 : grid.Cells / 2, grid.MirrorZ ? 0 : grid.Cells / 2);
        var at = Enumerable.Range(0, grid.Count(grid.MirrorX)).MinBy(i => Math.Abs(solver.Center(i, middle, down).X - radius));
        var place = solver.Center(at, middle, down).Length;
        List<Moment> moments = [];
        var (first, whole) = (holes[0].Position, (Horizon?)null);
        while (solver.Time < end - 1e-6)
        {
            // ブラックホールの中心は、座標の流れに乗って動く。
            var before = solver.Snapshot().Shift(first);
            solver.Advance(solver.Time + pause);
            var space = solver.Snapshot();
            var guess = first - before * pause;
            first -= (before + space.Shift(guess)) * (pause / 2);
            var wave = solver.Waves()(at, middle, down);
            if (horizons && solver.Time > 20)
                whole = Horizon.Find(space, Vector3D.Zero, whole?.Shape ?? Horizon.Sphere(1.2));
            moments.Add(new(solver.Time, (wave.Plus * place, wave.Cross * place), first, whole));
        }
        return (place, moments);
    }

    /// <summary>鳴り終わりの波の、角振動数と弱まる速さ。e^{−γt} (a cos ωt + b sin ωt) との差の2乗和が最も小さくなる組。</summary>
    public static (double Turn, double Fade) Ringdown(IReadOnlyList<(double Time, double Wave)> signal)
    {
        double Miss(double turn, double fade)
        {
            double cc = 0, cs = 0, ss = 0, cy = 0, sy = 0, yy = 0;
            foreach (var (time, y) in signal)
            {
                var t = time - signal[0].Time;
                var (c, s) = (Math.Exp(-fade * t) * Math.Cos(turn * t), Math.Exp(-fade * t) * Math.Sin(turn * t));
                (cc, cs, ss, cy, sy, yy) = (cc + c * c, cs + c * s, ss + s * s, cy + c * y, sy + s * y, yy + y * y);
            }
            // 振幅 a、b は、差の2乗和が最も小さくなる値に決まる。
            return yy - (cy * cy * ss - 2 * cy * sy * cs + sy * sy * cc) / (cc * ss - cs * cs);
        }
        var (best, step) = ((Turn: 0.35, Fade: 0.08), 0.02);
        for (; step > 1e-6; step /= 2)
            for (var moved = true; moved;)
            {
                moved = false;
                foreach (var (dt, df) in ((double, double)[])[(step, 0), (-step, 0), (0, step), (0, -step)])
                    if (Miss(best.Turn + dt, best.Fade + df) < Miss(best.Turn, best.Fade))
                        (best, moved) = ((best.Turn + dt, best.Fade + df), true);
            }
        return best;
    }
}
