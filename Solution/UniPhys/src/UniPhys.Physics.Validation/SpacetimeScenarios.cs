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
        using var solver = new SpacetimeSolver(accelerator, new(cells, finest, reach, true, true, true), Holes((1, Vector3D.Zero)));
        solver.Advance(time);
        var state = solver.Read();
        return [.. Enumerable.Range(0, cells).Select(i =>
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

    /// <summary>止まった同じ重さの2つのブラックホール（全質量 1）の正面衝突。赤道面の x 軸の上で、時刻ごとの Ψ4 × 距離。</summary>
    public static (double Radius, IReadOnlyList<(double Time, double Wave, double Lapse)> Signal) Collide(Accelerator accelerator, int cells, double finest, double apart, double radius, double end, double reach = 60)
    {
        using var solver = new SpacetimeSolver(accelerator, new(cells, finest, reach, true, true, true), Holes((0.5, new(0, 0, apart / 2)), (0.5, new(0, 0, -apart / 2))));
        var at = Enumerable.Range(0, cells).MinBy(i => Math.Abs(solver.Center(i, 0, 0).X - radius));
        var place = solver.Center(at, 0, 0).Length;
        List<(double, double, double)> signal = [];
        while (solver.Time < end)
        {
            solver.Advance(solver.Time + 0.5);
            signal.Add((solver.Time, solver.Waves()(at, 0, 0).Plus * place, solver.Read()(0, 0, 0).Lapse));
        }
        return (place, signal);
    }
}
