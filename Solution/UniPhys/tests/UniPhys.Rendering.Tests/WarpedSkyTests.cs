using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Fields;

namespace UniPhys.Rendering.Tests;

/// <summary>計算した時空ごしに見える星空（Q-14〜Q-16）。長さは GM/c² を1とする。</summary>
public sealed class WarpedSkyTests : IDisposable
{
    private const double away = 60, reach = 14;
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private readonly WarpedSky tracer;

    public WarpedSkyTests() => tracer = new(devices.AcceleratorFor(DeviceRole.Rendering));

    public void Dispose()
    {
        tracer.Dispose();
        devices.Dispose();
    }

    /// <summary>回らないブラックホールを、空間がどの向きにも同じに見える座標で表した時空。</summary>
    private static SpacetimePoint Still(Vector3D p)
    {
        var small = 1 / (2 * Math.Max(p.Length, 1e-9));
        return new(Math.Pow(1 + small, -4), [1, 0, 0, 1, 0, 1], (1 - small) / (1 + small), Vector3D.Zero, 0, new double[6], 0);
    }

    /// <summary>中心から衝突径数 b の所を通る光が曲がる角。近づく道と離れる道の積分を、u = 1/r で行う。</summary>
    private static double Bend(double b)
    {
        // b² = r³/(r − 2) の、最も近づく距離。
        var (low, high) = (3.0, b);
        for (var i = 0; i < 60; i++)
            (low, high) = low * low * low / (low - 2) is var q && q < b * b ? ((low + high) / 2 is var m && m * m * m / (m - 2) < b * b ? (m, high) : (low, m)) : (low, (low + high) / 2);
        var top = 1 / low;
        // u = top (1 − s²) とすると、端で割り切れる。
        const int cells = 4000;
        var sum = 0.0;
        for (var i = 0; i < cells; i++)
        {
            var s = (i + 0.5) / cells;
            var u = top * (1 - s * s);
            sum += 2 * top * s / Math.Sqrt(1 / (b * b) - u * u * (1 - 2 * u)) / cells;
        }
        return 2 * sum - Math.PI;
    }

    /// <summary>+Y の向きを見て、横へ1本ずつずらした光線の、衝突径数と、曲がった角。角が null なら、地平面から来た光。</summary>
    private (double Impact, double? Bent, double Shift)[] Row(WarpedSpace space, double fov = 0.5)
    {
        const int size = 641;
        var camera = new Camera(new(0, -away, 0), Vector3D.UnitX, Vector3D.UnitZ, Vector3D.UnitY, fov, away);
        var seen = tracer.Follow(camera, space, size, size);
        // その場で測った角と、衝突径数の関係。
        var small = 1 / (2 * away);
        var (area, slow) = (away * Math.Pow(1 + small, 2), (1 - small) / (1 + small));
        return [.. Enumerable.Range(0, seen.GetLength(0)).Select(i =>
        {
            var to = camera.Direction(2 * i + 0.5, size / 2.0, size, size);
            var (way, shift) = seen[i, size / 4];
            var bent = Math.Atan2(to.X, to.Y) - Math.Atan2(way.X, way.Y);
            return (Math.Abs(to.X) * area / slow, shift > 0 ? (double?)Math.Abs(Math.IEEERemainder(bent, 2 * Math.PI)) : null, shift * slow);
        })];
    }

    private static void Check((double Impact, double? Bent, double Shift)[] row, double loose)
    {
        var edge = Math.Sqrt(27);
        // カメラから見た向きと、遠くまで離れた時の向きの差は、カメラまでの残りの曲がり（およそ 2/距離 × 衝突径数/距離）を除いて、理論の角になる。
        foreach (var (impact, bent, shift) in row)
        {
            if (Math.Abs(impact - edge) < 0.3)
                continue;
            Assert.True(impact < edge == bent is null, $"衝突径数 {impact}");
            if (bent is not { } angle || impact < 5.5)
                continue;
            // 影の縁をかすめて何度も回る光は、時空が動く間に長くとどまる。
            if (impact > 6)
                Assert.Equal(1, shift, 0.001 * loose);

            var full = Bend(impact);
            // 影のすぐそばでは、わずかなずれが大きな角の差になるので、衝突径数のずれも許す。
            if (full < 3)
                Assert.Equal(Math.Abs(Math.IEEERemainder(full - Rest(impact), 2 * Math.PI)), angle, loose * (0.001 * full + Bend(impact) - Bend(1.001 * impact)));
        }
    }

    /// <summary>カメラより外で曲がるはずだった角。</summary>
    private static double Rest(double b)
    {
        var (area, sum) = (away * Math.Pow(1 + 1 / (2 * away), 2), 0.0);
        for (var i = 0; i < 1000; i++)
            sum += 1 / area / 1000 / Math.Sqrt(1 / (b * b) - ((i + 0.5) / 1000 / area is var u ? u * u * (1 - 2 * u) : 0));
        // 平らな時空なら、その場の角と同じだけ回る。
        return sum - Math.Asin(b / area * Math.Sqrt(1 - 2 / area));
    }

    /// <summary>Q-14: 止まっているブラックホールの、影の大きさと、光の曲がる角。</summary>
    [Fact]
    public void A_still_hole_bends_light_as_the_theory_says()
    {
        var grid = new SpacetimeGrid(64, 0.15, 32, 2);
        var recorder = new WarpRecorder(grid, reach, 1, 0);
        recorder.Add(0, (i, j, k) => Still(new(grid.Map(grid.Offset(i, false), 0).Place, grid.Map(grid.Offset(j, false), 1).Place, grid.Map(grid.Offset(k, false), 2).Place)));
        var row = Row(recorder.Space(new(Vector3D.Zero, QuaternionD.Identity), 1, 0));
        Check(row, 1);
    }

    /// <summary>CPU でまとめて計算する速い方法と、GPU と同じ方法の結果が一致する。</summary>
    [Fact]
    public void The_fast_way_on_the_cpu_agrees_with_the_kernel()
    {
        var grid = new SpacetimeGrid(48, 0.2, 32, 2, true, false, true);
        var recorder = new WarpRecorder(grid, reach, 1, 0.5);
        for (var time = 0; time < 3; time++)
            recorder.Add(time, (i, j, k) => Still(new(grid.Map(grid.Offset(i, true), 0).Place, grid.Map(grid.Offset(j, false), 1).Place, grid.Map(grid.Offset(k, true), 2).Place)) with { Shift = new(0.01 * time, 0.02, -0.01) });
        var space = recorder.Space(new(Vector3D.Zero, QuaternionD.Identity), 1, reach + 6);
        var camera = new Camera(new(0, -away, 0), Vector3D.UnitX, Vector3D.UnitZ, Vector3D.UnitY, 0.5, away);
        using var plain = new WarpedSky(devices.AcceleratorFor(DeviceRole.Rendering), wide: false);
        var (fast, slow) = (tracer.Follow(camera, space, 96, 96), plain.Follow(camera, space, 96, 96));
        var far = 0;
        foreach (var (a, b) in fast.Cast<(Vector3D Way, double Shift)>().Zip(slow.Cast<(Vector3D Way, double Shift)>()))
            if (Math.Abs(a.Shift - b.Shift) > 1e-3 || (a.Way - b.Way).Length > 2e-3)
                far++;
        // 影の縁をかすめる光は、わずかな丸めの差で行き先が変わる。
        Assert.True(far <= fast.Length / 100, $"{far}/{fast.Length}");
    }

    /// <summary>Q-15: 揺れ動く座標で表しても、止まったブラックホールの見え方は変わらない。時刻ごとに違う時空を、正しい時刻で読んでいることの確認。</summary>
    [Fact]
    public void Swaying_coordinates_do_not_change_the_view()
    {
        // 新しい位置 = p + 揺れ × w(r)。遠くでは揺れない。
        const double size = 0.8, pace = 0.35, wide = 5;
        static double Share(double r) => Math.Exp(-Math.Pow(r / wide, 4));
        var grid = new SpacetimeGrid(64, 0.15, 32, 3);
        var recorder = new WarpRecorder(grid, reach, 1, 0);
        for (var time = -42.0; time < 0.1; time += 0.4)
        {
            var (sway, rate) = (size * Math.Sin(pace * time), size * pace * Math.Cos(pace * time));
            recorder.Add(time, (i, j, k) =>
            {
                var place = new Vector3D(grid.Map(grid.Offset(i, false), 0).Place, grid.Map(grid.Offset(j, false), 1).Place, grid.Map(grid.Offset(k, false), 2).Place);
                var p = place;
                for (var n = 0; n < 8; n++)
                    p = place - new Vector3D(sway * Share(p.Length), 0, 0);
                var still = Still(p);
                // 新しい x を元の位置で微分したもの。L = 1 + e v。
                var r = p.Length;
                var v = p * (sway * Share(r) * -4 * r * r / Math.Pow(wide, 4));
                // 計量は、逆行列 1 − e v / (1 + vₓ) で両側から挟む。
                var scale = 1 / (1 + v.X);
                double[] a = [scale, -v.Y * scale, -v.Z * scale];
                var g = new[] { a[0] * a[0], a[0] * a[1], a[0] * a[2], 1 + a[1] * a[1], a[1] * a[2], 1 + a[2] * a[2] };
                var volume = Math.Cbrt(scale * scale);
                return new(still.Shrink / volume, [.. g.Select(q => q / volume)], still.Lapse, new(-rate * Share(r), 0, 0), 0, new double[6], 0);
            });
        }
        Check(Row(recorder.Space(new(Vector3D.Zero, QuaternionD.Identity), 1, reach + 5)), 4);
    }

    /// <summary>Q-16: アインシュタイン方程式を解いて、座標が動いていく間も、1つのブラックホールは、理論どおりの大きさの影を作る。</summary>
    [Fact]
    public void A_computed_hole_casts_the_right_shadow()
    {
        var grid = new SpacetimeGrid(48, 0.16, 32, 1, true, true, true);
        using var solver = new SpacetimeSolver(devices.AcceleratorFor(DeviceRole.Rendering), grid, new PunctureData([new(1, Vector3D.Zero)]).At);
        var recorder = new WarpRecorder(grid, reach, 1, 0);
        for (var step = 0; solver.Time < 40; step++)
        {
            if (step % 8 == 0)
                recorder.Add(solver.Time, solver.Read());
            solver.Step(solver.LongestStep);
        }
        Check(Row(recorder.Space(new(Vector3D.Zero, QuaternionD.Identity), 1, solver.Time)), 15);
    }
}
