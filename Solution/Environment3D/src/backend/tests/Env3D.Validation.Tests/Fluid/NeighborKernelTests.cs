using Env3D.Core.Mathematics;
using Env3D.Physics.Fluid.Sph;
using Env3D.Simulation.Modules;

namespace Env3D.Validation.Tests.Fluid;

/// <summary>S09-T01: 近傍探索 (総当たりと一致・決定的) と Wendland C2 核関数 (正規化・勾配)。</summary>
public sealed class NeighborKernelTests
{
    private static Vec3d[] Points(int n, double size, ulong seed)
    {
        var x = new Vec3d[n];
        for (int i = 0; i < n; i++)
            x[i] = new Vec3d(CounterRandom.Uniform(seed, (ulong)i, 0UL, 0UL) - 0.5, CounterRandom.Uniform(seed, (ulong)i, 1UL, 0UL) - 0.5, CounterRandom.Uniform(seed, (ulong)i, 2UL, 0UL) - 0.5) * size;
        return x;
    }

    [Theory]
    [InlineData(2000, 1.0, 0.1)]
    [InlineData(3000, 50.0, 0.7)]   // 負の座標・遠い位置・空のセルが多い
    public void Neighbors_MatchBruteForce(int n, double size, double h)
    {
        var x = Points(n, size, 3);
        x[5] = x[6];   // 同じ位置の粒子
        var g = new NeighborGrid();
        g.Build(x, h);
        for (int i = 0; i < n; i++)
        {
            var expected = Enumerable.Range(0, n).Where(j => (x[i] - x[j]).LengthSquared < h * h).ToArray();
            Assert.Equal(expected, g.Of(i).ToArray());
        }
    }

    /// <summary>粒子ごとの半径の近傍 (気体用): |r_ij| &lt; max(R_i, R_j) の対称な近傍が総当たりと一致 (半径 0 の粒子・周期境界を含む)。</summary>
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void VariableRadiusNeighbors_MatchBruteForce(bool periodic)
    {
        var box = new PeriodicBox(new Vec3d(-0.5, -0.5, -0.5), new Vec3d(1, 1, 1));
        var x = Points(2000, 1, 7).Select(p => periodic ? box.Wrap(p) : p).ToArray();
        var rnd = new Random(3);
        var r = x.Select((_, i) => i % 50 == 0 ? 0 : 0.04 + 0.2 * Math.Pow(rnd.NextDouble(), 3)).ToArray();   // 0.04〜0.24、境界の粒子は 0
        var g = new NeighborGrid();
        g.Build(x, r, periodic ? box : null);
        for (int i = 0; i < x.Length; i++)
        {
            var expected = Enumerable.Range(0, x.Length).Where(j =>
            {
                double d2 = periodic ? box.Delta(x[i] - x[j]).LengthSquared : (x[i] - x[j]).LengthSquared;
                double m = Math.Max(r[i], r[j]);
                return d2 < m * m;
            }).ToArray();
            Assert.Equal(expected, g.Of(i).ToArray());
        }
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void PeriodicNeighbors_MatchBruteForce(bool periodicY)
    {
        var box = new PeriodicBox(new Vec3d(-0.5, -0.5, -0.5), new Vec3d(1, 1, 0.45), Y: periodicY);
        var x = Points(1500, 1, 5).Select(p => box.Wrap(new Vec3d(p.X, p.Y, p.Z * 0.45))).ToArray();
        double h = 0.13;
        var g = new NeighborGrid();
        g.Build(x, h, box);
        for (int i = 0; i < x.Length; i++)
        {
            var expected = Enumerable.Range(0, x.Length).Where(j => box.Delta(x[i] - x[j]).LengthSquared < h * h).ToArray();
            Assert.Equal(expected, g.Of(i).ToArray());
        }
    }

    [Fact]
    public void Neighbors_AreDeterministic()
    {
        var x = Points(20000, 1, 9);
        var a = new NeighborGrid(); a.Build(x, 0.05);
        var b = new NeighborGrid(); b.Build(x, 0.05);
        int n = x.Length;
        Assert.Equal(a.Start.AsSpan(0, n + 1).ToArray(), b.Start.AsSpan(0, n + 1).ToArray());
        Assert.Equal(a.Neighbors.AsSpan(0, a.Start[n]).ToArray(), b.Neighbors.AsSpan(0, b.Start[n]).ToArray());
        // 作り直しても (前の配列を使い回しても) 同じ
        a.Build(Points(500, 1, 1), 0.2);
        a.Build(x, 0.05);
        Assert.Equal(a.Neighbors.AsSpan(0, a.Start[n]).ToArray(), b.Neighbors.AsSpan(0, b.Start[n]).ToArray());
    }

    [Fact]
    public void Kernel_IsNormalized()
    {
        var k = new WendlandC2(1.0);
        // 格子の総和で ∫ W dV (間隔 d が H より十分小さい)
        double d = 0.05, sum = 0;
        int m = (int)Math.Ceiling(1 / d);
        for (int a = -m; a <= m; a++)
            for (int b = -m; b <= m; b++)
                for (int c = -m; c <= m; c++)
                    sum += k.W(new Vec3d(a, b, c).Length * d);
        Assert.Equal(1, sum * d * d * d, 1e-3);
        Assert.Equal(0, k.W(1.0));
        Assert.True(k.W(0) > k.W(0.5));
    }

    [Fact]
    public void Gradient_MatchesFiniteDifference()
    {
        var k = new WendlandC2(0.3);
        var r = new Vec3d(0.1, -0.05, 0.12);
        var g = k.Gradient(r);
        double e = 1e-6;
        var fd = new Vec3d(
            (k.W((r + new Vec3d(e, 0, 0)).Length) - k.W((r - new Vec3d(e, 0, 0)).Length)) / (2 * e),
            (k.W((r + new Vec3d(0, e, 0)).Length) - k.W((r - new Vec3d(0, e, 0)).Length)) / (2 * e),
            (k.W((r + new Vec3d(0, 0, e)).Length) - k.W((r - new Vec3d(0, 0, e)).Length)) / (2 * e));
        Assert.True((g - fd).Length < 1e-6 * g.Length, $"{g} {fd}");
        Assert.Equal(Vec3d.Zero, k.Gradient(Vec3d.Zero));
    }
}
