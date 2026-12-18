using Env3D.Core.Mathematics;
using Env3D.Physics.Fluid.Sph;
using Xunit.Abstractions;

namespace Env3D.Validation.Tests.Fluid;

/// <summary>S09-T06 液体の表面: 等値面の位置 (箱の面・球の半径)、閉じていること、体積、決定性。</summary>
public sealed class FluidSurfaceTests(ITestOutputHelper output)
{
    private static Vec3d[] Box(int nx, int ny, int nz, double d)
    {
        var x = new List<Vec3d>();
        for (int k = 0; k < nz; k++) for (int j = 0; j < ny; j++) for (int i = 0; i < nx; i++)
            x.Add(new Vec3d((i + 0.5) * d, (j + 0.5) * d, (k + 0.5) * d));
        return [.. x];
    }

    /// <summary>箱 [0, L]³ を間隔 d の粒子で満たすと、面の中ほどの等値面は液体の体積の境界 (x = 0, L) にある (間隔の 0.1 倍以内)。</summary>
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void BoxFaces_AreAtVolumeBoundary(bool anisotropic)
    {
        double d = 0.01; int m = 16; double l = m * d;
        var (v, idx) = FluidSurface.Extract(Box(m, m, m, d), new FluidSurface.Options(d) { Anisotropic = anisotropic });
        Assert.NotEmpty(idx);
        // 面の中ほど (端から 3d 以上内側) の頂点の位置
        double maxErr = 0;
        int count = 0;
        foreach (var p in v)
        {
            bool midY = p.Y > 3 * d && p.Y < l - 3 * d, midZ = p.Z > 3 * d && p.Z < l - 3 * d;
            if (!(midY && midZ)) continue;
            double e = Math.Min(Math.Abs(p.X), Math.Abs(p.X - l));
            maxErr = Math.Max(maxErr, e); count++;
        }
        output.WriteLine($"異方性 {anisotropic}: 頂点 {v.Length}、三角形 {idx.Length / 3}、面の位置の誤差の最大 {maxErr / d:F3} d ({count} 点)");
        Assert.True(count > 100);
        Assert.True(maxErr < 0.1 * d, $"{maxErr / d:F3} d");
        // 体積: 辺と角が核関数の半径ほど丸くなる分だけ小さい (16 × 16 × 16 粒子で 3.4%)
        double vol = FluidSurface.Volume(v, idx);
        output.WriteLine($"体積 {vol / (l * l * l):F4} (粒子の体積を 1)");
        Assert.InRange(vol / (l * l * l), 0.95, 1.0);
    }

    /// <summary>球を格子の粒子で満たすと、等値面の平均の半径が粒子の体積と同じ体積の球の半径と一致する (間隔の 0.1 倍)。</summary>
    [Fact]
    public void Sphere_RadiusMatchesParticleVolume()
    {
        double d = 0.01, r0 = 0.1;
        var x = Box(24, 24, 24, d).Select(p => p - new Vec3d(0.12, 0.12, 0.12)).Where(p => p.Length < r0).ToArray();
        double rv = Math.Cbrt(3 * x.Length * d * d * d / (4 * Math.PI));
        double Spread(bool an, out double mean)
        {
            var (v, idx) = FluidSurface.Extract(x, new FluidSurface.Options(d) { Anisotropic = an });
            var rs = v.Select(p => p.Length).ToArray();
            mean = rs.Average();
            double m = mean;
            return Math.Sqrt(rs.Select(r => (r - m) * (r - m)).Average());
        }
        double sdA = Spread(true, out double meanA), sdI = Spread(false, out double meanI);
        output.WriteLine($"体積の半径 {rv / d:F3} d、平均の半径: 異方性 {meanA / d:F3} d (ばらつき {sdA / d:F3} d)、等方 {meanI / d:F3} d (ばらつき {sdI / d:F3} d)");
        Assert.True(Math.Abs(meanA - rv) < 0.1 * d, $"{(meanA - rv) / d:F3} d");
        Assert.True(Math.Abs(meanI - rv) < 0.1 * d, $"{(meanI - rv) / d:F3} d");
        // 半径のばらつき (格子の階段) は間隔の 0.2 倍以内
        Assert.True(sdA < 0.2 * d && sdI < 0.2 * d);
    }

    /// <summary>メッシュは閉じている (どの辺もちょうど 2 つの三角形が逆向きに使う) ので、屈折する透明な物体として描ける。</summary>
    [Fact]
    public void Mesh_IsClosedAndConsistentlyOriented()
    {
        double d = 0.01;
        var x = Box(10, 6, 8, d).Concat([new Vec3d(0.2, 0.2, 0.2)]).ToArray();   // 離れた 1 粒子 (飛沫) も閉じた面になる
        var (v, idx) = FluidSurface.Extract(x, new FluidSurface.Options(d));
        var edges = new Dictionary<(int, int), int>();
        for (int k = 0; k < idx.Length; k += 3)
            for (int e = 0; e < 3; e++)
            {
                int a = idx[k + e], b = idx[k + (e + 1) % 3];
                edges[(a, b)] = edges.GetValueOrDefault((a, b)) + 1;
            }
        Assert.All(edges, kv => { Assert.Equal(1, kv.Value); Assert.True(edges.ContainsKey((kv.Key.Item2, kv.Key.Item1)), $"開いた辺 {kv.Key}"); });
        Assert.True(FluidSurface.Volume(v, idx) > 0, "表が内側を向いている");
    }

    [Fact]
    public void Deterministic()
    {
        var x = Box(12, 12, 12, 0.01).Select((p, i) => p + 0.002 * new Vec3d(Math.Sin(i), Math.Cos(3 * i), Math.Sin(7 * i))).ToArray();
        var a = FluidSurface.Extract(x, new FluidSurface.Options(0.01));
        var b = FluidSurface.Extract(x, new FluidSurface.Options(0.01));
        Assert.Equal(a.Vertices, b.Vertices);
        Assert.Equal(a.Indices, b.Indices);
    }
}
