using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Electromagnetism.Fields;

namespace Env3D.Validation.Tests.Electromagnetism;

/// <summary>外部の電場・磁場と式言語 (設計 07 §3, §3.1、S07-T03)。</summary>
public sealed class FieldTests
{
    private static readonly PhysicalConstantsDocument K = new();

    [Theory]
    [InlineData("1 + 2 * 3", 7)]
    [InlineData("(1 + 2) * 3", 9)]
    [InlineData("2 ^ 3 ^ 2", 512)]
    [InlineData("-2 ^ 2", -4)]
    [InlineData("2 ^ -1", 0.5)]
    [InlineData("1e-3 * (1 + (z/0.5)^2)", 1e-3 * (1 + 16))]
    [InlineData("sin(pi/2) + cos(0) + sqrt(16) + abs(-2) + exp(0) + log(e)", 1 + 1 + 4 + 2 + 1 + 1)]
    [InlineData("atan2(y, x) + min(x, y) + max(x, y)", 0.9272952180016122 + 3 + 4)]
    [InlineData("x*y*z*t", 3 * 4 * 2 * 0.5)]
    [InlineData("10 / 4 - 1.5E1", -12.5)]
    [InlineData("", 0)]
    public void Expression_Evaluates(string src, double expect)
    {
        Assert.Equal(expect, Expression.Parse(src).Evaluate(3, 4, 2, 0.5), 12);
    }

    [Theory]
    [InlineData("1 +", "途中で終わって")]
    [InlineData("(1 + 2", ") がありません")]
    [InlineData("foo(1)", "知らない名前 foo")]
    [InlineData("1 2", "余分な文字")]
    [InlineData("2 # 3", "余分な文字")]
    [InlineData("atan2(1)", "引数が 2 個")]
    [InlineData("sin 1", "( がありません")]
    public void Expression_ReportsErrors(string src, string message)
    {
        var ex = Assert.Throws<ArgumentException>(() => Expression.Parse(src));
        Assert.Contains(message, ex.Message);
        Assert.Contains("文字目", ex.Message);
    }

    [Fact]
    public void Expression_UsesTime()
    {
        Assert.True(Expression.Parse("sin(t)").UsesTime);
        Assert.False(Expression.Parse("x + tan(1)").UsesTime);
    }

    [Fact]
    public void Elliptic_MatchesReferenceValues()
    {
        var (k, e) = ExternalFields.Elliptic(0.5);
        Assert.Equal(1.8540746773013719, k, 14);
        Assert.Equal(1.3506438810476755, e, 14);
        var (k0, e0) = ExternalFields.Elliptic(0);
        Assert.Equal(Math.PI / 2, k0, 15);
        Assert.Equal(Math.PI / 2, e0, 15);
    }

    private static ExternalFields Fields(ElectromagneticFieldComponent c, Vec3d? at = null, Quatd? rot = null)
    {
        var s = new SceneDocument();
        var e = new EntityDocument { Id = new EntityId(1), Name = "場", Transform = new Transform(at ?? Vec3d.Zero, rot ?? Quatd.Identity, new Vec3d(1, 1, 1)) };
        e.SetComponent(ElectromagneticFieldComponent.Name, c);
        s.Entities.Add(e);
        return ExternalFields.Build(s);
    }

    private static (Vec3d E, Vec3d B) At(ExternalFields f, Vec3d x, double t = 0) { f.Evaluate(x, t, out var e, out var b); return (e, b); }

    [Fact]
    public void PointCharge_IsCoulomb()
    {
        var f = Fields(new ElectromagneticFieldComponent { Kind = "pointCharge", Charge = 1e-9 }, new Vec3d(1, 0, 0));
        var (e, _) = At(f, new Vec3d(1, 2, 0));
        Assert.Equal(1e-9 / (4 * Math.PI * K.Epsilon0 * 4), e.Y, 1e-12);
        Assert.Equal(0, e.X, 1e-15);
        Assert.Equal(Vec3d.Zero, At(f, new Vec3d(1, 0, 0)).E);   // 中心では 0
    }

    [Fact]
    public void Plates_UniformBetween_ZeroOutside_AndRotate()
    {
        var f = Fields(new ElectromagneticFieldComponent { Kind = "plates", Voltage = 100, Separation = 0.02, PlateHalfWidth = 0.5 });
        Assert.Equal(new Vec3d(0, -5000, 0), At(f, new Vec3d(0.3, 0.005, -0.2)).E);
        Assert.Equal(Vec3d.Zero, At(f, new Vec3d(0, 0.011, 0)).E);
        Assert.Equal(Vec3d.Zero, At(f, new Vec3d(0.6, 0, 0)).E);
        // 局所 y を世界 x に向ける (z まわり −90°)
        var g = Fields(new ElectromagneticFieldComponent { Kind = "plates", Voltage = 100, Separation = 0.02 }, null, Quatd.FromAxisAngle(new Vec3d(0, 0, 1), -Math.PI / 2));
        var e = At(g, new Vec3d(0.005, 100, 0)).E;
        Assert.Equal(-5000, e.X, 1e-9);
        Assert.Equal(0, e.Y, 1e-9);
    }

    [Fact]
    public void Dipole_OnAxisAndEquator()
    {
        var f = Fields(new ElectromagneticFieldComponent { Kind = "dipole", Moment = 2 });
        double r = 0.5, k = K.Mu0 / (4 * Math.PI);
        Assert.Equal(k * 2 * 2 / (r * r * r), At(f, new Vec3d(0, r, 0)).B.Y, 1e-15);
        Assert.Equal(-k * 2 / (r * r * r), At(f, new Vec3d(r, 0, 0)).B.Y, 1e-15);
    }

    /// <summary>円電流: 軸上は μ0 I a²/(2(a²+z²)^{3/2})、軸外は数値のビオ・サバール積分と一致 (1e-8)。発散は 0。</summary>
    [Fact]
    public void Coil_MatchesBiotSavart()
    {
        double a = 0.2, i = 50;
        var f = Fields(new ElectromagneticFieldComponent { Kind = "coil", Radius = a, Current = i }, new Vec3d(1, 2, 3));
        double z = 0.15;
        Assert.Equal(K.Mu0 * i * a * a / (2 * Math.Pow(a * a + z * z, 1.5)), At(f, new Vec3d(1, 2 + z, 3)).B.Y, 1e-15);
        foreach (var p in new[] { new Vec3d(0.1, 0.05, 0.03), new Vec3d(0.35, -0.2, 0.1), new Vec3d(0.19, 0.01, 0.05), new Vec3d(-0.5, 0.4, -0.7) })
        {
            var b = At(f, p + new Vec3d(1, 2, 3)).B;
            var bs = BiotSavart(p, a, i);
            Assert.True((b - bs).Length < 1e-8 * bs.Length, $"{p}: {b} vs {bs}");
        }
        // 発散 (中心差分) が磁場の大きさに比べて小さい
        var x0 = new Vec3d(1.13, 2.07, 3.05); double d = 1e-5;
        double div = (At(f, x0 + new Vec3d(d, 0, 0)).B.X - At(f, x0 - new Vec3d(d, 0, 0)).B.X
                    + At(f, x0 + new Vec3d(0, d, 0)).B.Y - At(f, x0 - new Vec3d(0, d, 0)).B.Y
                    + At(f, x0 + new Vec3d(0, 0, d)).B.Z - At(f, x0 - new Vec3d(0, 0, d)).B.Z) / (2 * d);
        Assert.True(Math.Abs(div) < 1e-6 * At(f, x0).B.Length / a, $"div={div}");
    }

    /// <summary>円 (xz 面、+y から見て反時計回り) のビオ・サバール積分 (中点則、20 万分割)。</summary>
    private static Vec3d BiotSavart(Vec3d p, double a, double i)
    {
        const int n = 200000;
        var sum = Vec3d.Zero;
        for (int k = 0; k < n; k++)
        {
            double ph = 2 * Math.PI * (k + 0.5) / n, dph = 2 * Math.PI / n;
            // +y から見て反時計回り: (cos, 0, −sin) の向きに進む
            var src = new Vec3d(a * Math.Cos(ph), 0, -a * Math.Sin(ph));
            var dl = new Vec3d(-a * Math.Sin(ph), 0, -a * Math.Cos(ph)) * dph;
            var r = p - src; double rl = r.Length;
            sum += Vec3d.Cross(dl, r) / (rl * rl * rl);
        }
        return sum * (K.Mu0 * i / (4 * Math.PI));
    }

    [Fact]
    public void Mirror_IsTwoCoils_AndExpressionUsesWorldCoordinates()
    {
        var m = Fields(new ElectromagneticFieldComponent { Kind = "mirror", Radius = 0.3, Length = 1, Current = 1000 });
        double one(double z) => K.Mu0 * 1000 * 0.09 / (2 * Math.Pow(0.09 + z * z, 1.5));
        Assert.Equal(2 * one(0.5), At(m, Vec3d.Zero).B.Y, 1e-15);
        Assert.Equal(one(0) + one(1), At(m, new Vec3d(0, 0.5, 0)).B.Y, 1e-15);
        var x = Fields(new ElectromagneticFieldComponent { Kind = "expression", Bz = "1e-3 * (1 + (z/0.5)^2)", Ex = "sin(t)" }, new Vec3d(5, 5, 5));
        var (e, b) = At(x, new Vec3d(0, 0, 1), Math.PI / 2);
        Assert.Equal(5e-3, b.Z, 1e-15);
        Assert.Equal(1, e.X, 1e-15);
        Assert.True(x.TimeDependent);
        var bad = Assert.Throws<ArgumentException>(() => Fields(new ElectromagneticFieldComponent { Kind = "expression", By = "1 +" }));
        Assert.Contains("エンティティ 1: By:", bad.Message);
    }
}
