using UniPhys.Physics.Continuum;

namespace UniPhys.Physics.Tests;

/// <summary>降伏の法則を、材料の1点で引っ張り試験の理論値と比べる。応力の単位は Pa / 1 GPa。</summary>
public sealed class PlasticityTests(Xunit.Abstractions.ITestOutputHelper output)
{
    private const double Young = 200, Poisson = 0.3, Yield = 0.25;
    private const double Shear = Young / (2 * (1 + Poisson)), Bulk = Young / (3 * (1 - 2 * Poisson));

    private static GprMaterial<float> Material(double hardening, double limit = 0) => new()
    {
        Density = 1, ShearSpeed2 = (float)Shear, Bulk = (float)Bulk,
        Yield = (float)Yield, Hardening = (float)hardening, Limit = (float)limit,
    };

    private readonly record struct Point(Mat3<float> A, double Plastic, double Released)
    {
        public Mat3<float> Stress(GprMaterial<float> m) => ElasticLaw.Stress<float, Fp32>(A, m);
    }

    /// <summary>x 方向に dx だけ伸ばし、横は dy 倍にする（弾性の伸びに掛かる）。</summary>
    private static Point Drive(Point p, GprMaterial<float> m, double dx, double dy)
    {
        // 新しい A = A dF⁻¹。a = A − I。
        var a = p.A;
        float x = (float)(-dx / (1 + dx)), y = (float)(-dy / (1 + dy));
        a = a + new Mat3<float> { M00 = x, M11 = y, M22 = y } + a * new Mat3<float> { M00 = x, M11 = y, M22 = y };
        var r = ElasticLaw.Relax<float, Fp32>(a, (float)p.Plastic, 0, m);
        return new(r.Distortion, p.Plastic + r.Flow, p.Released + r.Released);
    }

    /// <summary>1軸引っ張り（横の応力 0）。横の縮みは割線法で決める。戻り値はひずみ、応力、点。</summary>
    private static List<(double Strain, double Stress, Point Point)> Pull(GprMaterial<float> m, double step, int count, Point start = default, double strain = 0)
    {
        var p = start;
        var curve = new List<(double, double, Point)>();
        var total = strain;
        for (var i = 0; i < count; i++)
        {
            var dx = step * (1 + total);
            double y0 = -0.3 * step, y1 = -0.5 * step;
            double f0 = Drive(p, m, step, y0).Stress(m).M11, f1 = Drive(p, m, step, y1).Stress(m).M11;
            for (var k = 0; k < 8 && Math.Abs(f1) > 1e-5 && f1 != f0; k++)
                (y0, y1, f0) = (y1, y1 - f1 * (y1 - y0) / (f1 - f0), f1);
                
            f1 = Drive(p, m, step, y1).Stress(m).M11;
            p = Drive(p, m, step, y1);
            total += step;
            curve.Add((total, p.Stress(m).M00, p));
        }
        return curve;
    }

    [Theory]
    [InlineData(0.0)]
    [InlineData(2.0)]
    [InlineData(20.0)]
    public void Tensile_curve_matches_linear_hardening(double hardening)
    {
        var m = Material(hardening);
        const double step = 2e-5;
        var curve = Pull(m, step, 500);
        // 対数ひずみに近い小ひずみで、σ = E ε（降伏前）、その後は傾き E H / (E + H)。
        var yieldStrain = Yield / Young;
        foreach (var (e, s, _) in curve)
        {
            var strain = Math.Exp(Math.Log(1 + step) * Math.Round(e / step)) - 1;
            var log = Math.Log(1 + strain);
            var expected = log <= yieldStrain ? Young * log : Yield + Young * hardening / (Young + hardening) * (log - yieldStrain);
            Assert.InRange(s / expected - 1, -0.01, 0.01);
        }
        var last = curve[^1];
        output.WriteLine($"H={hardening}: ε={last.Strain:F4} σ={last.Stress * 1000:F2} MPa εp={last.Point.Plastic:F5}");
        // 応力は、硬化した降伏応力そのものになる。塑性ひずみは ε − σ/E。
        Assert.InRange(last.Stress / (Yield + hardening * last.Point.Plastic) - 1, -2e-3, 2e-3);
        Assert.InRange(last.Point.Plastic / (Math.Log(1 + last.Strain) - last.Stress / Young) - 1, -0.02, 0.02);
    }

    [Fact]
    public void Unloading_is_elastic_and_leaves_a_permanent_set()
    {
        var m = Material(0);
        var loaded = Pull(m, 2e-5, 500)[^1];
        var back = Pull(m, -2e-5, 62, loaded.Point, loaded.Strain);
        // 除荷の傾きはヤング率で、塑性ひずみは増えない。応力 0 のひずみは、塑性ひずみ。
        var (e, s, point) = back[^1];
        output.WriteLine($"除荷後: ε={e:F5} σ={s * 1000:F2} MPa εp={point.Plastic:F5}");
        Assert.InRange((loaded.Stress - s) / (loaded.Strain - e) / Young, 0.99, 1.02);
        Assert.Equal(loaded.Point.Plastic, point.Plastic, 6);
    }

    [Fact]
    public void Released_energy_is_the_plastic_work()
    {
        var m = Material(0);
        var curve = Pull(m, 2e-5, 500);
        var (_, stress, point) = curve[^1];
        // 完全塑性では、失うエネルギー（密度 1）は σy εp。
        output.WriteLine($"放出 {point.Released:E5}、σy εp {Yield * point.Plastic:E5}");
        Assert.InRange(point.Released / (Yield * point.Plastic) - 1, -0.02, 0.02);
    }

    [Fact]
    public void Plastic_flow_keeps_volume_and_does_not_depend_on_rotation()
    {
        var m = Material(2);
        // せん断を含む大きな変形を、そのまま戻す場合と、回してから戻す場合。
        var a = new Mat3<float> { M00 = -0.02f, M01 = 0.03f, M02 = 0.004f, M10 = 0.01f, M11 = 0.012f, M12 = -0.006f, M20 = -0.002f, M21 = 0.008f, M22 = 0.005f };
        var (c, s) = (MathF.Cos(0.9f), MathF.Sin(0.9f));
        var turn = new Mat3<float> { M00 = c - 1, M01 = -s, M10 = s, M11 = c - 1 };
        var turned = turn + a + turn * a;
        var (first, second) = (ElasticLaw.Relax<float, Fp32>(a, 0, 0, m), ElasticLaw.Relax<float, Fp32>(turned, 0, 0, m));
        Assert.Equal(a.DeterminantMinusOne(), first.Distortion.DeterminantMinusOne(), 5);
        Assert.Equal(first.Flow, second.Flow, 4);
        var shear = ElasticLaw.Shear<float, Fp32>(first.Distortion, m);
        var mean = shear.Trace() / 3;
        var d = shear.PlusDiagonal(-mean);
        var mises = Math.Sqrt(1.5 * (d.M00 * d.M00 + d.M11 * d.M11 + d.M22 * d.M22 + 2 * (d.M01 * d.M01 + d.M02 * d.M02 + d.M12 * d.M12)));
        Assert.InRange(mises / (Yield + 2 * first.Flow) - 1, -2e-3, 2e-3);
    }
}
