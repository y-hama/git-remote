using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Rendering.Tests;

/// <summary>ブラックホールのまわりの気体が出す電波（M8 の N-12、N-13）。</summary>
public sealed class GasGlowTests : IDisposable
{
    private const int size = 41;
    private const double rg = 1e10, light = 299_792_458, distance = 2000;
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private readonly RayTracer tracer;

    public GasGlowTests() => tracer = new(devices.AcceleratorFor(DeviceRole.Rendering), _ => null);

    public void Dispose()
    {
        tracer.Dispose();
        devices.Dispose();
    }

    /// <summary>止まっている気体を、半径 from から to までの球の殻に一様に置いて、中心から offset [rg] 離れた所を見た時の、赤の値から求めた輝度温度 ÷ full。</summary>
    private double Seen(double electrons, double heat, double field, double full, double offset, double from, double to)
    {
        var id = Guid.NewGuid();
        var scene = SceneEditor.Apply(Scene.Create(SceneScale.Macro), new SceneEdit.Batch([new SceneEdit.AddObject(id, "ブラックホール", null, [TraitKeys.BlackHole]),
            new SceneEdit.SetProperty(id, TraitKeys.BlackHole, "mass", new PropertyValue.Real(rg / Units.GravitationalRadius)), new SceneEdit.SetProperty(id, TraitKeys.BlackHole, "disk", new PropertyValue.Text("gas")), new SceneEdit.SetProperty(id, TraitKeys.BlackHole, "sky", new PropertyValue.Text("none")), new SceneEdit.SetProperty(id, TraitKeys.BlackHole, "exposure", new PropertyValue.Real(0))])).Scene;
        const int radial = 200, polar = 8;
        var (low, step) = (Math.Log(5), Math.Log(1000 / 5.0) / radial);
        var cells = Enumerable.Range(0, radial * polar).Select(c =>
        {
            var r = Math.Exp(low + (c % radial + 0.5) * step);
            return new GasCell(r >= from * 0.999 && r <= to * 1.001 ? electrons : 0, heat, field, 1 / Math.Sqrt(1 - 2 / r), Vector3D.Zero);
        }).ToArray();
        var surfaces = new Dictionary<Guid, Surface> { [id] = new(new([], [], 0), []) { Gas = new(radial, polar, low + step / 2, step, cells, 2.3e11, full) } };
        // 画面の真ん中が、中心から offset だけ離れた所を通る。
        var angle = Math.Asin(offset / distance);
        var forward = new Vector3D(Math.Sin(angle), Math.Cos(angle), 0);
        var camera = new Camera(new(0, -distance * rg, 0), new(forward.Y, -forward.X, 0), Vector3D.UnitZ, forward, 0.001, distance * rg);
        var image = tracer.Render(scene, camera, size, size, surfaces: surfaces);
        // 赤は、輝度温度の半分で最も明るくなる。
        return image.Rgba[4 * (size / 2 * size + size / 2)] / 510.0;
    }

    /// <summary>加速された電子の電波は、1個ずつの厳密な式（シンクロトロン関数）を、エネルギーの分布で足したものと合う。</summary>
    [Fact]
    public void Accelerated_electrons_follow_the_exact_sum()
    {
        const double energy = 1e-3, turning = 1e6, nu = 1e11, electron = 9.1093837e-31, charge = 1.602176634e-19;
        // F(x) = x ∫ₓ^∞ K_{5/3}(t) dt。K_{5/3}(t) = ∫ exp(−t cosh s) cosh(5s/3) ds を使うと、内側の積分は exp(−x cosh s) / cosh s になる。
        double F(double x) => x * Enumerable.Range(0, 600).Sum(i => (i == 0 ? 0.5 : 1) * Math.Exp(-x * Math.Cosh(0.02 * i)) * Math.Cosh(5.0 / 3 * 0.02 * i) / Math.Cosh(0.02 * i)) * 0.02;
        var count = energy * 0.2 * Math.Pow(10, 0.2) / (electron * light * light);
        var sum = 0.0;
        const double step = 0.02;
        for (var ln = Math.Log(10); ln < Math.Log(1e6); ln += step)
        {
            var gamma = Math.Exp(ln + step / 2);
            sum += count * Math.Pow(gamma, -1.2) * step * F(nu / (1.5 * gamma * gamma * turning));
        }
        // 1個あたり、√3 e³B / (4πε₀ mc) の F 倍。向きで割る。
        var exact = sum * Math.Sqrt(3) * charge * charge * 2 * Math.PI * turning / (4 * Math.PI * 8.8541878e-12 * light) / (4 * Math.PI);
        Assert.Equal(1, GasGlow.Accelerated(energy, turning, nu) / exact, 0.01);
    }

    /// <summary>N-12: 濃くて透けない気体の輝度温度は、電子の温度を重力の分だけ下げた値になる。</summary>
    [Fact]
    public void Opaque_gas_shines_as_a_black_body()
    {
        const double heat = 10, kelvin = heat * 9.1093837e-31 * light * light / 1.380649e-23;
        // 中心を通る光は、外側の面だけを見る。
        var seen = Seen(1e18, heat, 1e-2, kelvin * 2.5, 0, 6, 10);
        Assert.InRange(seen * 2.5 / Math.Sqrt(1 - 2 / 10.0) * Math.Sqrt(1 - 2 / distance), 0.96, 1.04);
    }

    /// <summary>N-13: 薄くて透ける気体の輝度温度は、式のとおりの放射を、光の通った長さだけ足した値になる。</summary>
    [Fact]
    public void Thin_gas_adds_up_along_the_path()
    {
        const double electrons = 1e8, heat = 20, field = 1e-3, nu = 2.3e11, boltzmann = 1.380649e-23;
        // 単位体積、立体角、周波数あたりの放射（Mahadevan ほか 1996）。
        var turning = 1.602176634e-19 * field / (2 * Math.PI * 9.1093837e-31);
        var x = 2 * nu / (3 * turning * heat * heat);
        var spectrum = 4.0505 / Math.Pow(x, 1.0 / 6) * (1 + 0.4 / Math.Pow(x, 0.25) + 0.5316 / Math.Sqrt(x)) * Math.Exp(-1.8899 * Math.Cbrt(x));
        var emitted = Math.Pow(1.602176634e-19, 2) / (4 * Math.PI * 8.8541878e-12) * electrons * nu / (Math.Sqrt(3) * light * GasGlow.Bessel(1 / heat)) * spectrum;
        // 気体の端は、格子の境目に置く。
        const double step = 0.02649158683274018;
        var (from, to) = (5 * Math.Exp(120 * step), 5 * Math.Exp(165 * step));
        var length = 2 * (Math.Sqrt(to * to - 100 * 100) - Math.Sqrt(from * from - 100 * 100)) * rg;
        var expected = emitted * length * light * light / (2 * boltzmann * nu * nu);
        var seen = Seen(electrons, heat, field, expected * 2.5, 100, from * Math.Exp(step / 2), to * Math.Exp(-step / 2));
        Assert.InRange(seen * 2.5, 0.96, 1.04);
    }

    /// <summary>K₂(x) は、小さい x で 2/x²。表の値とも比べる。</summary>
    [Theory]
    [InlineData(1e-3, 2e6 - 0.5)]
    [InlineData(1, 1.6248388986351775)]
    [InlineData(5, 0.0053089437122234600)]
    public void Bessel_function(double x, double exact) => Assert.Equal(1, GasGlow.Bessel(x) / exact, 1e-6);
}
