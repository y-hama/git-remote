using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Rendering.Tests;

/// <summary>ブラックホールの両極から噴き出すジェット（M8 の N-16）。</summary>
public sealed class PolarJetTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private readonly RayTracer tracer;

    public PolarJetTests() => tracer = new(devices.AcceleratorFor(DeviceRole.Rendering), _ => null);

    public void Dispose()
    {
        tracer.Dispose();
        devices.Dispose();
    }

    private static (Scene Scene, Guid Id) Hole(params (string Key, PropertyValue Value)[] looks)
    {
        var id = Guid.NewGuid();
        return (SceneEditor.Apply(Scene.Create(SceneScale.Macro), new SceneEdit.Batch([new SceneEdit.AddObject(id, "ブラックホール", null, [TraitKeys.BlackHole]),
            new SceneEdit.SetProperty(id, TraitKeys.BlackHole, "mass", new PropertyValue.Real(1000 / Units.GravitationalRadius)), new SceneEdit.SetProperty(id, TraitKeys.BlackHole, "disk", new PropertyValue.Text("thin")),
            .. looks.Select(p => new SceneEdit.SetProperty(id, TraitKeys.BlackHole, p.Key, p.Value))])).Scene, id);
    }

    private static readonly Camera eye = new(new(0, -45000, 5000), Vector3D.UnitX, new Vector3D(0, 5, 45).Normalized(), new Vector3D(0, 45, -5).Normalized(), 0.8, 45277);

    /// <summary>N-16: ジェットが運ぶ磁場のエネルギーは、どの半径の球を通る分も同じで、小さい回転では、磁力線の回る速さの2乗に比例する。</summary>
    [Fact]
    public void Energy_is_carried_without_loss()
    {
        // 磁束が 1.4 までの磁力線について、半径 r の球面を通る分を足す。
        double Carried(float r, float turn)
        {
            const int parts = 4000;
            var widest = 1.4 / Math.Pow(r, PolarJet.Shape);
            var sum = 0.0;
            for (var i = 0; i < parts; i++)
            {
                // 1 − cosθ を等間隔に取ると、球面の面積の等しい輪になる。
                var open = (i + 0.5) / parts * widest;
                var (cos, sin) = (1 - open, Math.Sqrt(open * (2 - open)));
                sum += PolarJet.At(r, (float)cos, turn).Power / Math.Sqrt(1 + Math.Pow(PolarJet.Shape * open / sin, 2));
            }
            return sum * widest / parts * r * r;
        }
        // E × B の外向き成分 2Ω²ψ B_r を、磁束について足すと Ω² × 1.4² になる。
        foreach (var r in new[] { 5f, 20f, 100f })
            foreach (var turn in new[] { 0.05f, 0.125f })
                Assert.Equal(1, Carried(r, turn) / (turn * turn * 1.4 * 1.4), 1e-3);
    }

    /// <summary>N-16: 軸の近くの流れは、理論の Γ = √(1 + (ΩR)²) に近づき、外へ向かい、光より遅い。</summary>
    [Fact]
    public void Flow_speeds_up_as_theory_predicts()
    {
        const float turn = 0.125f;
        foreach (var (r, open) in new[] { (50f, 1e-3), (200f, 1e-3), (200f, 5e-3) })
        {
            var state = PolarJet.At(r, (float)(1 - open), turn);
            var speed = (state.Away * (double)state.Away) + (state.Along * (double)state.Along) + (state.Around * (double)state.Around);
            var side = r * Math.Sqrt(open * (2 - open)) * turn;
            Assert.True(state.Away > 0 && speed < 1);
            Assert.InRange(1 / Math.Sqrt(1 - speed) / Math.Sqrt(1 + side * side), 0.99, 1.01);
        }
    }

    /// <summary>止まっている物から来る光の振動数のずれは、重力だけで決まる厳密解になる。</summary>
    [Fact]
    public void Still_matter_is_shifted_by_gravity_alone()
    {
        var hole = new KerrData { Mass = 1, Spin = -0.9f, Energy = 1, Horizon = 1.44f };
        foreach (var x in new[] { new Float3(0.5f, 0.3f, 4), new Float3(6, -3, 2), new Float3(-1, 2, -9) })
        {
            var r = KerrRay.RadiusAt(x, hole.Spin);
            foreach (var p in new[] { new Float3(1, 0, 0), new Float3(-0.4f, 0.5f, 0.6f) })
                Assert.Equal(1 / Math.Sqrt(1 - KerrRay.Depth(x, r, hole)), PolarJet.Sent(x, r, p, new(0, 0, 0), hole), 1e-4);
        }
    }

    /// <summary>回らないブラックホールからは出ない。回る時は両極から出て、こちらへ向かう側が明るい。</summary>
    [Fact]
    public void Jets_need_spin_and_brighten_toward_the_viewer()
    {
        const int size = 80;
        byte[] Seen(double spin, double jet, Camera camera) => tracer.Render(Hole(("spin", new PropertyValue.Real(spin)), ("jet", new PropertyValue.Real(jet)), ("disk", new PropertyValue.Text("none")), ("sky", new PropertyValue.Text("none"))).Scene, camera, size, size).Rgba;
        // 上の極の側から、斜めに見る。
        var (s, c) = Math.SinCos(1.0);
        var back = new Vector3D(0, -s, c);
        var camera = new Camera(back * 80000, Vector3D.UnitX, new(0, c, s), -back, 0.8, 80000);
        Assert.Equal(Seen(0, 0, camera), Seen(0, 50, camera));
        var image = Seen(0.95, 50, camera);
        double Sum(int from, int to) => Enumerable.Range(from * size, (to - from) * size).Sum(i => (double)image[4 * i]);
        var (near, far) = (Sum(0, size / 2 - 8), Sum(size / 2 + 8, size));
        Assert.True(far > 0 && near > 2 * far, $"{near} {far}");
    }
}
