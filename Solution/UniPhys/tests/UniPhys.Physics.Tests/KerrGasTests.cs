using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;
using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Tests;

/// <summary>ブラックホールのシーンの中の気体（M8 の N-14）。</summary>
public sealed class KerrGasTests
{
    private static Scene Swirling(double spin)
    {
        var id = Guid.NewGuid();
        return SceneEditor.Apply(Scene.Create(SceneScale.Macro), new SceneEdit.Batch([new SceneEdit.AddObject(id, "ブラックホール", null, [TraitKeys.BlackHole]),
            new SceneEdit.SetProperty(id, TraitKeys.BlackHole, "spin", new PropertyValue.Real(spin)), new SceneEdit.SetProperty(id, TraitKeys.BlackHole, "disk", new PropertyValue.Text("gas")),
            new SceneEdit.SetProperty(id, TraitKeys.BlackHole, "gasGrid", new PropertyValue.Text("coarse"))])).Scene;
    }

    /// <summary>回るブラックホールだけが、ジェットを光らせる。電子の割合が 0 なら光らない。</summary>
    [Theory]
    [InlineData(0.9, 0.01, true)]
    [InlineData(0.9, 0, false)]
    [InlineData(0, 0.01, false)]
    public void Jets_glow_where_the_field_rules(double spin, double share, bool glows)
    {
        using var devices = new ComputeDevices(cpuOnly: true);
        var scene = Swirling(spin);
        var id = scene.Nodes.Keys.Single(k => scene.Nodes[k] is SceneObject);
        scene = SceneEditor.Apply(scene, new SceneEdit.Batch([new SceneEdit.SetProperty(id, TraitKeys.BlackHole, "gasLines", new PropertyValue.Text("open")), new SceneEdit.SetProperty(id, TraitKeys.BlackHole, "jetElectrons", new PropertyValue.Real(share))])).Scene;
        using var world = new KerrWorld(scene, _ => null, () => devices.AcceleratorFor(DeviceRole.Physics));
        // 動き出す前は、どこも光らない。
        Assert.All(Assert.Single(world.Look().Surfaces).Value.Gas!.Cells, c => Assert.InRange(c.Fast, 0, 0));
        for (var i = 0; i < 100; i++)
            world.Step();
        var gas = Assert.Single(world.Look().Surfaces).Value.Gas!;
        Assert.Equal(glows, gas.Cells.Max(c => c.Fast / Math.Max(c.Field * c.Field, 1e-30)) > 1e2);
        // 赤道の輪は、熱い気体として光る。
        Assert.All(gas.Cells.Where((c, i) => c.Fast > 0), c => Assert.Equal(0, c.Electrons));
        Assert.Contains(gas.Cells, c => c.Electrons > 0);
    }

    /// <summary>N-14: 描画に渡す気体の動きは、始めは厳密解の輪と同じ速さで回り、動き始めた後も、計量で測った長さが −1 の4元速度になっている。</summary>
    [Theory]
    [InlineData(-0.9)]
    [InlineData(0)]
    [InlineData(0.9375)]
    public void Gas_moves_as_solved(double spin)
    {
        using var devices = new ComputeDevices(cpuOnly: true);
        using var world = new KerrWorld(Swirling(spin), _ => null, () => devices.AcceleratorFor(DeviceRole.Physics));
        var (space, torus) = (new KerrSpace(spin), GasTorus.Around(spin));
        for (var pass = 0; pass < 2; pass++)
        {
            var gas = Assert.Single(world.Look().Surfaces).Value.Gas!;
            var (seen, densest) = (0, 0.0);
            for (var c = 0; c < gas.Cells.Length; c++)
            {
                var cell = gas.Cells[c];
                if (cell.Electrons == 0)
                    continue;
                seen++;
                densest = Math.Max(densest, cell.Electrons);
                var (r, polar) = (Math.Exp(gas.First + c % gas.Radial * gas.Step), (c / gas.Radial + 0.5) * Math.PI / gas.Polar);
                var at = new Vector3D(Math.Sqrt(r * r + spin * spin) * Math.Sin(polar), 0, r * Math.Cos(polar));
                var velocity = cell.Flow * (1 / cell.Time);
                Assert.Equal(1, cell.Time / space.Rate(at, velocity)!.Value, 1e-3);
                if (pass > 0)
                    continue;
                var exact = torus.At(r, polar);
                Assert.Equal(1, velocity.Y / at.X / (exact.Turn / exact.Time), 1e-3);
                Assert.InRange(new Vector3D(velocity.X, 0, velocity.Z).Length, 0, 1e-3);
            }
            Assert.InRange(seen, 100, gas.Cells.Length);
            // 設定した密度（既定は 1e-15 kg/m³）は、最も濃い所の値。
            Assert.InRange(densest * 1.67262192e-27 / 1e-15, 0.9, 1.1);
            for (var i = 0; i < 100; i++)
                world.Step();
        }
        Assert.Contains(world.Look().Approximations, a => a.Value is > 0 and < 1e-3);
    }
}
