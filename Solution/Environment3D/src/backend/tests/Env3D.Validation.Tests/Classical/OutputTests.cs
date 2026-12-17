using System.Globalization;
using System.Text;
using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Deformable.Bodies;
using Env3D.Simulation.Control;
using Env3D.Simulation.Diagnostics;
using Env3D.Simulation.Persistence;
using Env3D.Validation.Tests.Bodies;

namespace Env3D.Validation.Tests.Classical;

/// <summary>CSV・スナップショット (設計 06 §6.1, §6.2、V06-10)。</summary>
public sealed class OutputTests : IDisposable
{
    private readonly string _dir = Path.Combine(Path.GetTempPath(), "env3d-out-" + Guid.NewGuid().ToString("N"));

    public void Dispose() { if (Directory.Exists(_dir)) Directory.Delete(_dir, true); }

    private static EntityDocument Ent(long id, string name, Vec3d pos, params (string, object)[] comps)
    {
        var e = new EntityDocument { Id = new EntityId(id), Name = name, Transform = new Transform(pos, Quatd.Identity, new Vec3d(1, 1, 1)) };
        foreach (var (n, v) in comps) e.SetComponent(n, v);
        return e;
    }

    /// <summary>床・跳ねる箱・万有引力で回る 2 つの球 (経路 A と B が混ざる)。</summary>
    private static SceneDocument Scene()
    {
        var s = new SceneDocument();
        s.Settings.BaseDt = 1.0 / 240;
        s.Settings.MutualGravity = true;
        s.Settings.GravitationalConstant = 1;
        s.Entities.Add(Ent(1, "床", Vec3d.Zero, (CommonComponents.Shape, new ShapeComponent { Kind = "plane" }),
            (CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { Fixed = true })));
        s.Entities.Add(Ent(2, "箱", new Vec3d(0, 1, 0), (CommonComponents.Shape, new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(0.2, 0.1, 0.15) }),
            (CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { Restitution = 0.6 }),
            (BodyComponent.Name, new BodyComponent { Kind = "rigid", Velocity = new Vec3d(0.5, 1, 0), AngularVelocity = new Vec3d(0.3, 2, 0.5) })));
        s.Entities.Add(Ent(3, "球 A", new Vec3d(-0.5, 5, 0), (CommonComponents.Shape, new ShapeComponent { Kind = "sphere", Radius = 0.05 }),
            (CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { Mass = 1 }),
            (BodyComponent.Name, new BodyComponent { Kind = "rigid", Velocity = new Vec3d(0, 0, -1.0 / 3) })));
        s.Entities.Add(Ent(4, "球 B", new Vec3d(1, 5, 0), (CommonComponents.Shape, new ShapeComponent { Kind = "sphere", Radius = 0.05 }),
            (CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { Mass = 0.5 }),
            (BodyComponent.Name, new BodyComponent { Kind = "rigid", Velocity = new Vec3d(0, 0, 2.0 / 3) })));
        return s;
    }

    /// <summary>V06-10 (CSV): 書き出した値を読み戻すと、その時点の状態とビット単位で一致する。BOM 付き UTF-8、日本語の列名。</summary>
    [Fact]
    public void Csv_RoundTrips()
    {
        var host = new SimulationHost([new BodiesModule()]);
        var mon = new InvariantMonitor(host, new DiagnosticsHub());
        host.Load(Scene());
        using var _ = host;
        string path = Path.Combine(_dir, "out.csv");
        var expect = new Dictionary<long, Vec3d>();
        host.AfterStep += h => { if (h.Step.Value % 10 == 0) expect[h.Step.Value] = XpbdTests.Bodies(h).Position[2]; };
        using (var rec = new CsvRecorder(host, mon, path, everySteps: 10))
        {
            expect[0] = XpbdTests.Bodies(host).Position[2];
            host.StepFrames(120);
        }
        var bytes = File.ReadAllBytes(path);
        Assert.True(bytes[0] == 0xEF && bytes[1] == 0xBB && bytes[2] == 0xBF, "BOM がない");
        var lines = File.ReadAllLines(path, Encoding.UTF8);
        var head = lines[0].Split(',');
        Assert.Equal("時刻 [s]", head[0]);
        int col = Array.IndexOf(head, "球 B 位置 x [m]");
        Assert.True(col > 0, lines[0]);
        Assert.Contains(head, c => c.StartsWith("角運動量 (物体)"));
        Assert.Equal(1 + expect.Count, lines.Length);
        foreach (var line in lines.Skip(1))
        {
            var f = line.Split(',');
            long step = long.Parse(f[1], CultureInfo.InvariantCulture);
            var x = new Vec3d(double.Parse(f[col], CultureInfo.InvariantCulture), double.Parse(f[col + 1], CultureInfo.InvariantCulture), double.Parse(f[col + 2], CultureInfo.InvariantCulture));
            Assert.Equal(expect[step], x);
        }
    }

    /// <summary>V06-10 (スナップショット): 途中で保存して読み込み、続きを計算すると、止めずに計算した結果とビット単位で一致する。</summary>
    [Fact]
    public void Snapshot_ContinuationIsBitIdentical()
    {
        using var a = new SimulationHost([new BodiesModule()]);
        a.Load(Scene());
        a.StepFrames(150);
        string path = Path.Combine(_dir, "mid.e3snap");
        Directory.CreateDirectory(_dir);
        Snapshot.Save(a, path);
        a.StepFrames(150);

        using var b = new SimulationHost([new BodiesModule()]);
        b.Load(Scene());
        Snapshot.Load(b, path);
        b.StepFrames(150);
        var sa = XpbdTests.Bodies(a); var sb = XpbdTests.Bodies(b);
        Assert.Equal(sa.Position, sb.Position);
        Assert.Equal(sa.Velocity, sb.Velocity);
        Assert.Equal(sa.AngularVelocity, sb.AngularVelocity);
        Assert.Equal(sa.Rotation, sb.Rotation);
    }
}
