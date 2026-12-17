using System.Text.Json;
using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Rendering;
using Env3D.Server;
using Env3D.Simulation.Control;

namespace Env3D.Integration.Tests;

/// <summary>V03-4: 保存・読込の往復、サンプルシーン、置き場の制限。</summary>
public sealed class SceneFileTests : IDisposable
{
    private readonly DirectoryInfo _dir = Directory.CreateTempSubdirectory("env3d-scenes");
    private readonly SimulationHost _host = new([]);

    public void Dispose()
    {
        _host.Dispose();
        _dir.Delete(true);
    }

    internal static string SamplesDir()
    {
        for (var d = new DirectoryInfo(AppContext.BaseDirectory); d is not null; d = d.Parent)
        {
            var p = Path.Combine(d.FullName, "scenes", "samples");
            if (Directory.Exists(p)) return p;
        }
        throw new DirectoryNotFoundException("scenes/samples");
    }

    [Fact]
    public void V03_4_AllShapesAndComponents_RoundTripExactly_ThroughEditorSave()
    {
        var files = new SceneFiles(_dir.FullName);
        var scene = SceneSerializer.Load(Path.Combine(SamplesDir(), "形状の一覧.e3scene"));
        // 未知のコンポーネントと極端な値も含める
        scene.Entities[1].Components["FutureModule"] = JsonSerializer.SerializeToElement(new { a = new[] { 1, 2 }, b = "x" });
        var plane = new EntityDocument { Id = new EntityId(99), Name = "平面" };
        plane.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "plane" });
        scene.Entities.Add(plane);
        scene.Entities[2].Transform = new Transform(new Vec3d(1e6 + 0.1, -1e-9, Math.PI), Quatd.FromAxisAngle(new Vec3d(1, 2, 3).Normalized(), 1.234), new Vec3d(2, 0.5, 3));
        var editor = new SceneEditor(_host);
        editor.Load(scene);
        Assert.True(editor.State().Path is null);
        var full = files.Resolve("保存テスト/往復");
        editor.Save(files, full);
        Assert.False(editor.History.Dirty);
        Assert.EndsWith(".e3scene", full);
        var back = files.Load(full);
        Assert.Equal(SceneSerializer.Serialize(scene), SceneSerializer.Serialize(back));
        Assert.Equal(["sphere", "box", "cylinder", "capsule", "plane", "mesh"], ShapeKinds(back).Distinct().OrderBy(k => Array.IndexOf(new[] { "sphere", "box", "cylinder", "capsule", "plane", "mesh" }, k)));
        Assert.False(File.Exists(full + ".tmp"));
    }

    private static IEnumerable<string> ShapeKinds(SceneDocument s) =>
        s.Entities.Select(e => e.GetComponent<ShapeComponent>(CommonComponents.Shape)?.Kind).OfType<string>();

    [Fact]
    public void Samples_LoadAndRenderAllShapes_IncludingMeshRelativeToSceneFolder()
    {
        var files = new SceneFiles(Path.GetDirectoryName(SamplesDir())!);
        var list = files.List();
        Assert.Contains(list, f => f.Path == "samples/空の空間.e3scene" && f.Sample);
        Assert.Contains(list, f => f.Path == "samples/形状の一覧.e3scene" && f.Sample);
        var editor = new SceneEditor(_host);
        var src = new SceneRenderSource(_host, msg => Assert.Fail(msg), () => editor.SceneDirectory);
        var full = files.Resolve("samples/形状の一覧");
        editor.Load(files.Load(full), full);
        var prims = src.View().Primitives;
        Assert.Equal(9, prims.Count);   // 天球 (無限遠の球) も普通の物体
        Assert.Contains(prims, p => p.Shape?.AtInfinity == true && p.Emission?.Side == "back");
        Assert.Contains(prims, p => p.Kind == PrimitiveKind.Mesh && p.Mesh!.TriangleCount == 4);
        // 子 (台の上の球) は親の位置に重なる
        var child = prims.Single(p => p.Entity == new EntityId(8));
        Assert.Equal(new Vec3d(0, 0.6, 3), child.World.Position);
    }

    [Fact]
    public void Paths_OutsideRoot_AreRejected_UnlessChosenInDialog()
    {
        var files = new SceneFiles(Path.Combine(_dir.FullName, "root"));
        Assert.Throws<ArgumentException>(() => files.Resolve("../outside"));
        var outside = Path.Combine(_dir.FullName, "other", "x.e3scene");
        Assert.Throws<ArgumentException>(() => files.Resolve(outside));
        files.Allow(outside);
        Assert.Equal(Path.GetFullPath(outside), files.Resolve(outside));
        Assert.Equal(outside, files.Display(outside));
        Assert.Equal("a/b.e3scene", files.Display(files.Resolve("a/b")));
    }

    [Fact]
    public void OldFormat_IsMigrated_OnOpen()
    {
        var p = Path.Combine(_dir.FullName, "old.e3scene");
        File.WriteAllText(p, """{"entities":[{"id":1,"name":"旧","transform":{"position":[1,2,3],"rotation":[0,0,0,1],"scale":[1,1,1]},"components":{}}]}""");
        var s = new SceneFiles(_dir.FullName).Load(p);
        Assert.Equal(SceneDocument.CurrentFormatVersion, s.FormatVersion);
        Assert.Contains(s.Entities, e => e.Name == "旧");
        Assert.Contains(s.Entities, e => e.Name == SceneMigrator.SkyEntityName);   // 旧形式の既定は青空 → 天球
    }

    [Fact]
    public void Bench1000_LoadsEditsAndPicks_Quickly()
    {
        var root = Path.GetDirectoryName(SamplesDir())!;
        var files = new SceneFiles(root);
        var full = files.Resolve("bench/配置1000");
        var editor = new SceneEditor(_host);
        var sw = System.Diagnostics.Stopwatch.StartNew();
        editor.Load(files.Load(full), full);
        var load = sw.Elapsed.TotalMilliseconds;
        Assert.Equal(1000, editor.Snapshot().Entities.Count);
        var cam = CameraState.LookAt(new Vec3d(0, 18, 34), Vec3d.Zero, 50);
        sw.Restart();
        var first = editor.Pick(new Geometry.Shapes.Ray(cam.Position, cam.RayDirection(0.5, 0.5, 16.0 / 9)));
        var pick0 = sw.Elapsed.TotalMilliseconds;
        Assert.NotNull(first);
        sw.Restart();
        for (int i = 0; i < 20; i++)
        {
            editor.ApplyRequest(new Protocol.SceneEditRequest([new Protocol.SceneEditOp("setTransform", Entity: 500, Position: [i * 0.1, 0.6, 0])]));
            editor.Pick(new Geometry.Shapes.Ray(cam.Position, cam.RayDirection(0.3, 0.6, 16.0 / 9)));
            _ = editor.State();
        }
        var per = sw.Elapsed.TotalMilliseconds / 20;
        Console.WriteLine($"BENCH1000 load {load:F1} ms, first pick {pick0:F1} ms, edit+pick+state {per:F1} ms");
        Assert.True(per < 1000, $"編集 1 回 {per} ms");
    }
}
