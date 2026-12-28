using System.Runtime.InteropServices;
using ILGPU;
using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Rendering.Tests;

/// <summary>並べた世界のカメラの画像が、同じ姿勢の画面と同じになること。</summary>
public sealed class CameraBatchTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private readonly MeshBvh cube = new(RayTracerFixture.Cube);

    private Accelerator Device => devices.AcceleratorFor(DeviceRole.Physics);
    private MeshBvh? Find(string path) => path == "cube.obj" ? cube : null;

    public void Dispose() => devices.Dispose();

    /// <summary>座標系の原点を、物体の原点からずらして渡す（重心を原点とする物理を模す）。</summary>
    private static readonly Pose Shift = new(new(0.03, -0.02, 0.05), QuaternionD.FromAxisAngle(new Vector3D(1, 2, 3).Normalized(), 0.7));

    /// <summary>物を動かした世界をいくつも作り、1枚ずつ描いた画像と比べる。</summary>
    /// <param name="noisy">面の光源のざらつきは、座標の丸め誤差で変わる。8×8 画素の平均で比べる。</param>
    private void Compare(Scene scene, Guid[] moving, Guid[] cameras, int worlds, int width, int height, bool noisy = false)
    {
        scene = scene with { View = scene.View with { ShowGrid = false, ShowAxes = false } };
        // 周りの光の影も、光線の向きを当たった点の座標から選ぶので、面の光源と同じくざらつきが変わる。
        noisy |= scene.View.Surroundings != Surroundings.None;
        var random = new Random(3);
        var scenes = Enumerable.Range(0, worlds).Select(w => w == 0 ? scene : moving.Aggregate(scene, (s, id) =>
        {
            Vector3D Any(double size) => new Vector3D(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5) * size;
            var pose = s.WorldPose(id);
            var center = s.HandlePoint(id);
            var turn = QuaternionD.FromAxisAngle((Any(1) + new Vector3D(0, 0, 1)).Normalized(), random.NextDouble() * 0.4);
            var world = new Pose(center + turn.Rotate(pose.Position - center) + Any(0.2), turn * pose.Rotation);
            return SceneEditor.Apply(s, new SceneEdit.SetPose(id, s.Nodes[id].Parent is { } parent ? s.WorldPose(parent).Inverse() * world : world)).Scene;
        })).ToArray();
        using var batch = new CameraBatch(Device, scene, [.. moving.Select(id => (id, scene.WorldPose(id) * Shift))], cameras, worlds, width, height, Find);
        using var poses = Device.Allocate1D(scenes.SelectMany(s => moving.Select(id => BodyPose.From(s.WorldPose(id) * Shift))).ToArray());
        using var color = Device.Allocate1D<uint>(batch.Length);
        using var depth = Device.Allocate1D<float>(batch.Length);
        batch.Render(poses.View, color.View, depth.View);
        Device.Synchronize();
        var (colors, depths) = (MemoryMarshal.AsBytes<uint>(color.GetAsArray1D()).ToArray(), depth.GetAsArray1D());

        using var tracer = new RayTracer(devices.AcceleratorFor(DeviceRole.Rendering), Find);
        var size = width * height;
        for (var w = 0; w < worlds; w++)
            for (var c = 0; c < cameras.Length; c++)
            {
                var (s, first) = (scenes[w], (w * cameras.Length + c) * size);
                var camera = Camera.Of(s, cameras[c]);
                var expected = tracer.Render(s, camera, width, height).Rgba;
                // 丸め誤差で、輪郭と影の縁の画素だけは変わりうる。
                var different = Enumerable.Range(0, size).Count(i => Enumerable.Range(0, 3).Any(k => Math.Abs(expected[i * 4 + k] - colors[(first + i) * 4 + k]) > 2));
                if (noisy)
                    different = Enumerable.Range(0, size).Where(i => i % width % 8 == 0 && i / width % 8 == 0).Count(i =>
                        Math.Abs(Enumerable.Range(0, 64).Average(k => expected[(i + k / 8 * width + k % 8) * 4] - colors[(first + i + k / 8 * width + k % 8) * 4])) > 3) * 64;
                Assert.True(different <= size * 0.005, $"世界 {w} のカメラ {c} で {different} 画素が違う");
                Assert.True(Enumerable.Range(0, size).Select(i => expected[i * 4]).Distinct().Count() > 3, "何も写っていない");
            }
        Assert.Contains(depths, d => d > 0);
    }

    [Theory]
    [InlineData("mannequin")]
    [InlineData("quadruped")]
    [InlineData("car")]
    public void Every_world_matches_the_single_picture(string name)
    {
        var root = new DirectoryInfo(AppContext.BaseDirectory);
        while (!File.Exists(Path.Combine(root!.FullName, "UniPhys.slnx")))
            root = root.Parent;
        var scene = SceneSerializer.Load(Path.Combine(root.FullName, "scenes", $"m2-{name}.uniphys.json"), out _);
        // 部品（「一体」グループか、その外の物体）が、それぞれ別に動く。
        var parts = scene.InTreeOrder().Where(n => n is SceneGroup { Unified: true } || n is SceneObject o && o.Trait(TraitKeys.Shape) is not null && scene.Nodes.GetValueOrDefault(o.Parent ?? default) is not SceneGroup { Unified: true })
            .Where(n => n.Name != "地面").Select(n => n.Id).ToArray();
        var cameras = scene.InTreeOrder().OfType<SceneObject>().Where(n => n.Trait(TraitKeys.Camera)?.Text("monitor") == "on").Select(n => n.Id).ToArray();
        Assert.Equal(name == "quadruped" ? 1 : 2, cameras.Length);
        Compare(scene, parts, cameras, 3, 64, 48);
    }

    /// <summary>動く物に付いた光源、注視するカメラ、形を持つカメラ、メッシュ、透明な物。</summary>
    [Theory]
    [InlineData("point")]
    [InlineData("area")]
    public void Lights_gazes_and_meshes_move_with_their_bodies(string light)
    {
        Guid Id(int n) => new(n, 0, 0, new byte[8]);
        SceneEdit Set(int id, string trait, string key, PropertyValue value) => new SceneEdit.SetProperty(Id(id), trait, key, value);
        SceneEdit At(int id, double x, double y, double z) => new SceneEdit.SetPose(Id(id), new(new(x, y, z), QuaternionD.Identity));
        PropertyValue Text(string v) => new PropertyValue.Text(v);
        PropertyValue Real(double v) => new PropertyValue.Real(v);
        var scene = SceneEditor.Apply(Scene.Create(), new SceneEdit.Batch([
            new SceneEdit.AddObject(Id(1), "床", null, [TraitKeys.Shape]), Set(1, TraitKeys.Shape, "kind", Text("box")), Set(1, TraitKeys.Shape, "size", new PropertyValue.Vector(new(8, 8, 0.2))), At(1, 0, 0, -0.1),
            new SceneEdit.AddObject(Id(2), "メッシュ", null, [TraitKeys.Shape]), Set(2, TraitKeys.Shape, "kind", Text("mesh")), Set(2, TraitKeys.Shape, "file", Text("cube.obj")), At(2, 0, 0, 0.8),
            new SceneEdit.AddObject(Id(3), "ガラス", null, [TraitKeys.Shape, TraitKeys.Appearance]), Set(3, TraitKeys.Shape, "kind", Text("sphere")), Set(3, TraitKeys.Shape, "radius", Real(0.4)), Set(3, TraitKeys.Appearance, "material", Text("clear")), At(3, 0.4, -1.2, 0.6),
            new SceneEdit.AddObject(Id(4), "点の光", null, [TraitKeys.Light]), Set(4, TraitKeys.Light, "intensity", Real(0.15)), At(4, 1.5, 1.5, 3),
            new SceneEdit.AddObject(Id(5), "面の光", null, [TraitKeys.Shape, TraitKeys.Light]), Set(5, TraitKeys.Shape, "kind", Text("box")), Set(5, TraitKeys.Shape, "size", new PropertyValue.Vector(new(0.8, 0.5, 0.05))), Set(5, TraitKeys.Light, "kind", Text(light)), Set(5, TraitKeys.Light, "intensity", Real(0.1)), At(5, -1, 0.5, 2.5),
            new SceneEdit.AddObject(Id(6), "注視", null, [TraitKeys.Camera, TraitKeys.Shape]), Set(6, TraitKeys.Shape, "kind", Text("sphere")), Set(6, TraitKeys.Shape, "radius", Real(0.2)), Set(6, TraitKeys.Camera, "follow", Text("lookAt")), Set(6, TraitKeys.Camera, "target", new PropertyValue.Reference(Id(2))), At(6, 3, 0.5, 1.5),
            new SceneEdit.AddObject(Id(7), "点を注視", null, [TraitKeys.Camera]), Set(7, TraitKeys.Camera, "follow", Text("point")), Set(7, TraitKeys.Camera, "point", new PropertyValue.Vector(new(0, 0, 0.5))), At(7, 1, -4, 2),
            new SceneEdit.AddObject(Id(8), "軸", null, [TraitKeys.Camera]), At(8, 0, -4, 1),
        ])).Scene;
        Compare(scene, [.. Enumerable.Range(2, 7).Select(Id)], [Id(6), Id(7), Id(8)], 2, 64, 48, light == "area");
    }

    /// <summary>間接光を描くシーンでは、画面と同じ間接光が画像に入る。</summary>
    [Fact]
    public void Indirect_light_matches_the_single_picture()
    {
        var root = new DirectoryInfo(AppContext.BaseDirectory);
        while (!File.Exists(Path.Combine(root!.FullName, "UniPhys.slnx")))
            root = root.Parent;
        var scene = SceneSerializer.Load(Path.Combine(root.FullName, "scenes", "m2-car.uniphys.json"), out _);
        scene = scene with { View = scene.View with { IndirectLight = true } };
        var parts = scene.InTreeOrder().OfType<SceneGroup>().Where(g => g.Unified).Select(g => g.Id).ToArray();
        var cameras = scene.InTreeOrder().OfType<SceneObject>().Where(n => n.Trait(TraitKeys.Camera)?.Text("monitor") == "on").Select(n => n.Id).ToArray();
        Compare(scene, parts, cameras, 2, 64, 48);
    }

    /// <summary>奥行きは、カメラの向きに測った距離。平らな壁なら、どの画素でも同じになる。</summary>
    [Fact]
    public void Depth_is_measured_along_the_view_in_meters()
    {
        var (wall, eye) = (Guid.NewGuid(), Guid.NewGuid());
        var scene = SceneEditor.Apply(Scene.Create(), new SceneEdit.Batch([
            new SceneEdit.AddObject(wall, "壁", null, [TraitKeys.Shape]), new SceneEdit.SetProperty(wall, TraitKeys.Shape, "kind", new PropertyValue.Text("box")),
            new SceneEdit.SetProperty(wall, TraitKeys.Shape, "size", new PropertyValue.Vector(new(2, 1, 20))), new SceneEdit.SetPose(wall, new(new(0, 3.5, 0), QuaternionD.Identity)),
            new SceneEdit.AddObject(eye, "カメラ", null, [TraitKeys.Camera]),
        ])).Scene;
        using var batch = new CameraBatch(Device, scene, [(wall, scene.WorldPose(wall))], [eye], 2, 33, 21, Find);
        using var poses = Device.Allocate1D<BodyPose>([BodyPose.From(new(new(0, 3.5, 0), QuaternionD.Identity)), BodyPose.From(new(new(0, 6, 0), QuaternionD.Identity))]);
        using var color = Device.Allocate1D<uint>(batch.Length);
        using var depth = Device.Allocate1D<float>(batch.Length);
        // 選んだ世界だけを描き、ほかの世界の画像は変えない。
        depth.MemSetToZero();
        batch.Render(poses.View, color.View, depth.View, 1, 1);
        Device.Synchronize();
        var second = depth.GetAsArray1D();
        Assert.All(second[..(33 * 21)], v => Assert.Equal(0, v));
        batch.Render(poses.View, color.View, depth.View);
        Device.Synchronize();
        var values = depth.GetAsArray1D();
        Assert.All(values[..(33 * 21)].Where(v => v != 0), v => Assert.Equal(3, v, 1e-4));
        Assert.All(values[(33 * 21)..].Where(v => v != 0), v => Assert.Equal(5.5, v, 1e-4));
        Assert.Equal(values[(33 * 21)..], second[(33 * 21)..]);
        Assert.Contains(values, v => v == 0);
        Assert.True(values.Count(v => v == 0) < values.Length / 2 + 33 * 21 / 2);
    }
}
