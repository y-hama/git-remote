using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Rendering.Tests;

/// <summary>重い天体のそばで曲がる光（M7 の M-9〜M-11）。長さは、天体の GM/c² を 1000 m とする。</summary>
public sealed class LensTests : IDisposable
{
    private const double unit = 1000;
    private const int size = 401;
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private readonly RayTracer tracer;

    public LensTests() => tracer = new(devices.AcceleratorFor(DeviceRole.Rendering), _ => null);

    public void Dispose()
    {
        tracer.Dispose();
        devices.Dispose();
    }

    private static SceneEdit[] Ball(string name, Vector3D position, double radius, double mass, Vector3D color)
    {
        var id = Guid.NewGuid();
        return [new SceneEdit.AddObject(id, name, null, [TraitKeys.Shape, TraitKeys.Appearance, TraitKeys.Dynamics]), new SceneEdit.SetPose(id, new(position * unit, QuaternionD.Identity)),
            new SceneEdit.SetProperty(id, TraitKeys.Shape, "radius", new PropertyValue.Real(radius * unit)), new SceneEdit.SetProperty(id, TraitKeys.Appearance, "color", new PropertyValue.Vector(color)),
            new SceneEdit.SetProperty(id, TraitKeys.Dynamics, "density", new PropertyValue.Real(mass * unit / Units.GravitationalRadius / (4 * Math.PI / 3 * Math.Pow(radius * unit, 3))))];
    }

    /// <summary>+Y の向きを見た画像の、赤と緑の明るさ。</summary>
    private (double Red, double Green)[] Look(double distance, double fov, params SceneEdit[][] balls)
    {
        var scene = SceneEditor.Apply(Scene.Create(SceneScale.Normal), new SceneEdit.Batch([.. balls.SelectMany(b => b)])).Scene;
        scene = scene with { View = scene.View with { AmbientLight = true, ShowGrid = false, ShowAxes = false } };
        var image = tracer.Render(scene, new(new(0, -distance * unit, 0), Vector3D.UnitX, Vector3D.UnitZ, Vector3D.UnitY, fov, distance * unit), size, size);
        // 赤は、星だけの明るさ。天体の色にも、振動数のずれで少し赤が混ざる。
        return [.. Enumerable.Range(0, size * size).Select(i => (image.Rgba[4 * i] > image.Rgba[4 * i + 1] ? image.Rgba[4 * i] / 255.0 : 0, image.Rgba[4 * i + 1] / 255.0))];
    }

    private static readonly Vector3D red = new(1, 0, 0), green = new(0, 1, 0);
    private const double far = 1e6;

    /// <summary>天体から衝突径数 b の所を通る光の曲がる角（2次の項まで）。</summary>
    private static double Bend(double b) => 4 / b * (1 + 15 * Math.PI / 64 / b);

    /// <summary>M-9: 天体の後ろの星がずれて見える角。</summary>
    [Fact]
    public void Star_behind_a_mass_is_displaced()
    {
        const double beside = 1500, fov = 0.012;
        var seen = Look(far, fov, Ball("天体", Vector3D.Zero, 300, 1, green), Ball("星", new(beside, far, 0), 60, 1e-9, red));
        // 外側の像の中心。
        var (sum, weight) = (0.0, 0.0);
        for (var i = 0; i < seen.Length; i++)
            if (i % size > size / 2)
                (sum, weight) = (sum + (i % size - size / 2) * seen[i].Red, weight + seen[i].Red);
        Assert.True(weight > 3);
        var angle = Math.Atan(sum / weight * 2 * Math.Tan(fov / 2) / size);
        // 光が天体の横を通る所で一度に曲がるとみなした式。
        var expected = beside / (2 * far);
        for (var k = 0; k < 100; k++)
            expected = (expected + beside / (2 * far) + Bend(expected * far) / 2) / 2;
        var straight = beside / (2 * far);
        Assert.InRange((angle - straight) / (expected - straight), 0.99, 1.01);
    }

    /// <summary>真後ろの星は、輪（アインシュタインリング）に見える。</summary>
    [Fact]
    public void Star_exactly_behind_becomes_a_ring()
    {
        const double fov = 0.006;
        var seen = Look(far, fov, Ball("天体", Vector3D.Zero, 300, 1, green), Ball("星", new(0, far, 0), 60, 1e-9, red));
        var (sum, weight) = (0.0, 0.0);
        for (var i = 0; i < seen.Length; i++)
        {
            var (x, y) = (i % size - size / 2, i / size - size / 2);
            (sum, weight) = (sum + Math.Sqrt(x * x + y * y) * seen[i].Red, weight + seen[i].Red);
        }
        var expected = Math.Sqrt(2.0 / far);
        for (var k = 0; k < 100; k++)
            expected = (expected + Bend(expected * far) / 2) / 2;
        Assert.InRange(sum / weight * 2 * Math.Tan(fov / 2) / size / expected, 0.99, 1.01);
        Assert.True(weight > 500);
    }

    /// <summary>M-10: 中性子星のように重力の強い星は、裏側まで見えて、大きく見える。止まった1つの星の厳密解と比べる。</summary>
    [Fact]
    public void Compact_star_looks_larger()
    {
        const double radius = 6, distance = 10000, fov = 0.002;
        var seen = Look(distance, fov, Ball("中性子星", Vector3D.Zero, radius, 1, Vector3D.One));
        var row = size / 2 * size;
        var pixels = Enumerable.Range(0, size).Count(i => seen[row + i].Green > 0);
        // 位置の半径 r の面は、面積で測ると半径 r(1 + 1/2r)² になる。
        var area = radius * Math.Pow(1 + 0.5 / radius, 2);
        var expected = area / Math.Sqrt(1 - 2 / area) / distance / (2 * Math.Tan(fov / 2) / size) * 2;
        Assert.InRange(pixels, expected - 1.5, expected + 1.5);
        Assert.InRange(expected / (2 * radius / distance / (2 * Math.Tan(fov / 2) / size)), 1.3, 1.5);
    }

    /// <summary>曲がりが見えないほど軽い天体では、光をまっすぐ進めた画像と同じになる。</summary>
    [Fact]
    public void Light_mass_changes_nothing()
    {
        const double fov = 0.012;
        var ball = Ball("星", new(1500, far, 0), 60, 1e-9, red);
        Assert.Equal(Look(far, fov, Ball("天体", Vector3D.Zero, 300, 1e-6, green), ball), Look(far, fov, Ball("天体", Vector3D.Zero, 300, 1e-9, green), ball));
    }
}
