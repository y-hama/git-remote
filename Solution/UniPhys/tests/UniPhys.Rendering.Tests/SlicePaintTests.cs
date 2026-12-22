using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Rendering.Tests;

/// <summary>電場と磁場の断面の描画。</summary>
public sealed class SlicePaintTests : IDisposable
{
    private const int width = 64, height = 48;
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private readonly RayTracer tracer;

    public SlicePaintTests() => tracer = new(devices.AcceleratorFor(DeviceRole.Rendering), _ => null);

    public void Dispose()
    {
        tracer.Dispose();
        devices.Dispose();
    }

    /// <summary>真上から見た画像の中央の色。面ごとに、高さと、右半分の値（左半分は符号が逆）を渡す。</summary>
    private (byte R, byte G, byte B) At(int x, double? ball, params (double Z, float Value, bool Signed)[] slices)
    {
        var scene = Scene.Create(SceneScale.Normal);
        var surfaces = new Dictionary<Guid, Surface>();
        foreach (var s in slices)
        {
            var id = Guid.NewGuid();
            scene = SceneEditor.Apply(scene, new SceneEdit.AddObject(id, "面" + surfaces.Count, null, [TraitKeys.FieldSlice])).Scene;
            surfaces[id] = new(new([], [], 0), []) { Slice = new(new(new(0, 0, s.Z), QuaternionD.Identity), 4, 4, 2, 2, [-s.Value, s.Value, -s.Value, s.Value], 1, s.Signed) };
        }
        if (ball is { } z)
        {
            var solid = Guid.NewGuid();
            scene = SceneEditor.Apply(scene, new SceneEdit.Batch([new SceneEdit.AddObject(solid, "球", null, [TraitKeys.Shape]), new SceneEdit.SetPose(solid, new(new(0, 0, z), QuaternionD.Identity)), new SceneEdit.SetProperty(solid, "shape", "radius", new PropertyValue.Real(2))])).Scene;
        }
        scene = scene with { View = scene.View with { ShowAxes = false, ShowGrid = false, AmbientLight = true, FreeCamera = new(Vector3D.Zero, 10, -Math.PI / 2, Math.PI / 2 * 0.999, 0.8) } };
        var image = tracer.Render(scene, Camera.Of(scene), width, height, surfaces: surfaces);
        var i = 4 * (height / 2 * width + x);
        return (image.Rgba[i], image.Rgba[i + 1], image.Rgba[i + 2]);
    }

    /// <summary>正は橙、負は青で、強いほど濃い。面の外と、値が 0 の所は変わらない。</summary>
    [Fact]
    public void Sign_gives_the_hue_and_strength_gives_the_opacity()
    {
        var (right, left) = (At(width / 2 + 8, null, (0, 1, true)), At(width / 2 - 9, null, (0, 1, true)));
        Assert.True(right.R > right.G && right.G > right.B, $"{right}");
        Assert.True(left.B > left.G && left.G > left.R, $"{left}");
        Assert.True(At(width / 2 + 8, null, (0, 0.3f, true)).R < right.R);
        Assert.Equal((0, 0, 0), At(2, null, (0, 1, true)));
        Assert.Equal((0, 0, 0), At(width / 2 + 8, null, (0, 0, true)));
        var strength = At(width / 2 + 8, null, (0, 1, false));
        Assert.True(strength.G > strength.R && strength.G > strength.B, $"{strength}");
    }

    /// <summary>矢印は、場の向きに細くとがる。面から外れる場では消える。</summary>
    [Fact]
    public void Arrow_points_along_the_field()
    {
        byte[] Draw(float x, float y)
        {
            var id = Guid.NewGuid();
            var scene = SceneEditor.Apply(Scene.Create(SceneScale.Normal), new SceneEdit.AddObject(id, "面", null, [TraitKeys.FieldSlice])).Scene;
            scene = scene with { View = scene.View with { ShowAxes = false, ShowGrid = false, AmbientLight = true, FreeCamera = new(Vector3D.Zero, 10, -Math.PI / 2, Math.PI / 2 * 0.999, 0.8) } };
            var slice = new FieldSlice(Pose.Identity, 8, 8, 2, 2, [0, 0, 0, 0], 1, false) { Arrows = new(1, 1, [(x, y, 1)]) };
            return tracer.Render(scene, Camera.Of(scene), width, height, surfaces: new Dictionary<Guid, Surface> { [id] = new(new([], [], 0), []) { Slice = slice } }).Rgba;
        }

        // 明るい画素の重心は、広い三角形のある、矢印の先の側に寄る。面の X は画面の右、Y は上。
        (double X, double Y) Center(byte[] image)
        {
            double sum = 0, sx = 0, sy = 0;
            for (var row = 14; row < height - 14; row++)
                for (var column = 22; column < width - 22; column++)
                    if (image[4 * (row * width + column)] is var light)
                        (sum, sx, sy) = (sum + light, sx + light * (column + 0.5 - width / 2.0), sy + light * (height / 2.0 - row - 0.5));
            return sum > 0 ? (sx / sum, sy / sum) : default;
        }

        Assert.True(Center(Draw(1, 0)) is { X: > 0.5, Y: > -0.5 and < 0.5 });
        Assert.True(Center(Draw(-1, 0)) is { X: < -0.5 });
        Assert.True(Center(Draw(0, 1)) is { Y: > 0.5, X: > -0.5 and < 0.5 });
        Assert.Equal(default, Center(Draw(0, 0)));
    }

    /// <summary>物体の後ろの面は見えない。2枚あれば、手前の面が濃く見える。並べる順番にはよらない。</summary>
    [Fact]
    public void Nearer_things_hide_farther_ones()
    {
        var x = width / 2 + 8;
        Assert.Equal(At(x, 0), At(x, 0, (-3, 1, true)));
        Assert.NotEqual(At(x, 0), At(x, 0, (3, 1, true)));
        var near = At(x, null, (1, 1, true), (-1, 1, false));
        Assert.True(near.R > near.G, $"{near}");
        Assert.Equal(near, At(x, null, (-1, 1, false), (1, 1, true)));
    }
}
