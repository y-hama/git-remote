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

    /// <summary>磁場を持つ気体は、大きい値ほど明るい透けない色で描き、磁力線を、値が線の間隔の整数倍の所に引く。</summary>
    [Fact]
    public void Plasma_is_painted_by_quantity_with_lines_along_the_field()
    {
        const int side = 16;
        var id = Guid.NewGuid();
        // 左半分は密度 1/4、右半分は 4。磁束は Y に比例し、線は横向きになる。
        var sheet = new PlasmaSheet(Pose.Identity, 8, side, [.. Enumerable.Range(0, side * side).Select(i => new PlasmaCell(i % side < side / 2 ? 0.25f : 4f, 1, 1))], [.. Enumerable.Range(0, (side + 1) * (side + 1)).Select(i => (i / (side + 1)) / (float)side / 4)]);
        byte[] Draw(string lines)
        {
            var scene = SceneEditor.Apply(Scene.Create(SceneScale.Macro), new SceneEdit.Batch([new SceneEdit.AddObject(id, "気体", null, [TraitKeys.Plasma]), new SceneEdit.SetProperty(id, TraitKeys.Plasma, "lines", new PropertyValue.Text(lines))])).Scene;
            scene = scene with { View = scene.View with { ShowAxes = false, ShowGrid = false, FreeCamera = new(Vector3D.Zero, 10, -Math.PI / 2, Math.PI / 2 * 0.999, 0.8) } };
            return tracer.Render(scene, Camera.Of(scene), width, height, surfaces: new Dictionary<Guid, Surface> { [id] = new(new([], [], 0), []) { Plasma = sheet } }).Rgba;
        }
        var (plain, lined) = (Draw("hide"), Draw("show"));
        int Light(byte[] image, int x, int y) => image[4 * (y * width + x)] + image[4 * (y * width + x) + 1] + image[4 * (y * width + x) + 2];
        Assert.True(Light(plain, width / 2 + 10, height / 2) > 400);
        Assert.True(Light(plain, width / 2 - 10, height / 2) < 20);
        // 左の暗い側で、明るくなった行。磁束は 0 から 1/4 まで変わるので、間隔 1/24 の線は、端を除いて5本。
        var bright = Enumerable.Range(1, height - 2).Where(y => Light(lined, width / 2 - 10, y) > 60 && Light(lined, width / 2 - 10, y) >= Light(lined, width / 2 - 10, y - 1) && Light(lined, width / 2 - 10, y) > Light(lined, width / 2 - 10, y + 1)).ToArray();
        Assert.InRange(bright.Length, 5, 7);
        Assert.All(bright, y => Assert.Equal(Light(lined, width / 2 - 10, y), Light(lined, width / 2 - 14, y), 12.0));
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
