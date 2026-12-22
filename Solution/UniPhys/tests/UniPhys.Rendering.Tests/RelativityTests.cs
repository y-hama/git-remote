using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Rendering.Tests;

/// <summary>光速に近い速さで動く物体の見え方（M6 の L-1〜L-3、L-6）。</summary>
public sealed class RelativityTests : IDisposable
{
    private const double light = 299_792_458;
    private const int width = 240, height = 160;
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private readonly RayTracer tracer;

    public RelativityTests() => tracer = new(devices.AcceleratorFor(DeviceRole.Rendering), _ => null);

    public void Dispose()
    {
        tracer.Dispose();
        devices.Dispose();
    }

    /// <summary>原点を距離 distance から +Y の向きに見る。画面の右が +X、上が +Z。</summary>
    private (Image Image, Camera Camera) Draw(double distance, bool ambient, Vector3D position, Vector3D beta, string kind, Vector3D size, Vector3D color, Vector3D? sun = null)
    {
        var id = Guid.NewGuid();
        var scene = Scene.Create(SceneScale.Normal);
        scene = SceneEditor.Apply(scene, new SceneEdit.Batch([new SceneEdit.AddObject(id, "物体", null, [TraitKeys.Shape, TraitKeys.Appearance]), new SceneEdit.SetPose(id, new(position, QuaternionD.Identity)),
            new SceneEdit.SetProperty(id, TraitKeys.Shape, "kind", new PropertyValue.Text(kind)), new SceneEdit.SetProperty(id, TraitKeys.Appearance, "color", new PropertyValue.Vector(color)),
            kind == "sphere" ? new SceneEdit.SetProperty(id, TraitKeys.Shape, "radius", new PropertyValue.Real(size.X)) : new SceneEdit.SetProperty(id, TraitKeys.Shape, "size", new PropertyValue.Vector(size))])).Scene;
        if (sun is { } angle)
        {
            var lamp = Guid.NewGuid();
            scene = SceneEditor.Apply(scene, new SceneEdit.Batch([new SceneEdit.AddObject(lamp, "光", null, [TraitKeys.Light]), new SceneEdit.SetProperty(lamp, TraitKeys.Light, "kind", new PropertyValue.Text("directional")),
                new SceneEdit.SetProperty(lamp, TraitKeys.Light, "intensity", new PropertyValue.Real(angle.Length)), new SceneEdit.SetPose(lamp, new(Vector3D.Zero, Toward(angle.Normalized())))])).Scene;
        }
        scene = scene with { Nodes = scene.Nodes.SetItem(id, scene.Nodes[id] with { Motion = beta * light }) };
        scene = scene with { View = scene.View with { ShowAxes = false, ShowGrid = false, AmbientLight = ambient, FreeCamera = new(Vector3D.Zero, distance, -Math.PI / 2, 0, 0.8) } };
        var camera = Camera.Of(scene);
        return (tracer.Render(scene, camera, width, height), camera);
    }

    /// <summary>+Z を to へ向ける回転。</summary>
    private static QuaternionD Toward(Vector3D to)
    {
        var axis = Vector3D.Cross(Vector3D.UnitZ, to);
        return new QuaternionD(axis.X, axis.Y, axis.Z, 1 + to.Z).Normalized();
    }

    /// <summary>明るい画素の範囲。</summary>
    private static (int Left, int Right, int Top, int Bottom) Extent(Image image)
    {
        var (left, right, top, bottom) = (width, -1, height, -1);
        for (var y = 0; y < height; y++)
            for (var x = 0; x < width; x++)
                if (image.Rgba[4 * (y * width + x)] + image.Rgba[4 * (y * width + x) + 1] + image.Rgba[4 * (y * width + x) + 2] > 0)
                    (left, right, top, bottom) = (Math.Min(left, x), Math.Max(right, x), Math.Min(top, y), Math.Max(bottom, y));
        return (left, right, top, bottom);
    }

    /// <summary>L-1: 縮んでいるはずの球は、光の遅れのために、回った丸い球に見える。</summary>
    [Theory]
    [InlineData(0)]
    [InlineData(0.6)]
    [InlineData(0.9)]
    public void Fast_sphere_still_looks_round(double beta)
    {
        // 光が届くまでに動く分だけ先に置き、画面の中央に見えるようにする。
        var (image, _) = Draw(20, true, new(beta * 20, 0, 0), new(beta, 0, 0), "sphere", new(4, 0, 0), Vector3D.One);
        var (left, right, top, bottom) = Extent(image);
        Assert.InRange((right - left) - (bottom - top), -1, 1);
        Assert.InRange(right - left, 60, 90);
    }

    /// <summary>L-2: 横切る棒の見かけの両端は、光がそこを出た時刻の位置にある。近づく側と遠ざかる側で、長さが違って見える。</summary>
    [Theory]
    [InlineData(0.8, -5)]
    [InlineData(0.8, 0)]
    [InlineData(0.8, 7)]
    [InlineData(-0.8, 7)]
    [InlineData(0, 3)]
    public void Ends_of_a_fast_rod_appear_where_the_light_left(double beta, double seen)
    {
        const double distance = 20, half = 3;
        // 真ん中が seen にあった時に出た光が、今届く。今の真ん中は、その間に動いた先にある。
        var at = seen + beta * Math.Sqrt(distance * distance + seen * seen);
        var (image, camera) = Draw(distance, true, new(at, 0, 0), new(beta, 0, 0), "box", new(2 * half, 0.02, 0.6), Vector3D.One);
        // 端が x₀ にあり、時刻 −√(D²+x²) に出た光が今届く: x = x₀ − β√(D²+x²)。
        double Seen(double end)
        {
            var (x0, x) = (at + end * half * Math.Sqrt(1 - beta * beta), 0.0);
            for (var i = 0; i < 200; i++)
                x = x0 - beta * Math.Sqrt(distance * distance + x * x);
            return x;
        }
        double Column(double x) => width / 2.0 + x / distance / camera.PixelSize(width, height);
        var (left, right, _, _) = Extent(image);
        var (a, b) = (Column(Seen(-1)), Column(Seen(1)));
        if (a > 1)
            Assert.InRange(left - a, -1, 1);
        if (b < width - 1)
            Assert.InRange(right + 1 - b, -1, 1);
        Assert.True(a > 1 || b < width - 1);
    }

    /// <summary>L-3: 白い面の色は、ドップラー効果で温度の変わった黒体と同じになる。表の途中の値でも合う。</summary>
    [Theory]
    [InlineData(1, 1)]
    [InlineData(1.37, 1.37)]
    [InlineData(0.61, 0.61)]
    [InlineData(2.9, 1.7)]
    [InlineData(0.31, 0.57)]
    public void White_surface_turns_into_a_black_body_of_another_temperature(double all, double last)
    {
        // 明るさの比だけは、赤緑青に直す前の、目の感度との積分で比べる。
        (double, double, double) Color(double kelvin)
        {
            double r = 0, g = 0, b = 0;
            for (var nm = 360.5; nm < 830; nm++)
            {
                double Bell(double center, double below, double above) => Math.Exp(-Math.Pow((nm - center) / (nm < center ? below : above), 2) / 2);
                var x = 1.056 * Bell(599.8, 37.9, 31.0) + 0.362 * Bell(442.0, 16.0, 26.7) - 0.065 * Bell(501.1, 20.4, 26.2);
                var y = 0.821 * Bell(568.8, 46.9, 40.5) + 0.286 * Bell(530.9, 16.3, 31.1);
                var z = 1.217 * Bell(437.0, 11.8, 36.0) + 0.681 * Bell(459.0, 26.0, 13.8);
                // I(ν) ÷ ν³ が変わらないことから、波長あたりの強さは、元の波長での値の 倍率⁵ 倍。
                var power = Math.Pow(kelvin / DopplerTable.White, 5) * DopplerTable.Planck(nm * kelvin / DopplerTable.White, DopplerTable.White);
                r += power * (3.2404542 * x - 1.5371385 * y - 0.4985314 * z);
                g += power * (-0.9692660 * x + 1.8760108 * y + 0.0415560 * z);
                b += power * (0.0556434 * x - 0.2040259 * y + 1.0572252 * z);
            }
            return (r, g, b);
        }

        var (seen, still) = (Color(DopplerTable.White * all), Color(DopplerTable.White));
        using var table = devices.AcceleratorFor(DeviceRole.Rendering).Allocate1D(DopplerTable.Values);
        var found = DopplerTable.Tinted(0, (float)all, (float)last, new(1f, 1f, 1f), table.View);
        var brightest = Math.Max(seen.Item1 / still.Item1, Math.Max(seen.Item2 / still.Item2, seen.Item3 / still.Item3));
        Assert.InRange((found.X - Math.Max(0, seen.Item1 / still.Item1)) / brightest, -0.01, 0.01);
        Assert.InRange((found.Y - Math.Max(0, seen.Item2 / still.Item2)) / brightest, -0.01, 0.01);
        Assert.InRange((found.Z - Math.Max(0, seen.Item3 / still.Item3)) / brightest, -0.01, 0.01);
    }

    /// <summary>まっすぐ近づく白い板は青く明るく、遠ざかる板は赤く暗い。ゆっくりなら、止まっている時と同じに見える。</summary>
    [Fact]
    public void Approaching_plate_is_blue_and_receding_plate_is_red()
    {
        (int R, int G, int B) Center(double beta)
        {
            var (image, _) = Draw(20, false, new(0, beta * 20, 0), new(0, beta, 0), "box", new(6, 0.1, 6), Vector3D.One * 0.8, new Vector3D(0, -0.1, 0));
            var i = 4 * (height / 2 * width + width / 2);
            return (image.Rgba[i], image.Rgba[i + 1], image.Rgba[i + 2]);
        }

        var (still, slow, near, far) = (Center(0), Center(2e-4), Center(-0.2), Center(0.2));
        Assert.InRange(slow.R - still.R, -1, 1);
        Assert.InRange(slow.B - still.B, -1, 1);
        Assert.True(near.B > near.R && near.G > still.G, $"{near} {still}");
        Assert.True(far.R > far.B && far.G < still.G && far.G > 0, $"{far} {still}");
    }

    /// <summary>速さ beta で動く観測者が +Y を向いて見た画像。観測者は原点にいる。</summary>
    private (Image Image, Camera Camera) Look(Vector3D beta, bool ambient, params (Vector3D Position, Vector3D Size, bool Round)[] bodies)
    {
        var eye = Guid.NewGuid();
        var scene = SceneEditor.Apply(Scene.Create(SceneScale.Normal), new SceneEdit.AddObject(eye, "カメラ", null, [TraitKeys.Camera])).Scene;
        foreach (var (position, size, round) in bodies)
        {
            var id = Guid.NewGuid();
            scene = SceneEditor.Apply(scene, new SceneEdit.Batch([new SceneEdit.AddObject(id, "物体", null, [TraitKeys.Shape, TraitKeys.Appearance]), new SceneEdit.SetPose(id, new(position, QuaternionD.Identity)),
                new SceneEdit.SetProperty(id, TraitKeys.Shape, "kind", new PropertyValue.Text(round ? "sphere" : "box")), new SceneEdit.SetProperty(id, TraitKeys.Appearance, "color", new PropertyValue.Vector(Vector3D.One * 0.8)),
                round ? new SceneEdit.SetProperty(id, TraitKeys.Shape, "radius", new PropertyValue.Real(size.X)) : new SceneEdit.SetProperty(id, TraitKeys.Shape, "size", new PropertyValue.Vector(size))])).Scene;
        }
        scene = scene with { Nodes = scene.Nodes.SetItem(eye, scene.Nodes[eye] with { Motion = beta * light }), View = scene.View with { ActiveCamera = eye, ShowAxes = false, ShowGrid = false, AmbientLight = ambient } };
        var camera = Camera.Of(scene);
        return (tracer.Render(scene, camera, width, height), camera);
    }

    /// <summary>L-6: 動く観測者には、星が進む向きへ集まって見える。tan(θ'/2) = √((1−β)/(1+β)) tan(θ/2)。</summary>
    [Theory]
    [InlineData(0.5, 0.6)]
    [InlineData(0.9, 1.2)]
    [InlineData(-0.3, 0.15)]
    public void Stars_crowd_toward_the_direction_of_motion(double beta, double angle)
    {
        var (sin, cos) = Math.SinCos(angle);
        // 進む向きの星は小さく見えるので、画素より大きく写る大きさにする。右と上で、向きによらないことも確かめる。
        var (image, camera) = Look(new(0, beta, 0), true, (new Vector3D(sin, cos, 0) * 1000, new(24, 24, 24), true), (new Vector3D(0, cos, sin * 0.5).Normalized() * 1000, new(24, 24, 24), true));
        double Seen(double theta) => Math.Tan(2 * Math.Atan(Math.Sqrt((1 - beta) / (1 + beta)) * Math.Tan(theta / 2)));
        var scale = camera.PixelSize(width, height);
        foreach (var (x, y) in new[] { (width / 2 + Seen(angle) / scale, height / 2.0), (width / 2.0, height / 2 - Seen(Math.Atan2(sin * 0.5, cos)) / scale) })
        {
            // 星の円の重心。
            var (n, sx, sy) = (0, 0.0, 0.0);
            for (var j = Math.Max(0, (int)y - 14); j < Math.Min(height, y + 14); j++)
                for (var i = Math.Max(0, (int)x - 14); i < Math.Min(width, x + 14); i++)
                    if (image.Rgba[4 * (j * width + i) + 1] > 0)
                        (n, sx, sy) = (n + 1, sx + i + 0.5, sy + j + 0.5);
            Assert.True(n > 0, $"({x}, {y})");
            Assert.InRange(sx / n - x, -1, 1);
            Assert.InRange(sy / n - y, -1, 1);
        }
    }

    /// <summary>相対性原理: 止まった板へ近づく観測者にも、止まった観測者へ近づく板にも、同じ色に見える。</summary>
    [Theory]
    [InlineData(0.25)]
    [InlineData(-0.25)]
    public void Only_the_relative_motion_matters(double beta)
    {
        var (a, _) = Look(new(0, beta, 0), true, (new(0, 20, 0), new(30, 0.1, 30), false));
        var (b, _) = Draw(20, true, new(0, -beta * 20, 0), new(0, -beta, 0), "box", new(30, 0.1, 30), Vector3D.One * 0.8);
        for (var c = 0; c < 3; c++)
        {
            var i = 4 * (height / 2 * width + width / 2) + c;
            Assert.True(a.Rgba[i] > 0);
            Assert.InRange(a.Rgba[i] - b.Rgba[i], -1, 1);
        }
    }

    /// <summary>途中で止まった球は、その光が届くまでは、動いていた時の姿で見える。</summary>
    [Theory]
    [InlineData(10, -1)]
    [InlineData(100, 0)]
    public void Change_of_motion_is_seen_after_the_light_arrives(double nanoseconds, int expected)
    {
        var (id, age) = (Guid.NewGuid(), nanoseconds * 1e-9);
        var scene = SceneEditor.Apply(Scene.Create(SceneScale.Normal), new SceneEdit.Batch([new SceneEdit.AddObject(id, "球", null, [TraitKeys.Shape, TraitKeys.Appearance]), new SceneEdit.SetProperty(id, TraitKeys.Shape, "radius", new PropertyValue.Real(0.5))])).Scene;
        var velocity = new Vector3D(0.6 * light, 0, 0);
        // 目までの 20 m を、光は約 67 ns で進む。
        Passage[] past = [new(Pose.Identity, Vector3D.Zero, 0, age), new(new(velocity * age, QuaternionD.Identity), velocity, age, double.PositiveInfinity)];
        scene = scene with { Nodes = scene.Nodes.SetItem(id, scene.Nodes[id] with { Past = [.. past] }), View = scene.View with { ShowAxes = false, ShowGrid = false, AmbientLight = true, FreeCamera = new(Vector3D.Zero, 20, -Math.PI / 2, 0, 0.8) } };
        var camera = Camera.Of(scene);
        var (left, right, _, _) = Extent(tracer.Render(scene, camera, width, height));
        // 動いていた球の中心は、t 秒前に −0.6c (t − age) にあった。c²t² = 20² + その2乗。
        double Path(double t) => light * light * t * t - 400 - Math.Pow(0.6 * light * (t - age), 2);
        var (low, high) = (age, 1e-6);
        for (var i = 0; i < 60; i++)
            (low, high) = Path((low + high) / 2) < 0 ? ((low + high) / 2, high) : (low, (low + high) / 2);
        var x = expected * 0.6 * light * (low - age);
        Assert.InRange((left + right + 1) / 2.0 - (width / 2 + x / 20 / camera.PixelSize(width, height)), -1.5, 1.5);
        Assert.True(right > left + 3);
    }
}
