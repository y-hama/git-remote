using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Rendering.Tests;

/// <summary>光の確かめ。描いた画から、屈折で像がずれる量と、影のぼけ幅を測り、幾何光学の値と比べる。</summary>
public sealed class OpticsCheckTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private readonly RayTracer tracer;

    public OpticsCheckTests() => tracer = new(devices.AcceleratorFor(DeviceRole.Rendering), _ => null);

    public void Dispose()
    {
        tracer.Dispose();
        devices.Dispose();
    }

    private static IEnumerable<SceneEdit> Thing(Guid id, string shape, Vector3D at, Vector3D size, double radius, string color)
    {
        yield return new SceneEdit.AddObject(id, "物", null, [TraitKeys.Shape, TraitKeys.Appearance]);
        yield return new SceneEdit.SetProperty(id, TraitKeys.Shape, "kind", new PropertyValue.Text(shape));
        yield return new SceneEdit.SetProperty(id, TraitKeys.Shape, shape == "box" ? "size" : "radius", shape == "box" ? new PropertyValue.Vector(size) : new PropertyValue.Real(radius));
        yield return new SceneEdit.SetProperty(id, TraitKeys.Appearance, "color", new PropertyValue.Vector(color == "white" ? Vector3D.One * 0.8 : Vector3D.Zero));
        yield return new SceneEdit.SetPose(id, new(at, QuaternionD.Identity));
    }

    private static IEnumerable<SceneEdit> Lamp(Vector3D at, double radius, double intensity)
    {
        var id = Guid.NewGuid();
        yield return new SceneEdit.AddObject(id, "照明", null, [TraitKeys.Shape, TraitKeys.Light]);
        yield return new SceneEdit.SetProperty(id, TraitKeys.Shape, "radius", new PropertyValue.Real(radius));
        yield return new SceneEdit.SetProperty(id, TraitKeys.Light, "kind", new PropertyValue.Text("area"));
        yield return new SceneEdit.SetProperty(id, TraitKeys.Light, "intensity", new PropertyValue.Real(intensity));
        yield return new SceneEdit.SetPose(id, new(at, QuaternionD.Identity));
    }

    private static Scene Build(params IEnumerable<SceneEdit>[] parts)
    {
        var scene = SceneEditor.Apply(Scene.Create(), new SceneEdit.Batch([.. parts.SelectMany(p => p)])).Scene;
        return scene with { View = scene.View with { ShowGrid = false, ShowAxes = false, AmbientLight = false, IndirectLight = false } };
    }

    private double[] Columns(Scene scene, Camera camera, int width, int height, int samples)
    {
        var image = tracer.Render(scene, camera, width, height);
        for (var i = 1; i < samples; i++)
            image = tracer.Refine(i, i == samples - 1, scene, camera, width, height) ?? image;
        static double Linear(byte b) => b / 255.0 is var v && v <= 0.04045 ? v / 12.92 : Math.Pow((v + 0.055) / 1.055, 2.4);
        return [.. Enumerable.Range(0, width).Select(x => Enumerable.Range(0, height).Average(y => Linear(image.Rgba[4 * (y * width + x)])))];
    }

    /// <summary>単調に増える f(x) = value の解。</summary>
    private static double Solve(Func<double, double> f, double value, double low, double high)
    {
        for (var i = 0; i < 60; i++)
        {
            var middle = (low + high) / 2;
            (low, high) = f(middle) < value ? (middle, high) : (low, middle);
        }
        return low;
    }

    /// <summary>厚さ t のガラス板（屈折率 1.52）を斜めに通して見た点のずれが、スネルの法則の値と 1% 以内で合う。</summary>
    [Fact]
    public void Glass_slab_shifts_the_image_as_Snell_says()
    {
        const double n = 1.52, thickness = 0.3, distance = 3, elevation = Math.PI / 4, fov = 0.2;
        const int size = 401;
        var marker = Lamp(Vector3D.Zero, 0.01, 0.002).ToList();
        var slab = Guid.NewGuid();
        var glass = Thing(slab, "box", new(0, 0, 0.35), new(4, 4, thickness), 0, "white").Concat(
        [
            new SceneEdit.SetProperty(slab, TraitKeys.Appearance, "material", new PropertyValue.Text("clear")),
            new SceneEdit.SetProperty(slab, TraitKeys.Appearance, "index", new PropertyValue.Real(n)),
            new SceneEdit.SetProperty(slab, TraitKeys.Appearance, "transmission", new PropertyValue.Vector(Vector3D.One)),
        ]).ToList();
        var camera = Camera.Of(new FreeCamera(Vector3D.Zero, distance, -Math.PI / 2, elevation, fov));

        // 画面の上下の方向の位置。カメラは標識の手前の上にあるので、屈折は画面の上下にずれる。
        double Row(Scene scene, int rows)
        {
            var image = tracer.Render(scene, camera, size, size);
            for (var i = 1; i < 16; i++)
                image = tracer.Refine(i, i == 15, scene, camera, size, size) ?? image;
            double sum = 0, weighted = 0;
            for (var y = 0; y < rows; y++)
                for (var x = 0; x < size; x++)
                    if (image.Rgba[4 * (y * size + x)] is var v && v > 40)
                        (sum, weighted) = (sum + v, weighted + v * (y + 0.5));
            Assert.True(sum > 0, "標識が写っていません");
            return weighted / sum;
        }
        // ガラスの上の面には光源そのものも映る（画面の下半分）。屈折して見える像だけを、上側で測る。
        var bare = Row(Build(marker), size);
        var through = Row(Build(marker, glass), size / 2);

        // 標識の中心へ届く、屈折して曲がる光線の、鉛直からの角度 a を求める。水平の距離の和が、カメラから標識までになる。
        var height = distance * Math.Sin(elevation);
        var across = distance * Math.Cos(elevation);
        var a = Solve(a => (height - thickness) * Math.Tan(a) + thickness * Math.Tan(Math.Asin(Math.Sin(a) / n)), across, 0, Math.PI / 2 - 1e-3);
        // 画面の中心（向き elevation）との角度の差を、画素にする。
        var pixels = Math.Tan(Math.PI / 2 - elevation - a) / Math.Tan(fov / 2) * size / 2;
        var expected = Math.Abs(pixels);
        var measured = Math.Abs(through - bare);
        Console.WriteLine($"refraction shift: measured {measured:F3} px, theory {expected:F3} px, error {measured / expected - 1:P3}");
        Assert.InRange(measured / expected, 0.99, 1.01);
    }

    /// <summary>球の光源と、まっすぐな縁の影。床の明るさが、光源の見える部分を積分した値と合い、ぼけ幅が 1% 以内で合う。</summary>
    [Fact]
    public void Penumbra_width_matches_the_visible_part_of_the_lamp()
    {
        const double radius = 0.25, lampHeight = 2, edgeHeight = 1, fov = 0.0025, distance = 4, elevation = 0.2;
        const int width = 400, height = 5;
        var lamp = Lamp(new(0, 0, lampHeight), radius, 0.12).ToList();
        var floor = Thing(Guid.NewGuid(), "box", new(0, 0, -0.05), new(8, 8, 0.1), 0, "white").ToList();
        // 縁は x = 0 の線。板は x < 0 を覆う。カメラは板より低い -y の側から、板の下の床を見る。画面の列が x になる。
        var plate = Thing(Guid.NewGuid(), "box", new(-2, 0, edgeHeight), new(4, 8, 0.002), 0, "black").ToList();
        var camera = Camera.Of(new FreeCamera(Vector3D.Zero, distance, -Math.PI / 2, elevation, fov));
        var open = Columns(Build(floor, lamp), camera, width, height, 400);
        var shaded = Columns(Build(floor, lamp, plate), camera, width, height, 400);

        // 画面の中央の行は床の y = 0 を見る。列の中心が当たる所の x。
        var spacing = distance * camera.PixelSize(width, height);
        double X(int column) => (column + 0.5 - width / 2.0) * spacing;

        // 一様に光る球の、床の点 (x, 0, 0) から見える向きを積分する（照度は ∫ cosθ dω）。板に当たる向きは数えない。
        static double Visible(double x)
        {
            const int rings = 200, turns = 400;
            var to = new Vector3D(-x, 0, lampHeight);
            var d = to.Length;
            var (axis, side) = (to * (1 / d), Vector3D.UnitY);
            var up = Vector3D.Cross(axis, side);
            var narrow = Math.Sqrt(1 - radius * radius / (d * d));
            double all = 0, seen = 0;
            for (var i = 0; i < rings; i++)
            {
                var cos = 1 - (1 - narrow) * (i + 0.5) / rings;
                var sin = Math.Sqrt(1 - cos * cos);
                for (var j = 0; j < turns; j++)
                {
                    var (s, c) = Math.SinCos(2 * Math.PI * (j + 0.5) / turns);
                    var ray = axis * cos + (side * c + up * s) * sin;
                    all += ray.Z;
                    if (x + ray.X * edgeHeight / ray.Z >= 0)
                        seen += ray.Z;
                }
            }
            return seen / all;
        }

        // ざらつきを抑えるため、前後の列と平均する。
        const int half = 3;
        var measured = new double[width];
        for (var i = half; i < width - half; i++)
            measured[i] = Enumerable.Range(i - half, 2 * half + 1).Average(k => shaded[k]) / Enumerable.Range(i - half, 2 * half + 1).Average(k => open[k]);

        double Crossing(double level)
        {
            for (var i = half; i < width - half - 1; i++)
                if (measured[i] < level && measured[i + 1] >= level)
                    return X(i) + (level - measured[i]) / (measured[i + 1] - measured[i]) * spacing;
            throw new InvalidOperationException($"影の明るさが {level} を横切りません");
        }
        var expected = Solve(Visible, 0.9, -0.5, 0.5) - Solve(Visible, 0.1, -0.5, 0.5);
        var width1090 = Crossing(0.9) - Crossing(0.1);
        var worst = Enumerable.Range(half, width - 2 * half).Max(i => Math.Abs(measured[i] - Visible(X(i))));
        Console.WriteLine($"penumbra 10-90%: measured {width1090:F5} m, theory {expected:F5} m, error {width1090 / expected - 1:P3}; brightness ratio max diff {worst:F4}; floor linear max {open.Max():F3}");
        Assert.InRange(width1090 / expected, 0.99, 1.01);
    }

    /// <summary>見本「確かめ: 光の屈折と影」の値が、画面と同じ測り方で、法則の値と 1% 以内で合う。</summary>
    [Fact]
    public void The_light_sample_meets_its_lines()
    {
        var folder = new DirectoryInfo(AppContext.BaseDirectory);
        while (!File.Exists(Path.Combine(folder.FullName, "UniPhys.slnx")))
            folder = folder.Parent!;
        var scene = SceneSerializer.Load(Path.Combine(folder.FullName, "scenes", "ck-light.uniphys.json"), out _);
        using var meter = new LightMeter(devices.AcceleratorFor(DeviceRole.Rendering), _ => null);
        var runner = new CheckRunner(scene, meter.Measure);
        runner.Add(0, new WorldView(System.Collections.Immutable.ImmutableDictionary<Guid, Pose>.Empty, System.Collections.Immutable.ImmutableDictionary<Guid, BodyReport>.Empty, new WorldReport(0, 0, 0, 0, 0, 0, 0)));
        Assert.Equal(4, scene.Checks.Length);
        foreach (var (check, point) in scene.Checks.Zip(runner.Points))
            Console.WriteLine($"{check.Name}: {point.Computed:G6} / {point.Expected:G6} ({point.Error:P3})");
        Assert.All(runner.Points, p => Assert.InRange(p.Error!.Value, -0.01, 0.01));
    }
}
