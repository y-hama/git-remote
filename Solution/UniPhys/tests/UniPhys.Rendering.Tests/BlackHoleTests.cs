using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Rendering.Tests;

/// <summary>ブラックホールのまわりの光と、降着円盤（M8 の N-1〜N-5）。</summary>
public sealed class BlackHoleTests : IDisposable
{
    private const int width = 300, height = 300;
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private readonly RayTracer tracer;

    public BlackHoleTests() => tracer = new(devices.AcceleratorFor(DeviceRole.Rendering), _ => null);

    public void Dispose()
    {
        tracer.Dispose();
        devices.Dispose();
    }

    /// <summary>重力半径が 1 km のブラックホール。</summary>
    private static Scene Hole(double spin, params SceneEdit[] more)
    {
        var id = Guid.NewGuid();
        return SceneEditor.Apply(Scene.Create(SceneScale.Macro), new SceneEdit.Batch([new SceneEdit.AddObject(id, "ブラックホール", null, [TraitKeys.BlackHole]),
            new SceneEdit.SetProperty(id, TraitKeys.BlackHole, "mass", new PropertyValue.Real(1000 / Units.GravitationalRadius)), new SceneEdit.SetProperty(id, TraitKeys.BlackHole, "spin", new PropertyValue.Real(spin)), .. Plain(id), .. more])).Scene;
    }

    /// <summary>見やすさのための効果を外し、理論と比べられるようにする。</summary>
    private static SceneEdit[] Plain(Guid id) => [.. new (string, PropertyValue)[] { ("sky", new PropertyValue.Text("none")), ("exposure", new PropertyValue.Real(0)), ("diskPower", new PropertyValue.Real(0)), ("diskDetail", new PropertyValue.Real(0)), ("diskDepth", new PropertyValue.Real(1000)) }
        .Select(p => new SceneEdit.SetProperty(id, TraitKeys.BlackHole, p.Item1, p.Item2))];

    private static Camera Eye(double distance, double inclination, double fov)
    {
        var (s, c) = Math.SinCos(inclination);
        var back = new Vector3D(0, -s, c);
        return new Camera(back * (distance * 1000), Vector3D.UnitX, new(0, c, s), -back, fov, distance * 1000);
    }

    /// <summary>行 y で、どこにも届かない（地平面に落ちる）画素の範囲。遠くを囲む明るい物が無くても、選んだ物から分かる。</summary>
    private (int Left, int Right) Shadow(Scene scene, Camera camera, int y)
    {
        bool Falls(int x) => tracer.Pick(scene, camera, width, height, x, y) is not null;
        int Edge(int inside, int outside)
        {
            Assert.True(Falls(inside) && !Falls(outside));
            while (Math.Abs(inside - outside) > 1)
                (inside, outside) = Falls((inside + outside) / 2) ? ((inside + outside) / 2, outside) : (inside, (inside + outside) / 2);
            return inside;
        }
        return (Edge(width / 2, 0), Edge(width / 2, width - 1));
    }

    /// <summary>N-1: 回らないブラックホールの影の大きさ。sin α = 3√3 √(1 − 2/r) / r。</summary>
    [Theory]
    [InlineData(100, 0.15)]
    [InlineData(10, 1.4)]
    [InlineData(4, 2.6)]
    public void Shadow_of_a_still_hole(double distance, double fov)
    {
        var camera = Eye(distance, Math.PI / 2, fov);
        var (left, right) = Shadow(Hole(0), camera, height / 2);
        var radius = Math.Tan(Math.Asin(Math.Sqrt(27) * Math.Sqrt(1 - 2 / distance) / distance)) / camera.PixelSize(width, height);
        Assert.InRange(right + 1 - (width / 2 + radius), -1, 1);
        Assert.InRange(left - (width / 2 - radius), -1, 1);
    }

    /// <summary>N-2: 速く回るブラックホールの影の、両端の位置（Bardeen の式）。回転と逆の側が大きく張り出す。</summary>
    [Theory]
    [InlineData(0.9)]
    [InlineData(-0.9)]
    [InlineData(0.998)]
    public void Shadow_of_a_spinning_hole(double spin)
    {
        const double distance = 1000;
        var camera = Eye(distance, Math.PI / 2, 0.016);
        var (left, right) = Shadow(Hole(spin), camera, height / 2);
        // 赤道面で回る光の軌道の半径と、その衝突径数。
        var a = Math.Abs(spin);
        double Edge(double sign)
        {
            var r = 2 * (1 + Math.Cos(2.0 / 3 * Math.Acos(-sign * a)));
            return (r * r * (3 - r) - a * a * (r + 1)) / (a * (r - 1));
        }
        // 回転軸は上、カメラは −Y にいる。光と同じ向きに回る側（近い軌道）が、画面の左に来る。
        var (near, far) = (Math.Abs(Edge(1)), Math.Abs(Edge(-1)));
        var (l, r) = spin > 0 ? (near, far) : (far, near);
        // 有限の距離での、見る角度への直し方（赤道面の、止まっている観測者）。
        double Pixel(double b, double turn)
        {
            var (gtt, gtp) = (1 - 2 / distance, -2 * a / distance);
            var delta = distance * distance - 2 * distance + a * a;
            var sine = (b * turn * gtt - gtp) / Math.Sqrt(delta);
            return Math.Tan(Math.Asin(Math.Abs(sine))) / camera.PixelSize(width, height);
        }
        Assert.InRange(right + 1 - (width / 2 + Pixel(r, spin > 0 ? -1 : 1)), -1, 1);
        Assert.InRange(left - (width / 2 - Pixel(l, spin > 0 ? 1 : -1)), -1, 1);
    }

    /// <summary>N-3: 光の曲がる角度。厳密解（楕円積分）と比べる。</summary>
    [Theory]
    [InlineData(6)]
    [InlineData(20)]
    [InlineData(1000)]
    public void Deflection_of_light(double nearest)
    {
        // 衝突径数と、曲がる角度。u = 1/r を、最も近い所で滑らかになるように置き換えて積分する。
        var b = nearest / Math.Sqrt(1 - 2 / nearest);
        var (sum, n) = (0.0, 20000);
        for (var i = 0; i < n; i++)
        {
            var s = Math.Sin((i + 0.5) / n * Math.PI / 2);
            var u = s / nearest;
            var c = Math.Cos((i + 0.5) / n * Math.PI / 2);
            // 1/b² − u² (1 − 2u) = (1 − s²)·(…) と因数を分ける。
            var rest = (1 - 2 / nearest - 2 * (s * s / (1 + s)) / nearest) / (nearest * nearest);
            sum += c / nearest / Math.Sqrt(c * c * rest);
        }
        var exact = 2 * sum * (Math.PI / 2 / n) - Math.PI;

        var hole = KerrRay.Begin(new KerrData { Mass = 1f, Horizon = 2f }, new(-1e5, 0, 0), 1, 0)!.Value;
        var sine = b * Math.Sqrt(1 - 2 / 1e5) / 1e5;
        var ray = new KerrRay(hole.Start, hole.P0 + hole.P1 * (float)Math.Sqrt(1 - sine * sine) + hole.P2 * (float)sine, 0f, 1e5f);
        do
            ray = KerrRay.Advanced(ray, KerrRay.Step(ray.Radius, hole), hole);
        while (ray.X.X < 0 || ray.X.Length() < 1e5);
        // 遠くでも残る、わずかな曲がり（4/r ほど）は、向きから除く。
        var found = Math.Asin(sine) - Math.Atan2(ray.P.Y, ray.P.X);
        Assert.InRange(found / exact - 1, -1e-3 - 1e-4 / exact, 1e-3 + 1e-4 / exact);
    }

    /// <summary>
    /// N-5: 円軌道を回って光る球を、回転軸の上から見た時の、場所と色。光が届くまでの時間、重力と動きによる振動数のずれ √(1 − 3/r) を含む。
    /// </summary>
    [Theory]
    [InlineData(10)]
    [InlineData(6)]
    public void Orbiting_lamp(double r)
    {
        const double distance = 200, light = 299_792_458;
        // 球から軸の上のカメラまでの光。衝突径数 b を、進む角度が 90° になるように探す。
        (double Angle, double Time) Path(double b)
        {
            var (angle, time, n) = (0.0, 0.0, 20000);
            for (var i = 0; i < n; i++)
            {
                // r の端で滑らかになるように、間隔を取る。
                var s = (i + 0.5) / n;
                var (at, width) = (r + (distance - r) * s * s, 2 * (distance - r) * s / n);
                var speed = Math.Sqrt(1 - b * b / (at * at) * (1 - 2 / at));
                angle += b / (at * at) / speed * width;
                time += width / ((1 - 2 / at) * speed);
            }
            return (angle, time);
        }
        var (low, high) = (0.0, r / Math.Sqrt(1 - 2 / r));
        for (var i = 0; i < 50; i++)
            (low, high) = Path((low + high) / 2).Angle < Math.PI / 2 ? ((low + high) / 2, high) : (low, (low + high) / 2);
        var delay = Path(low).Time;
        var rate = 1 / Math.Pow(r, 1.5);

        // 今の位置を +X とし、過去の動きを短い直線で与える。
        var id = Guid.NewGuid();
        var scene = Hole(0, new SceneEdit.AddObject(id, "球", null, [TraitKeys.Shape, TraitKeys.Appearance, TraitKeys.Light]), new SceneEdit.SetPose(id, new(new(r * 1000, 0, 0), QuaternionD.Identity)),
            new SceneEdit.SetProperty(id, TraitKeys.Shape, "radius", new PropertyValue.Real(400)), new SceneEdit.SetProperty(id, TraitKeys.Appearance, "color", new PropertyValue.Vector(Vector3D.Zero)),
            new SceneEdit.SetProperty(id, TraitKeys.Light, "kind", new PropertyValue.Text("point")), new SceneEdit.SetProperty(id, TraitKeys.Light, "intensity", new PropertyValue.Real(0.5)));
        Vector3D At(double t) => new Vector3D(Math.Cos(rate * t), Math.Sin(rate * t), 0) * (r * 1000);
        var past = Enumerable.Range(0, 1000).Select(i =>
        {
            var (since, until) = (i * 0.4, (i + 1) * 0.4);
            var velocity = (At(-since) - At(-until)) * (1 / 0.4);
            return new Passage(new(At(-since) + velocity * since, QuaternionD.Identity), velocity * (light / 1000), since * 1000 / light, until * 1000 / light);
        });
        scene = scene with { Nodes = scene.Nodes.SetItem(id, scene.Nodes[id] with { Motion = past.First().Velocity, Past = [.. past] }) };

        var camera = Eye(distance, 0, 0.15);
        var pixel = camera.PixelSize(width, height);
        var radius = Math.Tan(Math.Asin(low * Math.Sqrt(1 - 2 / distance) / distance)) / pixel;
        var (x, y) = (width / 2.0 + radius * Math.Cos(-rate * delay), height / 2.0 - radius * Math.Sin(-rate * delay));
        // 球に当たる画素の範囲の真ん中と、中心の色。
        var hits = (from i in Enumerable.Range(-12, 25) from j in Enumerable.Range(-12, 25) where tracer.Pick(scene, camera, width, height, (int)x + i, (int)y + j) == id select (X: (int)x + i + 0.5, Y: (int)y + j + 0.5)).ToArray();
        Assert.NotEmpty(hits);
        Assert.InRange((hits.Min(h => h.X) + hits.Max(h => h.X)) / 2 - x, -1, 1);
        Assert.InRange((hits.Min(h => h.Y) + hits.Max(h => h.Y)) / 2 - y, -1, 1);
        using var table = devices.AcceleratorFor(DeviceRole.Rendering).Allocate1D(DopplerTable.Values);
        var factor = (float)(Math.Sqrt(1 - 3 / r) / Math.Sqrt(1 - 2 / distance));
        var color = DopplerTable.Tinted(0, factor, factor, new(0.5f, 0.5f, 0.5f), table.View);
        var image = tracer.Render(scene, camera, width, height);
        var at = 4 * ((int)y * width + (int)x);
        double Linear(byte v) => v / 255.0 is var c && c <= 0.04045 ? c / 12.92 : Math.Pow((v / 255.0 + 0.055) / 1.055, 2.4);
        Assert.InRange(Linear(image.Rgba[at]) / color.X, 0.97, 1.03);
        Assert.InRange(Linear(image.Rgba[at + 1]) / color.Y, 0.97, 1.03);
    }

    /// <summary>N-4: 円盤が出す光のエネルギーの和は、最も内側の円軌道までに失うエネルギーと等しい。効率は、回らない時 5.72%、回転 0.998 で 32.1%。</summary>
    [Theory]
    [InlineData(0, 0.0572)]
    [InlineData(0.998, 0.321)]
    [InlineData(-0.9, 0.039)]
    public void Disk_radiates_the_binding_energy(double spin, double efficiency)
    {
        var disk = new ThinDisk(spin);
        // 両面から出る光の、遠くで受け取るエネルギー。
        var (sum, n) = (0.0, 200000);
        for (var i = 0; i < n; i++)
        {
            var r = disk.Inner * Math.Pow(1e6, (i + 0.5) / n);
            sum += 4 * Math.PI * r * disk.Flux(r) * ThinDisk.Energy(spin, r) * r * Math.Log(1e6) / n;
        }
        var bound = 1 - ThinDisk.Energy(spin, disk.Inner);
        Assert.InRange(bound, efficiency * 0.99, efficiency * 1.01);
        Assert.InRange(sum / bound, 0.99, 1.01);
    }
}
