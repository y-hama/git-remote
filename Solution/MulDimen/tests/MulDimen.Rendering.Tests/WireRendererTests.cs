using System.Diagnostics;
using System.Numerics;
using Xunit.Abstractions;

namespace MulDimen.Rendering.Tests;

public sealed class WireRendererTests : IDisposable
{
    private static readonly Vector3 Red = new(1, 0, 0), Green = new(0, 1, 0);
    private readonly ComputeDevice device = new(cpuOnly: true);
    private readonly WireRenderer renderer;

    private readonly ITestOutputHelper output;

    public WireRendererTests(ITestOutputHelper output) => (this.output, renderer) = (output, new(device));

    public void Dispose()
    {
        renderer.Dispose();
        device.Dispose();
    }

    private static (int R, int G, int B) At(Image image, float x, float y)
    {
        var i = ((int)y * image.Width + (int)x) * 4;
        return (image.Rgba[i], image.Rgba[i + 1], image.Rgba[i + 2]);
    }

    private static bool IsRed((int R, int G, int B) c) => c.R > 60 && c.G < 50;
    private static bool IsGreen((int R, int G, int B) c) => c.G > 60 && c.R < 50;

    [Theory, InlineData(400, 300), InlineData(301, 517)]
    public void A_wire_appears_exactly_where_the_camera_puts_it(int width, int height)
    {
        var camera = Camera.Home.Orbit(0.2f, -0.1f).Pan(0.05f, 0.02f);
        Vector3 a = new(-0.6f, 0.2f, 0.3f), b = new(0.5f, -0.4f, -0.2f);
        var image = renderer.Render([new(a, b, 0.02f, Red)], camera, width, height);
        for (var i = 0; i <= 10; i++)
        {
            var p = camera.Project(Vector3.Lerp(a, b, i / 10f), width, height);
            Assert.True(IsRed(At(image, p.X, p.Y)), $"{i}/10 の点が ({p.X}, {p.Y}) に無い");
        }
        // 写った画素は、どれも線から太さの分までの所にある。
        var pa = camera.Project(a, width, height);
        var pb = camera.Project(b, width, height);
        Vector2 start = new(pa.X, pa.Y), along = new Vector2(pb.X, pb.Y) - start;
        var reach = Camera.Focal(width, height) * 0.02f / Math.Min(pa.Depth, pb.Depth) * 1.1f + 1.5f;
        var count = 0;
        for (var y = 0; y < height; y++)
            for (var x = 0; x < width; x++)
                if (IsRed(At(image, x, y)))
                {
                    count++;
                    var at = new Vector2(x + 0.5f, y + 0.5f);
                    var t = Math.Clamp(Vector2.Dot(at - start, along) / along.LengthSquared(), 0, 1);
                    Assert.InRange(Vector2.Distance(at, start + along * t), 0, reach);
                }
        Assert.InRange(count, along.Length(), along.Length() * 2 * reach + 4 * reach * reach);
    }

    [Fact]
    public void The_nearer_wire_hides_the_farther_one_in_any_order()
    {
        var camera = new Camera(0, 0, 3, Vector3.Zero);
        Wire near = new(new(0.5f, -0.5f, 0), new(0.5f, 0.5f, 0), 0.05f, Red), far = new(new(-0.5f, 0, -0.5f), new(-0.5f, 0, 0.5f), 0.05f, Green);
        foreach (var wires in new[] { new[] { near, far }, [far, near] })
        {
            var image = renderer.Render(wires, camera, 200, 200);
            Assert.True(IsRed(At(image, 100, 100)));
            Assert.True(IsGreen(At(image, 100, 75)));
        }
    }

    [Fact]
    public void A_wire_seen_end_on_looks_like_a_ball()
    {
        var image = renderer.Render([new(new(-0.5f, 0, 0), new(0.5f, 0, 0), 0.1f, Red)], new(0, 0, 3, Vector3.Zero), 200, 200);
        var radius = Camera.Focal(200, 200) * 0.1f / 2.5f;
        Assert.True(IsRed(At(image, 100, 100)));
        Assert.True(IsRed(At(image, 100 + radius * 0.8f, 100)));
        Assert.False(IsRed(At(image, 100 + radius * 1.3f, 100)));
    }

    [Fact]
    public void Splitting_the_image_into_tiles_loses_nothing()
    {
        // 太い線を画面の端や視点のすぐ近くに置いても、区画の境目で欠けない。左右を反転した場面が、反転した画像になることで確かめる。
        var random = new Random(3);
        float Next(float size) => (random.NextSingle() * 2 - 1) * size;
        var wires = Enumerable.Range(0, 60).Select(_ =>
            new Wire(new(Next(2.6f), Next(2), Next(2)), new(Next(2.6f), Next(2), Next(2)), 0.01f + random.NextSingle() * 0.2f, Red)).ToArray();
        var camera = new Camera(0, 0, 3, Vector3.Zero);
        static Vector3 Flip(Vector3 p) => p with { Y = -p.Y };
        var image = renderer.Render(wires, camera, 232, 168);
        var flipped = renderer.Render([.. wires.Select(w => w with { A = Flip(w.A), B = Flip(w.B) })], camera, 232, 168);
        var different = 0;
        for (var y = 0; y < 168; y++)
            for (var x = 0; x < 232; x++)
                if (Math.Abs(At(image, x, y).R - At(flipped, 231 - x, y).R) > 90)
                    different++;
        // 画素の中の4か所は左右対称ではないので、縁の画素だけは少し違う。
        Assert.InRange(different, 0, 40);
    }

    [Fact]
    public void Without_perspective_depth_does_not_change_the_size_or_place()
    {
        var camera = Camera.Front;
        var near = renderer.Render([Wire.Ball(new(0.4f, 0.3f, 0.9f), 0.1f, Red)], camera, 200, 160);
        var far = renderer.Render([Wire.Ball(new(0.4f, 0.3f, -5), 0.1f, Red)], camera, 200, 160);
        var behind = renderer.Render([Wire.Ball(new(0.4f, 0.3f, 9), 0.1f, Red)], camera, 200, 160);
        var scale = Camera.Focal(200, 160) / camera.Distance;
        // X は右、Y は上。
        Assert.True(IsRed(At(near, 100 + 0.4f * scale, 80 - 0.3f * scale)));
        foreach (var other in new[] { far, behind })
            Assert.InRange(near.Rgba.Zip(other.Rgba, (a, b) => Math.Abs(a - b)).Max(), 0, 8);
    }

    [Fact]
    public void Color_blends_from_one_end_to_the_other()
    {
        var image = renderer.Render([new(new(-0.8f, 0, 0), new(0.8f, 0, 0), 0.05f, Red, Green)], Camera.Front, 200, 200);
        var scale = Camera.Focal(200, 200) / Camera.Front.Distance;
        Assert.True(IsRed(At(image, 100 - 0.8f * scale, 100)));
        Assert.True(IsGreen(At(image, 100 + 0.8f * scale, 100)));
        var (r, g, _) = At(image, 100, 100);
        Assert.InRange(Math.Abs(r - g), 0, 12);
    }

    [Fact]
    public void Thousands_of_lines_are_drawn_in_reasonable_time_on_the_cpu()
    {
        var random = new Random(5);
        Vector3 Next() => Vector3.Normalize(new(random.NextSingle() - 0.5f, random.NextSingle() - 0.5f, random.NextSingle() - 0.5f));
        var wires = Enumerable.Range(0, 6720).Select(_ => new Wire(Next(), Next(), 0.002f, Red)).ToArray();
        renderer.Render(wires, Camera.Front, 960, 720);
        var clock = Stopwatch.StartNew();
        renderer.Render(wires, Camera.Front, 960, 720);
        output.WriteLine($"{clock.Elapsed.TotalMilliseconds:0} ms");
        Assert.True(clock.Elapsed < TimeSpan.FromSeconds(4), $"{clock.Elapsed}");
    }

    [Fact]
    public void An_empty_scene_is_only_background()
    {
        var image = renderer.Render([], Camera.Home, 64, 48);
        Assert.Single(image.Rgba.Chunk(4).Select(p => (p[0], p[1], p[2])).Distinct());
    }

    [Fact]
    public void Camera_moves_the_picture_with_the_cursor()
    {
        var home = Camera.Home.Project(Vector3.Zero, 400, 300);
        Assert.Equal(200, home.X, 0.01f);
        Assert.Equal(150, home.Y, 0.01f);
        var panned = Camera.Home.Pan(0.1f, 0.2f).Project(Vector3.Zero, 400, 300);
        Assert.Equal(200 + 30, panned.X, 0.5f);
        Assert.Equal(150 + 60, panned.Y, 0.5f);
        // 手前の点は、つかんで回す向きに動く。
        var front = -Camera.Home.Forward * 0.5f;
        var turned = Camera.Home.Orbit(0.05f, 0.05f).Project(front, 400, 300);
        Assert.True(turned.X > 201 && turned.Y > 151, $"{turned}");
    }

    [Fact]
    public void A_full_hd_picture_is_drawn_in_reasonable_time_on_the_cpu()
    {
        var corners = Enumerable.Range(0, 16).Select(i => new Vector3((i & 1) - 0.5f, (i >> 1 & 1) - 0.5f, (i >> 2 & 1) - 0.5f) * ((i & 8) == 0 ? 1 : 0.5f)).ToArray();
        var wires = (from i in Enumerable.Range(0, 16) from j in new[] { 1, 2, 4, 8 } where (i & j) == 0 select new Wire(corners[i], corners[i | j], 0.012f, Red)).ToArray();
        renderer.Render(wires, Camera.Home, 1920, 1080);
        var clock = Stopwatch.StartNew();
        renderer.Render(wires, Camera.Home, 1920, 1080);
        output.WriteLine($"{clock.Elapsed.TotalMilliseconds:0} ms");
        Assert.True(clock.Elapsed < TimeSpan.FromSeconds(2), $"{clock.Elapsed}");
    }
}
