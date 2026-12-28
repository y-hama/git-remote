using Grpc.Core;
using Grpc.Net.Client;
using Microsoft.AspNetCore.Hosting;
using Microsoft.AspNetCore.Mvc.Testing;
using MulDimen.Contracts;
using SkiaSharp;

namespace MulDimen.Api.Tests;

/// <summary>画面なしでバックエンドを動かし、操作と画像を API だけで確かめる。</summary>
public sealed class ViewerApiTests : IDisposable
{
    private readonly WebApplicationFactory<Program> factory;
    private readonly GrpcChannel channel;
    private readonly Viewer.ViewerClient viewer;
    private readonly CancellationTokenSource timeout = new(TimeSpan.FromSeconds(25));

    public ViewerApiTests() : this(null) { }

    private ViewerApiTests(string? scene)
    {
        factory = new WebApplicationFactory<Program>().WithWebHostBuilder(b =>
        {
            b.UseSetting("cpu", "true");
            if (scene is not null)
                b.UseSetting("scene", scene);
        });
        channel = GrpcChannel.ForAddress(factory.Server.BaseAddress, new() { HttpHandler = factory.Server.CreateHandler() });
        viewer = new(channel);
    }

    public void Dispose()
    {
        channel.Dispose();
        factory.Dispose();
        timeout.Dispose();
    }

    private async Task<long> Do(Command command)
    {
        var reply = await viewer.ApplyAsync(command, cancellationToken: timeout.Token);
        Assert.True(reply.Applied, reply.Message);
        return reply.Revision;
    }

    private async Task<State> StateWhen(Func<State, bool> condition)
    {
        using var call = viewer.Watch(new(), cancellationToken: timeout.Token);
        await foreach (var state in call.ResponseStream.ReadAllAsync(timeout.Token))
            if (condition(state))
                return state;
        throw new InvalidOperationException("配信が終わった");
    }

    private async Task<Frame> FrameWhen(Func<Frame, bool> condition)
    {
        using var call = viewer.Frames(new(), cancellationToken: timeout.Token);
        await foreach (var frame in call.ResponseStream.ReadAllAsync(timeout.Token))
            if (condition(frame))
                return frame;
        throw new InvalidOperationException("配信が終わった");
    }

    /// <summary>操作をすべて反映した画像。</summary>
    private async Task<Frame> Settled()
    {
        var revision = await Do(new() { Playback = new() { Playing = false } });
        return await FrameWhen(f => f.Revision >= revision);
    }

    private static int Lit(Frame frame)
    {
        using var image = SKBitmap.Decode(frame.Jpeg.ToByteArray());
        Assert.Equal((frame.Width, frame.Height), (image.Width, image.Height));
        return image.Pixels.Count(p => p.Green > 90);
    }

    [Fact]
    public async Task Turning_the_shape_changes_the_picture_and_turning_back_restores_it()
    {
        await Do(new() { Resize = new() { Width = 320, Height = 240 } });
        var first = await Settled();
        Assert.Equal((320, 240), (first.Width, first.Height));
        Assert.InRange(Lit(first), 500, 30_000);

        await Do(new() { Turn = new() { A = 0, B = 3, Radians = 0.6 } });
        var turned = await Settled();
        Assert.NotEqual(first.Jpeg, turned.Jpeg);

        await Do(new() { ResetPose = new() });
        Assert.Equal(first.Jpeg, (await Settled()).Jpeg);
    }

    [Fact]
    public async Task The_same_time_always_gives_the_same_picture()
    {
        await Do(new() { Spin = new() { A = 0, B = 3, RadiansPerSecond = 1 } });
        await Do(new() { Spin = new() { A = 1, B = 2, RadiansPerSecond = -0.4 } });
        await Do(new() { Playback = new() { Time = 12.5 } });
        var first = await Settled();
        Assert.Equal(12.5, first.Time);
        await Do(new() { Playback = new() { Playing = true, Rate = 4 } });
        var playing = await FrameWhen(f => f.Time > 13);
        Assert.NotEqual(first.Jpeg, playing.Jpeg);
        await Do(new() { Playback = new() { Playing = false, Time = 12.5 } });
        Assert.Equal(first.Jpeg, (await Settled()).Jpeg);
    }

    [Fact]
    public async Task Playing_follows_real_time_and_pausing_stops_it()
    {
        await Do(new() { Resize = new() { Width = 200, Height = 150 } });
        await Do(new() { Playback = new() { Playing = true, Rate = 2 } });
        var from = await FrameWhen(f => f.Time > 0.2);
        var clock = System.Diagnostics.Stopwatch.StartNew();
        var to = await FrameWhen(f => f.Time > from.Time + 2);
        // 読み取りの遅れを見込んで、広めに確かめる。
        Assert.InRange((to.Time - from.Time) / clock.Elapsed.TotalSeconds, 1.5, 3);
        var paused = await Settled();
        await Task.Delay(300);
        Assert.Equal(paused.Time, (await Settled()).Time);
    }

    [Fact]
    public async Task State_lists_every_plane_and_the_known_counts()
    {
        var state = await StateWhen(_ => true);
        Assert.Equal((4, 16, 32), (state.Dimension, state.Vertices, state.Edges));
        Assert.Equal(["XY", "XZ", "YZ", "XW", "YW", "ZW"], state.Planes.Select(p => p.Name));
        var revision = await Do(new() { Spin = new() { A = 1, B = 3, RadiansPerSecond = 0.5 } });
        var spun = await StateWhen(s => s.Revision >= revision);
        Assert.Equal(0.5, spun.Planes.Single(p => p.Name == "YW").RadiansPerSecond);
        await Do(new() { Projection = new() { Perspective = false } });
        var flat = await StateWhen(s => !s.Perspective);
        Assert.Equal(2, flat.Distance);
    }

    [Fact]
    public async Task Moving_the_view_or_the_projection_changes_the_picture()
    {
        await Do(new() { Resize = new() { Width = 320, Height = 240 } });
        await Do(new() { DragPose = new() { Dx = 30, Dy = 12 } });
        var seen = new List<Google.Protobuf.ByteString> { (await Settled()).Jpeg };
        foreach (var command in new Command[]
        {
            new() { Camera = new() { Kind = MoveCamera.Types.Kind.Orbit, Dx = 20 } },
            new() { Camera = new() { Kind = MoveCamera.Types.Kind.Pan, Dx = 20 } },
            new() { Camera = new() { Kind = MoveCamera.Types.Kind.Zoom, Dx = 3 } },
            new() { Projection = new() { Distance = 1.3 } },
            new() { Projection = new() { Perspective = false } },
        })
        {
            await Do(command);
            var next = (await Settled()).Jpeg;
            Assert.DoesNotContain(next, seen);
            seen.Add(next);
        }
    }

    [Fact]
    public async Task Impossible_values_are_refused_with_a_reason()
    {
        Command[] commands =
        [
            new(),
            new() { Turn = new() { A = 0, B = 4, Radians = 1 } },
            new() { Turn = new() { A = 1, B = 1, Radians = 1 } },
            new() { Turn = new() { A = 0, B = 1, Radians = double.NaN } },
            new() { Spin = new() { A = 0, B = 1, RadiansPerSecond = 100 } },
            new() { Playback = new() { Time = -1 } },
            new() { Playback = new() { Rate = double.PositiveInfinity } },
            new() { Projection = new() { Distance = 1 } },
            new() { Resize = new() { Width = 0, Height = 100 } },
            new() { Shape = new() { Kind = "e8", Dimension = 5 } },
            new() { Shape = new() { Kind = "blob", Dimension = 4 } },
            new() { Look = new() { Coloring = "blob" } },
            new() { Look = new() { LineShare = 1.1 } },
            new() { Look = new() { LineWidth = 0 } },
        ];
        foreach (var command in commands)
        {
            var reply = await viewer.ApplyAsync(command, cancellationToken: timeout.Token);
            Assert.False(reply.Applied, command.ToString());
            Assert.NotEmpty(reply.Message);
        }
    }

    [Theory, InlineData("m0-tesseract"), InlineData("m0-double-rotation"), InlineData("m1-e8-turning")]
    public async Task Demos_open_and_play(string name)
    {
        using var demo = new ViewerApiTests(Path.Combine(Scenes, name + ".muldimen.json"));
        var state = await demo.StateWhen(s => s.Time > 0.1);
        Assert.True(state.Playing);
        Assert.Empty(state.Notice);
        Assert.Contains(state.Planes, p => p.RadiansPerSecond != 0);
    }

    private async Task<State> After(Command command)
    {
        var revision = await Do(command);
        return await StateWhen(s => s.Revision >= revision);
    }

    [Fact]
    public async Task Every_listed_shape_opens_with_its_own_points_and_lines()
    {
        await Do(new() { Resize = new() { Width = 160, Height = 120 } });
        var shapes = (await StateWhen(_ => true)).Shapes;
        Assert.Contains(shapes, c => c.Kind == "e8");
        foreach (var choice in shapes)
        {
            var state = await After(new() { Shape = new() { Kind = choice.Kind, Dimension = choice.Dimension } });
            Assert.Equal((choice.Name, choice.Dimension), (state.Shape, state.Dimension));
            Assert.Equal(choice.Dimension * (choice.Dimension - 1) / 2, state.Planes.Count);
            Assert.InRange(Lit(await Settled()), 100, 12_000);
        }
    }

    [Fact]
    public async Task E8_shows_its_counts_shadow_and_thinner_lines()
    {
        await Do(new() { Resize = new() { Width = 320, Height = 240 } });
        var state = await After(new() { Shape = new() { Kind = "e8", Dimension = 8 } });
        Assert.Equal((240, 6720, 6720), (state.Vertices, state.Edges, state.ShownEdges));
        Assert.Equal(5.84, state.Shadow.Mean, 0.02);
        Assert.True(state.FlatView);
        var all = await Settled();
        var thin = await After(new() { Look = new() { LineShare = 0.1 } });
        Assert.InRange(thin.ShownEdges, 300, 1000);
        Assert.Equal(0, thin.ShownEdges % 30);
        Assert.True(Lit(await Settled()) < Lit(all));

        // 回すと今の影は変わり、平均は変わらない。
        var turned = await After(new() { Turn = new() { A = 0, B = 5, Radians = 0.7 } });
        Assert.NotEqual(state.Shadow.Now, turned.Shadow.Now, 0.01);
        Assert.Equal(state.Shadow.Mean, turned.Shadow.Mean);
    }

    [Fact]
    public async Task Colors_follow_the_chosen_values()
    {
        await Do(new() { Resize = new() { Width = 200, Height = 150 } });
        var plain = await After(new() { Turn = new() { A = 0, B = 3, Radians = 0.5 } });
        Assert.Null(plain.Scale);
        var pictures = new HashSet<Google.Protobuf.ByteString> { (await Settled()).Jpeg };
        foreach (var key in plain.Colorings.Select(c => c.Key).Where(k => k != plain.Coloring))
        {
            var state = await After(new() { Look = new() { Coloring = key } });
            Assert.True(state.Scale.Low < state.Scale.High);
            Assert.True(pictures.Add((await Settled()).Jpeg), key);
        }
    }

    [Fact]
    public async Task Showing_the_symmetric_view_glides_there_and_stays()
    {
        await Do(new() { Resize = new() { Width = 200, Height = 150 } });
        await Do(new() { Shape = new() { Kind = "e8", Dimension = 8 } });
        // 始めの姿勢が、対称に見える姿勢になっている。
        var symmetric = await Settled();
        await Do(new() { Turn = new() { A = 0, B = 5, Radians = 1 } });
        await Do(new() { Turn = new() { A = 1, B = 6, Radians = 0.8 } });
        Assert.NotEqual(symmetric.Jpeg, (await Settled()).Jpeg);
        await Do(new() { ShowSymmetric = new() });
        await Do(new() { Playback = new() { Rate = 4 } });
        await StateWhen(s => s.Time > 4.2);
        Assert.Equal(symmetric.Jpeg, (await Settled()).Jpeg);
    }

    [Fact]
    public async Task A_missing_demo_is_reported_and_the_app_still_starts()
    {
        using var demo = new ViewerApiTests("no-such-file.muldimen.json");
        var state = await demo.StateWhen(_ => true);
        Assert.Contains("no-such-file", state.Notice);
        Assert.Equal(16, state.Vertices);
    }

    private static string Scenes
    {
        get
        {
            var folder = new DirectoryInfo(AppContext.BaseDirectory);
            while (!File.Exists(Path.Combine(folder!.FullName, "MulDimen.slnx")))
                folder = folder.Parent;
            return Path.Combine(folder.FullName, "scenes");
        }
    }
}
