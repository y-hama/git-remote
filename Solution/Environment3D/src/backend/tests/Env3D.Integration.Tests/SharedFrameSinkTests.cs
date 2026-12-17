using Env3D.Protocol;
using Env3D.Rendering;
using Env3D.Server;

namespace Env3D.Integration.Tests;

public class SharedFrameSinkTests
{
    private sealed class FakePlatform : ISharedBufferPlatform
    {
        public byte[][] Planes = [];
        public int Allocations, Reposts, LastGeneration;
        public void Allocate(int planes, int bytes, int generation, int w, int h)
        {
            Planes = Enumerable.Range(0, planes).Select(_ => new byte[bytes]).ToArray();
            Allocations++; LastGeneration = generation;
        }
        public void Repost() => Reposts++;
        public void Write(int plane, ReadOnlySpan<byte> data) => data.CopyTo(Planes[plane]);
    }

    [Fact]
    public void WritesToPlanes_WaitsForDone_AndReallocatesOnResize()
    {
        var p = new FakePlatform();
        var ready = new List<FrameReady>();
        bool clients = false;
        var sink = new SharedFrameSink(p, r => { ready.Add(r); return Task.CompletedTask; }, () => clients);

        Assert.False(sink.TryAcquire(8, 4, out _));           // 共有メモリの画面がない
        clients = true;
        for (int i = 0; i < 3; i++)
        {
            Assert.True(sink.TryAcquire(8, 4, out var b));
            b.Pixels.Fill((byte)(10 + i));
            sink.Publish(b, new FrameMeta(i + 1, 1f));
        }
        Assert.Equal(1, p.Allocations);
        Assert.False(sink.TryAcquire(8, 4, out _));           // 3 面とも画面側が読んでいる
        Assert.Equal([0, 1, 2], ready.Select(r => r.Plane));
        var h = FrameHeader.Read(p.Planes[1]);
        Assert.Equal(new FrameHeader(2, 8, 4, 1, 1f, h.PublishUnixMs), h);
        Assert.Equal(11, p.Planes[1][FrameHeader.Size]);

        sink.Done(1, ready[1].Generation);
        Assert.True(sink.TryAcquire(8, 4, out var again));
        Assert.Equal(1, again.Plane);
        sink.Publish(again, new FrameMeta(4, 1f));

        sink.Done(0, ready[0].Generation + 99);               // 世代が違う返事は無視
        Assert.False(sink.TryAcquire(8, 4, out _));

        Assert.True(sink.TryAcquire(16, 8, out var big));     // 大きさが変わると作り直し、全面が空く
        Assert.Equal(2, p.Allocations);
        Assert.Equal(2, p.LastGeneration);
        sink.Publish(big, new FrameMeta(5, 1f));
        Assert.Equal(2, ready[^1].Generation);
    }

    [Fact]
    public void UnansweredPlanesAreFreedAfterTimeout()
    {
        var p = new FakePlatform();
        var sink = new SharedFrameSink(p, _ => Task.CompletedTask, () => true);
        for (int i = 0; i < 3; i++) { Assert.True(sink.TryAcquire(8, 4, out var b)); sink.Publish(b, new FrameMeta(i, 0)); }
        Assert.False(sink.TryAcquire(8, 4, out _));
        Thread.Sleep(1100);
        Assert.True(sink.TryAcquire(8, 4, out _));
        sink.Repost();
        Assert.Equal(1, p.Reposts);
    }
}
