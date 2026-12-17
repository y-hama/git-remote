using Env3D.Protocol;
using Env3D.Rendering;
using Env3D.Rendering.Export;

namespace Env3D.Server;

/// <summary>
/// 実時間の連番 (設計 04 §8): 表示しているフレームを、開始から Every ステップごとに 1 枚 PNG に保存する。
/// 同じステップの 2 枚目以降 (一時停止中の積み増し) は保存しない。保存は別スレッドで、描画を待たせない。
/// </summary>
public sealed class SequenceSink(string folder, long startStep, int every, int frames, Action<int, long> saved, Action<string> failed) : IFrameSink
{
    private FrameBuffer? _buf;
    private long _lastSaved = long.MinValue;
    private int _count;
    private Task _writes = Task.CompletedTask;

    public FrameTransport Kind => FrameTransport.WebSocket;
    public int Count => Volatile.Read(ref _count);
    public bool Finished => frames > 0 && Count >= frames;

    /// <summary>書き込みの終わりを待つ。</summary>
    public Task Flush() { lock (this) return _writes; }

    public bool TryAcquire(int width, int height, out FrameBuffer buffer)
    {
        lock (this)
        {
            if (_buf is null || _buf.Width != width || _buf.Height != height) _buf = new FrameBuffer(width, height, 0);
            buffer = _buf;
            return !Finished && _buf.TryAcquire();
        }
    }

    public void Publish(FrameBuffer buffer, FrameMeta meta)
    {
        try
        {
            long step = meta.Step;
            if (step < startStep || step == _lastSaved || (step - startStep) % every != 0 || Finished) return;
            _lastSaved = step;
            int index = Interlocked.Increment(ref _count) - 1;
            var rgb = new float[buffer.Width * buffer.Height * 3];
            var px = buffer.Pixels;
            for (int i = 0, n = buffer.Width * buffer.Height; i < n; i++)
            {
                rgb[i * 3] = px[i * 4] / 255f; rgb[i * 3 + 1] = px[i * 4 + 1] / 255f; rgb[i * 3 + 2] = px[i * 4 + 2] / 255f;
            }
            int w = buffer.Width, h = buffer.Height;
            lock (this)
            {
                _writes = _writes.ContinueWith(_ =>
                {
                    try
                    {
                        Directory.CreateDirectory(folder);
                        string png = Path.Combine(folder, FrameName(index, step));
                        using (var f = File.Create(png)) PngWriter.Write(f, w, h, rgb, 8);
                        saved(index + 1, step);
                    }
                    catch (Exception ex) { failed(ex.Message); }
                }, TaskScheduler.Default);
            }
        }
        finally { buffer.Release(); }
    }

    /// <summary>連番のファイル名 (番号は 0 から 5 桁)。</summary>
    public static string FrameName(int index, long step) => $"frame{index:D5}_step{step}.png";
}
