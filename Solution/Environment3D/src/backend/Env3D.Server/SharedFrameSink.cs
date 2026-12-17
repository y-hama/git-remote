using System.Diagnostics;
using Env3D.Protocol;
using Env3D.Rendering;

namespace Env3D.Server;

/// <summary>
/// 共有メモリの実体 (Windows では WebView2 の CoreWebView2SharedBuffer)。
/// 面を確保して画面側に渡す処理と、面への書き込みだけを受け持つ。
/// </summary>
public interface ISharedBufferPlatform
{
    /// <summary>bytesPerPlane バイトの面を planes 個作り直し、画面側に渡す。generation は画面側への付加情報。</summary>
    void Allocate(int planes, int bytesPerPlane, int generation, int width, int height);
    /// <summary>今ある面を画面側に渡し直す (ページの再読み込み時など)。</summary>
    void Repost();
    /// <summary>面 plane に data を書く (ヘッダ + 画素)。</summary>
    void Write(int plane, ReadOnlySpan<byte> data);
}

/// <summary>
/// 共有メモリ転送路 (設計 01 §9.3)。面は 3 枚。描いた面の番号を frame.ready で知らせ、画面側が frame.done で返すまで再利用しない
/// (読んでいる途中の面を書き換えない)。返事がない面は 1 秒で解放する (ページの再読み込みなどに備える)。
/// </summary>
public sealed class SharedFrameSink(ISharedBufferPlatform platform, Func<FrameReady, Task> notify, Func<bool> hasClients) : IFrameSink
{
    public const int Planes = 3;
    private static readonly double TimeoutSeconds = 1.0;
    private readonly object _gate = new();
    private readonly Stopwatch _clock = Stopwatch.StartNew();
    private FrameBuffer[] _staging = [];
    private readonly double[] _inFlightSince = [double.NaN, double.NaN, double.NaN];
    private int _generation;
    private int _width, _height;

    public FrameTransport Kind => FrameTransport.Shared;
    public int Generation { get { lock (_gate) return _generation; } }

    public bool TryAcquire(int width, int height, out FrameBuffer buffer)
    {
        buffer = null!;
        if (!hasClients()) return false;
        lock (_gate)
        {
            if (width != _width || height != _height || _staging.Length == 0)
            {
                _generation++;
                platform.Allocate(Planes, FrameHeader.Size + width * height * 4, _generation, width, height);
                _staging = [new(width, height, 0), new(width, height, 1), new(width, height, 2)];
                Array.Fill(_inFlightSince, double.NaN);
                _width = width; _height = height;
            }
            double now = _clock.Elapsed.TotalSeconds;
            for (int i = 0; i < Planes; i++)
            {
                bool free = double.IsNaN(_inFlightSince[i]) || now - _inFlightSince[i] > TimeoutSeconds;
                if (free && _staging[i].TryAcquire()) { buffer = _staging[i]; return true; }
            }
        }
        return false;
    }

    public void Publish(FrameBuffer buffer, FrameMeta meta)
    {
        int gen;
        lock (_gate)
        {
            new FrameHeader(meta.Sequence, buffer.Width, buffer.Height, buffer.Plane, meta.RenderMs,
                FrameHeader.NowUnixMs()).Write(buffer.Data);
            gen = _generation;
            if (buffer.Width == _width && buffer.Height == _height)
            {
                platform.Write(buffer.Plane, buffer.Data);
                _inFlightSince[buffer.Plane] = _clock.Elapsed.TotalSeconds;
            }
            buffer.Release();
        }
        _ = notify(new FrameReady(buffer.Plane, meta.Sequence, gen));
    }

    /// <summary>画面側が面を読み終えた。</summary>
    public void Done(int plane, int generation)
    {
        lock (_gate)
        {
            if (generation == _generation && plane >= 0 && plane < Planes) _inFlightSince[plane] = double.NaN;
        }
    }

    /// <summary>新しい画面 (再読み込みなど) に面を渡し直す。</summary>
    public void Repost()
    {
        lock (_gate)
        {
            if (_staging.Length == 0) return;
            Array.Fill(_inFlightSince, double.NaN);
            platform.Repost();
        }
    }
}
