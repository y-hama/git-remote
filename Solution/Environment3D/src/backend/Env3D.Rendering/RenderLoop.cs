using System.Diagnostics;

namespace Env3D.Rendering;

/// <summary>
/// 描画ループ (設計 02 §6)。最新の RenderView を取得 → Render → 各転送路へ Publish を、目標 60fps で繰り返す。
/// カメラ・解像度・物理の状態のどれも変わっていなければ再描画しない (省電力)。
/// </summary>
public sealed class RenderLoop : IDisposable
{
    private readonly IRenderer _renderer;
    private readonly Func<RenderView> _view;
    private readonly List<IFrameSink> _sinks = [];
    private readonly object _gate = new();
    /// <summary>描画器を使っている間だけ持つ (Suspend が描画の終わりを待つため)。</summary>
    private readonly object _renderLock = new();
    private volatile bool _suspended;
    private Thread? _thread;
    private volatile bool _stop;
    private CameraState _camera = CameraState.Default;
    private int _width = 640, _height = 360;
    private long _version = 1, _renderedVersion;
    private long _lastStep = -1;
    private long _lastSceneVersion = -1;
    private long _sequence;
    private readonly Stopwatch _fpsClock = Stopwatch.StartNew();
    private int _framesInWindow;
    private double _windowStart;

    public RenderLoop(IRenderer renderer, Func<RenderView> view)
    {
        _renderer = renderer;
        _view = view;
    }

    public double TargetFps { get; set; } = 60;
    /// <summary>直近 1 秒ほどの実描画 FPS。</summary>
    public double Fps { get; private set; }
    public float LastRenderMs { get; private set; }
    /// <summary>描画したフレームで、描くもの (RenderView) を用意するのにかかった時間 (ms、S13-T01)。</summary>
    public float LastViewMs { get; private set; }
    public long FramesRendered => Interlocked.Read(ref _sequence);
    public (int Width, int Height) Resolution { get { lock (_gate) return (_width, _height); } }
    public CameraState Camera { get { lock (_gate) return _camera; } }

    /// <summary>今の描画用の状態 (高解像度出力で同じものを描く)。</summary>
    public RenderView CurrentView() => _view();

    public void AddSink(IFrameSink sink)
    {
        lock (_gate) { _sinks.Add(sink); _version++; }
    }

    public void RemoveSink(IFrameSink sink)
    {
        lock (_gate) _sinks.Remove(sink);
    }

    public void SetCamera(CameraState camera)
    {
        lock (_gate) { _camera = camera; _version++; }
    }

    public void SetResolution(int width, int height)
    {
        if (width <= 0 || height <= 0) throw new ArgumentOutOfRangeException(nameof(width));
        lock (_gate) { _width = width; _height = height; _version++; }
    }

    /// <summary>次の機会に必ず描く (新しい接続が来たときなど)。</summary>
    public void Invalidate()
    {
        lock (_gate) _version++;
    }

    /// <summary>
    /// 描画を止める (高解像度出力が同じ GPU を使う間)。今の描画が終わるのを待ってから戻る。Dispose で再開し、次の機会に描く。
    /// </summary>
    public IDisposable Suspend()
    {
        _suspended = true;
        lock (_renderLock) { }
        return new Resume(this);
    }

    private sealed class Resume(RenderLoop loop) : IDisposable
    {
        private int _done;
        public void Dispose()
        {
            if (Interlocked.Exchange(ref _done, 1) != 0) return;
            loop._suspended = false;
            loop.Invalidate();
        }
    }

    /// <summary>1 回分の処理。描いたら true。スレッドを使わないテスト用にも公開する。</summary>
    public bool Tick()
    {
        if (_suspended) return false;
        lock (_renderLock)
        {
            if (_suspended) return false;
            return TickLocked();
        }
    }

    private bool TickLocked()
    {
        CameraState cam; int w, h; long ver; IFrameSink[] sinks;
        lock (_gate) { cam = _camera; w = _width; h = _height; ver = _version; sinks = [.. _sinks]; }
        long v0 = Stopwatch.GetTimestamp();
        var view = _view();
        double viewMs = Stopwatch.GetElapsedTime(v0).TotalMilliseconds;
        bool more = _renderer is IProgressiveRenderer pr && pr.WantsMoreFrames;
        if (sinks.Length == 0 || (!more && ver == _renderedVersion && view.Step == _lastStep && view.SceneVersion == _lastSceneVersion)) return false;

        FrameBuffer? first = null;
        var acquired = new List<(IFrameSink Sink, FrameBuffer Buf)>();
        foreach (var s in sinks)
        {
            if (s.TryAcquire(w, h, out var buf)) acquired.Add((s, buf));
        }
        if (acquired.Count == 0) return false;   // すべて送信待ち: このフレームは捨てる
        var sw = Stopwatch.StartNew();
        var req = new RenderRequest(cam, w, h);
        foreach (var (_, buf) in acquired)
        {
            if (first is null) { _renderer.Render(req, view, buf); first = buf; }
            else first.Pixels.CopyTo(buf.Pixels);
        }
        LastRenderMs = (float)sw.Elapsed.TotalMilliseconds;
        LastViewMs = (float)viewMs;
        long seq = Interlocked.Increment(ref _sequence);
        foreach (var (s, buf) in acquired) s.Publish(buf, new FrameMeta(seq, LastRenderMs, view.Step));
        _renderedVersion = ver;
        _lastStep = view.Step;
        _lastSceneVersion = view.SceneVersion;
        CountFps();
        return true;
    }

    private void CountFps()
    {
        _framesInWindow++;
        double now = _fpsClock.Elapsed.TotalSeconds;
        if (now - _windowStart >= 1.0)
        {
            Fps = _framesInWindow / (now - _windowStart);
            _framesInWindow = 0;
            _windowStart = now;
        }
    }

    public void Start()
    {
        if (_thread is not null) return;
        _stop = false;
        _thread = new Thread(Run) { IsBackground = true, Name = "Env3D.Render" };
        _thread.Start();
    }

    public void Stop()
    {
        _stop = true;
        _thread?.Join();
        _thread = null;
    }

    private void Run()
    {
        var clock = Stopwatch.StartNew();
        while (!_stop)
        {
            double start = clock.Elapsed.TotalSeconds;
            bool drew = Tick();
            if (!drew && _fpsClock.Elapsed.TotalSeconds - _windowStart >= 1.0) { Fps = 0; _windowStart = _fpsClock.Elapsed.TotalSeconds; _framesInWindow = 0; }
            double sleep = 1.0 / TargetFps - (clock.Elapsed.TotalSeconds - start);
            if (sleep > 0) Thread.Sleep(TimeSpan.FromSeconds(sleep));
        }
    }

    public void Dispose()
    {
        Stop();
        _renderer.Dispose();
    }
}
