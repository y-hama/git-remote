using System.Runtime.InteropServices;
using Env3D.Server;
using Microsoft.Web.WebView2.Core;

namespace Env3D.App.Windows;

/// <summary>
/// WebView2 の共有メモリ (CoreWebView2SharedBuffer) による面の確保と書き込み (設計 02 §2)。
/// WebView2 の呼び出しは UI スレッドで行う。描画スレッドからの確保要求は UI スレッドに渡して完了を待つ
/// (終了処理中は待たずに戻る。終了時に描画スレッドと UI スレッドが互いを待たないようにするため)。
/// </summary>
internal sealed class WebView2SharedBuffers(CoreWebView2Environment env, Func<CoreWebView2?> core, SynchronizationContext ui) : ISharedBufferPlatform, IDisposable
{
    private CoreWebView2SharedBuffer[] _buffers = [];
    private int _generation, _width, _height;
    private volatile bool _disposed;

    public void Allocate(int planes, int bytesPerPlane, int generation, int width, int height)
    {
        using var done = new ManualResetEventSlim(false);
        Exception? error = null;
        ui.Post(_ =>
        {
            try
            {
                if (_disposed) return;
                foreach (var b in _buffers) b.Dispose();
                _buffers = new CoreWebView2SharedBuffer[planes];
                for (int i = 0; i < planes; i++) _buffers[i] = env.CreateSharedBuffer((ulong)bytesPerPlane);
                _generation = generation; _width = width; _height = height;
                PostAll();
            }
            catch (Exception ex) { error = ex; }
            finally { done.Set(); }
        }, null);
        while (!done.Wait(50))
        {
            if (_disposed) return;
        }
        if (error is not null) throw new InvalidOperationException("共有メモリを確保できません", error);
    }

    public void Repost() => ui.Post(_ => { if (!_disposed) PostAll(); }, null);

    /// <summary>UI スレッドで呼ぶ。各面を画面側に渡す。付加情報 (JSON) で面番号・世代・大きさを知らせる。</summary>
    private void PostAll()
    {
        var c = core();
        if (c is null) return;
        for (int i = 0; i < _buffers.Length; i++)
        {
            var json = $"{{\"plane\":{i},\"generation\":{_generation},\"width\":{_width},\"height\":{_height}}}";
            c.PostSharedBufferToScript(_buffers[i], CoreWebView2SharedBufferAccess.ReadOnly, json);
        }
    }

    public void Write(int plane, ReadOnlySpan<byte> data)
    {
        var bufs = _buffers;
        if (_disposed || plane >= bufs.Length) return;
        var b = bufs[plane];
        if ((ulong)data.Length > b.Size) throw new ArgumentException("面の大きさを超えています");
        unsafe
        {
            fixed (byte* src = data)
            {
                Buffer.MemoryCopy(src, (void*)b.Buffer, (long)b.Size, data.Length);
            }
        }
    }

    /// <summary>終了処理の最初に呼ぶ (描画スレッドの待ちを解く)。共有メモリの解放は UI スレッドで行う。</summary>
    public void BeginShutdown() => _disposed = true;

    public void Dispose()
    {
        _disposed = true;
        foreach (var b in _buffers) b.Dispose();
        _buffers = [];
    }
}
