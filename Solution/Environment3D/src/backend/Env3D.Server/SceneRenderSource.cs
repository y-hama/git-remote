using Env3D.Core.Scene;
using Env3D.Geometry.Mesh;
using Env3D.Rendering;
using Env3D.Simulation.Control;

namespace Env3D.Server;

/// <summary>
/// シミュレーションの公開状態から描画用の状態を作る。形状はシーンが組み立てられた (Compiled) ときだけ作り直し、版を上げる。
/// S04 以降、物理モジュールが動かす物体の位置はモジュールの描画寄与で上書きする。
/// </summary>
public sealed class SceneRenderSource : IDisposable
{
    private readonly SimulationHost _host;
    private readonly Action<string>? _onError;
    private volatile Snapshot _current = new([], 0, RenderEnvironment.Default);
    private long _version;

    private sealed record Snapshot(IReadOnlyList<RenderPrimitive> Primitives, long Version, RenderEnvironment Environment);

    private readonly Func<string?>? _sceneDirectory;

    /// <param name="sceneDirectory">メッシュの相対パスの基準 (開いているシーンのフォルダ)。</param>
    public SceneRenderSource(SimulationHost host, Action<string>? onError = null, Func<string?>? sceneDirectory = null)
    {
        _host = host;
        _onError = onError;
        _sceneDirectory = sceneDirectory;
        host.Compiled += OnCompiled;
        if (host.CurrentScene is { } s) Rebuild(s);
    }

    private void OnCompiled(SimulationHost h)
    {
        if (h.CurrentScene is { } s) Rebuild(s, _sceneDirectory?.Invoke());
    }

    /// <summary>シーンから形状を作り直す (編集の反映にも使う)。</summary>
    public void Rebuild(SceneDocument scene, string? sceneDirectory = null)
    {
        var dir = sceneDirectory ?? Environment.CurrentDirectory;
        var lib = new MeshLibrary(dir);
        var prims = ScenePrimitives.Build(scene, lib, (id, msg) => _onError?.Invoke($"エンティティ {id} の形状を描けません: {msg}"));
        _current = new Snapshot(prims, Interlocked.Increment(ref _version), RenderEnvironment.Build(scene, dir));
    }

    public RenderView View()
    {
        var c = _current;
        return new RenderView(_host.Step.Value, _host.Time, c.Primitives, c.Version, c.Environment);
    }

    public void Dispose() => _host.Compiled -= OnCompiled;
}
