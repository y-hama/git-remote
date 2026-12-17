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
        host.Published += OnPublished;
        if (host.CurrentScene is { } s) Rebuild(s);
    }

    private sealed record Poses(long Step, Dictionary<Core.Ids.EntityId, (Core.Mathematics.Vec3d P, Core.Mathematics.Quatd Q)> Map);
    private volatile Poses? _poses;
    private volatile Snapshot? _moved;

    /// <summary>物理モジュールが動かす物体の姿勢を写し取る (ホストのロック内で呼ばれる)。</summary>
    private void OnPublished(SimulationHost h)
    {
        if (h.State is not { } st) return;
        Dictionary<Core.Ids.EntityId, (Core.Mathematics.Vec3d, Core.Mathematics.Quatd)>? map = null;
        foreach (var m in st.Modules.Values)
        {
            if (m is not Simulation.Modules.IPoseState ps) continue;
            map ??= [];
            ps.ReadPoses((id, p, q) => map[id] = (p, q));
        }
        _poses = map is null ? null : new Poses(st.Step.Value, map);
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
        var poses = _poses;
        if (poses is null || poses.Map.Count == 0) return new RenderView(_host.Step.Value, _host.Time, c.Primitives, c.Version, c.Environment);
        // 動いた物体の姿勢で上書きした一覧 (同じ姿勢なら作り直さない)
        var moved = _moved;
        if (moved is null || moved.Environment != c.Environment || _movedFrom != (c.Version, poses))
        {
            var list = new List<RenderPrimitive>(c.Primitives.Count);
            foreach (var pr in c.Primitives)
            {
                if (poses.Map.TryGetValue(pr.Entity, out var pose))
                    list.Add(pr with { World = new Core.Mathematics.Transform(pose.P, pose.Q, pr.World.Scale) });
                else list.Add(pr);
            }
            moved = new Snapshot(list, Interlocked.Increment(ref _version), c.Environment);
            _moved = moved;
            _movedFrom = (c.Version, poses);
        }
        return new RenderView(_host.Step.Value, _host.Time, moved.Primitives, moved.Version, moved.Environment);
    }

    private (long, Poses?) _movedFrom;

    public void Dispose()
    {
        _host.Compiled -= OnCompiled;
        _host.Published -= OnPublished;
    }
}
