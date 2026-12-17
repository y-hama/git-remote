using System.Text.Json;
using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Geometry.Mesh;
using Env3D.Geometry.Shapes;
using Env3D.Protocol;
using Env3D.Simulation.Control;

namespace Env3D.Server;

/// <summary>
/// シーンの編集の窓口 (設計 03 §5)。編集用のシーンと履歴を持ち、確定のたびにシミュレーションへ渡す (時刻 0 の Ready に戻る)。
/// 編集は Ready / Paused のときのみ。スレッド安全 (受信は複数の接続から来る)。
/// </summary>
public sealed class SceneEditor
{
    private readonly SimulationHost _host;
    private readonly object _gate = new();
    private SceneDocument _scene;
    private IReadOnlyList<long> _created = [];

    public SceneEditor(SimulationHost host, SceneDocument? initial = null)
    {
        _host = host;
        _scene = (initial ?? host.CurrentScene ?? new SceneDocument()).Clone();
    }

    public EditHistory History { get; } = new();
    /// <summary>変更のたびに増える。</summary>
    public long Version { get; private set; }
    /// <summary>シーンファイルのあるフォルダ (メッシュの相対パスの基準)。</summary>
    public string? SceneDirectory { get; set; }
    /// <summary>開いている (最後に保存した) ファイル。新規なら null。</summary>
    public string? FilePath { get; private set; }
    public event Action<SceneEditor>? Changed;
    /// <summary>scene.state に載せるパスの表示形式 (scenes/ の中なら相対)。</summary>
    public Func<string, string>? DisplayPath { get; set; }

    /// <summary>編集中のシーンの複製。</summary>
    public SceneDocument Snapshot() { lock (_gate) return _scene.Clone(); }

    /// <summary>シーンを読み込む。履歴は消える。filePath はファイルから読んだとき。</summary>
    public void Load(SceneDocument scene, string? filePath = null)
    {
        lock (_gate)
        {
            _scene = scene.Clone();
            FilePath = filePath;
            SceneDirectory = filePath is null ? null : Path.GetDirectoryName(filePath);
            _pickCache = null;
            _host.Load(scene);
            History.Clear();
            _created = [];
            Version++;
        }
        Changed?.Invoke(this);
    }

    /// <summary>
    /// 物理の側ですでに読み込んだシーン (スナップショットの復元) を編集中のシーンにする。物理は読み直さない。履歴は消える。
    /// </summary>
    public void Adopt(SceneDocument scene)
    {
        lock (_gate)
        {
            _scene = scene.Clone();
            _pickCache = null;
            History.Clear();
            _created = [];
            Version++;
        }
        Changed?.Invoke(this);
    }

    /// <param name="created">この編集で作られたエンティティ (フロントが選択する)。</param>
    public void Apply(SceneEdit edit, IReadOnlyList<long>? created = null) => Mutate(s =>
    {
        History.Do(s, edit);
        return () => History.Undo(s);
    }, created: created);

    public bool Undo() => MutateIf(s => History.Undo(s), s => History.Redo(s));
    public bool Redo() => MutateIf(s => History.Redo(s), s => History.Undo(s));

    /// <summary>カメラの記録を変える (保存の直前に今の視点を残す。編集の履歴には入れない)。</summary>
    public void SetCamera(CameraDocument camera)
    {
        lock (_gate) _scene.Camera = camera;
    }

    /// <summary>保存して未保存の印を消す。</summary>
    public void Save(SceneFiles files, string fullPath)
    {
        lock (_gate)
        {
            files.Save(_scene, fullPath);
            FilePath = fullPath;
            SceneDirectory = Path.GetDirectoryName(fullPath);
            History.MarkSaved();
            Version++;
        }
        Changed?.Invoke(this);
    }

    private bool MutateIf(Func<SceneDocument, bool> act, Func<SceneDocument, bool> back)
    {
        bool done = false;
        Mutate(s =>
        {
            done = act(s);
            return () => back(s);
        }, onlyIf: () => done);
        return done;
    }

    private void Mutate(Func<SceneDocument, Action> act, Func<bool>? onlyIf = null, IReadOnlyList<long>? created = null)
    {
        lock (_gate)
        {
            if (_host.Status is not (Simulation.Control.SimStatus.Ready or Simulation.Control.SimStatus.Paused))
                throw new InvalidOperationException($"{_host.Status} 中は編集できません (一時停止してください)");
            var undo = act(_scene);
            if (onlyIf is not null && !onlyIf()) return;
            try { _host.CommitEdit(_scene); }
            catch { undo(); throw; }
            _created = created ?? [];
            Version++;
        }
        Changed?.Invoke(this);
    }

    private (long Version, List<ShapeInstance> Items)? _pickCache;

    /// <summary>
    /// 光線に最初に当たるエンティティ (倍精度、同じ距離なら ID の小さい方)。非表示のものと形状を作れないものは除く。
    /// 形状の一覧はシーンの版ごとに作り直す。
    /// </summary>
    public (EntityId Entity, Vec3d Point)? Pick(Ray ray)
    {
        List<ShapeInstance> items;
        lock (_gate)
        {
            if (_pickCache is not { } c || c.Version != Version)
            {
                var lib = new MeshLibrary(SceneDirectory ?? Environment.CurrentDirectory);
                var list = new List<ShapeInstance>();
                foreach (var e in _scene.Entities)
                {
                    var shape = e.GetComponent<ShapeComponent>(CommonComponents.Shape);
                    if (shape is null || !SceneGraph.IsVisible(_scene, e)) continue;
                    try { list.Add(new ShapeInstance(e.Id, ShapeFactory.Create(shape, lib), SceneGraph.WorldTransform(_scene, e))); }
                    catch (Exception ex) when (ex is ArgumentException or IOException or FormatException or InvalidDataException or InvalidOperationException) { }
                }
                _pickCache = c = (Version, list);
            }
            items = c.Items;
        }
        if (RayQuery.Closest(items, ray) is not { } hit) return null;
        return (hit.Instance.Entity, ray.Origin + ray.Direction * hit.Hit.T);
    }

    public SceneState State()
    {
        lock (_gate)
        {
            var json = JsonSerializer.SerializeToElement(_scene, SceneSerializer.Options);
            return new SceneState(json, Version, History.CanUndo, History.CanRedo, History.UndoLabel, History.RedoLabel, History.Dirty, _created,
                FilePath is null ? null : (DisplayPath?.Invoke(FilePath) ?? FilePath),
                FilePath is null ? null : Path.GetFileNameWithoutExtension(FilePath));
        }
    }

    // ---- プロトコルの操作から編集を作る ----

    public void ApplyRequest(SceneEditRequest req)
    {
        if (req.Ops.Count == 0) throw new ArgumentException("操作がありません");
        var created = new List<long>();
        List<SceneEdit> edits;
        lock (_gate)
        {
            long next = _scene.Entities.Count == 0 ? 1 : _scene.Entities.Max(e => e.Id.Value) + 1;
            edits = [];
            foreach (var op in req.Ops) edits.Add(FromOp(op, ref next, created));
        }
        Apply(edits.Count == 1 && req.Label is null ? edits[0] : new GroupEdit(edits, req.Label), created);
    }

    private SceneEdit FromOp(SceneEditOp op, ref long next, List<long> created)
    {
        var id = new EntityId(op.Entity);
        switch (op.Op)
        {
            case "add":
            {
                var e = op.Value is { } v ? v.Deserialize<EntityDocument>(SceneSerializer.Options) ?? new EntityDocument() : new EntityDocument();
                if (e.Id.Value == 0) e.Id = new EntityId(next++);
                if (op.Parent is { } p) e.Parent = new EntityId(p);
                if (op.Name is { } n) e.Name = n;
                created.Add(e.Id.Value);
                return new AddEntityEdit(e, op.Index);
            }
            case "duplicate":
            {
                // 子孫ごと複製し、新しい ID を振る。複製の根は元と同じ親の下、元の直後に置く
                var src = _scene.Find(id) ?? throw new SceneEditException($"エンティティ {id} がありません");
                var ids = SubtreeOf(id);
                var map = new Dictionary<EntityId, EntityId>();
                foreach (var x in ids) map[x] = new EntityId(next++);
                var adds = new List<SceneEdit>();
                int index = _scene.Entities.FindLastIndex(e => ids.Contains(e.Id)) + 1;
                foreach (var oid in ids)
                {
                    var copy = JsonSerializer.Deserialize<EntityDocument>(JsonSerializer.Serialize(_scene.Find(oid)!, SceneSerializer.Options), SceneSerializer.Options)!;
                    copy.Id = map[oid];
                    if (oid == id) copy.Name = src.Name + " (複製)";
                    else copy.Parent = map[copy.Parent!.Value];
                    created.Add(copy.Id.Value);
                    adds.Add(new AddEntityEdit(copy, index++));
                }
                created.RemoveAll(c => c != map[id].Value);   // 選択するのは根だけ
                return new GroupEdit(adds, $"複製: {src.Name}");
            }
            case "remove": return new RemoveEntityEdit(id);
            case "setTransform":
            {
                var cur = _scene.Find(id)?.Transform ?? Transform.Identity;
                var pos = op.Position is { Count: 3 } a ? new Vec3d(a[0], a[1], a[2]) : cur.Position;
                var rot = op.Rotation is { Count: 4 } r ? new Quatd(r[0], r[1], r[2], r[3]) : cur.Rotation;
                var scl = op.Scale is { Count: 3 } c ? new Vec3d(c[0], c[1], c[2]) : cur.Scale;
                return new SetTransformEdit(id, new Transform(pos, rot, scl));
            }
            case "setComponent":
                return new SetComponentEdit(id, op.Component ?? throw new ArgumentException("component がありません"), op.Value);
            case "reparent": return new ReparentEdit(id, op.Parent is { } pp ? new EntityId(pp) : null, op.KeepWorld);
            case "rename": return new RenameEdit(id, op.Name ?? "");
            case "setVisible": return new SetVisibleEdit(id, op.Visible ?? true);
            case "setSettings":
                return new SetSceneSettingsEdit(op.Value?.Deserialize<SceneSettings>(SceneSerializer.Options) ?? throw new ArgumentException("value がありません"));
            case "setRender":
                return new SetRenderSettingsEdit(op.Value?.Deserialize<RenderSettingsDocument>(SceneSerializer.Options) ?? throw new ArgumentException("value がありません"));
            default: throw new ArgumentException($"未対応の編集操作: {op.Op}");
        }
    }

    private List<EntityId> SubtreeOf(EntityId id)
    {
        var set = new HashSet<EntityId> { id };
        bool grew = true;
        while (grew)
        {
            grew = false;
            foreach (var e in _scene.Entities)
                if (e.Parent is { } p && set.Contains(p) && set.Add(e.Id)) grew = true;
        }
        return _scene.Entities.Where(e => set.Contains(e.Id)).Select(e => e.Id).ToList();
    }
}
