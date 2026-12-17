using System.Text.Json;
using Env3D.Core.Ids;
using Env3D.Core.Mathematics;

namespace Env3D.Core.Scene;

/// <summary>編集が適用できない (存在しない ID、循環する親子付けなど)。シーンは変更されない。</summary>
public sealed class SceneEditException(string message) : Exception(message);

/// <summary>
/// シーンに対する可逆な操作 (設計 03 §5)。Apply は検証してから書き換え、Revert のために元の値を覚える。
/// 同じ操作を Revert → Apply し直してもよい (やり直し)。Apply に失敗したときシーンは変わらない。
/// </summary>
public abstract class SceneEdit
{
    /// <summary>履歴に表示する名前。</summary>
    public abstract string Label { get; }
    public abstract void Apply(SceneDocument scene);
    public abstract void Revert(SceneDocument scene);

    protected static EntityDocument Get(SceneDocument scene, EntityId id) =>
        scene.Find(id) ?? throw new SceneEditException($"エンティティ {id} がありません");

    /// <summary>id と、その子孫すべて (シーン内の順)。</summary>
    protected static List<EntityId> Subtree(SceneDocument scene, EntityId id)
    {
        var set = new HashSet<EntityId> { id };
        bool grew = true;
        while (grew)
        {
            grew = false;
            foreach (var e in scene.Entities)
                if (e.Parent is { } p && set.Contains(p) && set.Add(e.Id)) grew = true;
        }
        return scene.Entities.Where(e => set.Contains(e.Id)).Select(e => e.Id).ToList();
    }

    protected static EntityDocument Copy(EntityDocument e) => JsonSerializer.Deserialize<EntityDocument>(
        JsonSerializer.Serialize(e, SceneSerializer.Options), SceneSerializer.Options)!;
}

/// <summary>エンティティを追加する (Index を省くと末尾)。ID は空いているものを呼び出し側が決める。</summary>
public sealed class AddEntityEdit(EntityDocument entity, int? index = null) : SceneEdit
{
    public EntityDocument Entity { get; } = entity;
    public override string Label => $"追加: {Entity.Name}";

    public override void Apply(SceneDocument scene)
    {
        if (scene.Find(Entity.Id) is not null) throw new SceneEditException($"エンティティ {Entity.Id} は既にあります");
        if (Entity.Parent is { } p && scene.Find(p) is null) throw new SceneEditException($"親 {p} がありません");
        int i = Math.Clamp(index ?? scene.Entities.Count, 0, scene.Entities.Count);
        scene.Entities.Insert(i, Copy(Entity));
    }

    public override void Revert(SceneDocument scene) => scene.Entities.RemoveAll(e => e.Id == Entity.Id);
}

/// <summary>エンティティを子孫ごと削除する。</summary>
public sealed class RemoveEntityEdit(EntityId id) : SceneEdit
{
    private List<(int Index, EntityDocument Entity)> _removed = [];
    public EntityId Id { get; } = id;
    public override string Label => $"削除: {Id}";

    public override void Apply(SceneDocument scene)
    {
        Get(scene, Id);
        var ids = Subtree(scene, Id).ToHashSet();
        _removed = scene.Entities.Select((e, i) => (i, e)).Where(x => ids.Contains(x.e.Id)).Select(x => (x.i, x.e)).ToList();
        scene.Entities.RemoveAll(e => ids.Contains(e.Id));
    }

    public override void Revert(SceneDocument scene)
    {
        foreach (var (i, e) in _removed) scene.Entities.Insert(Math.Min(i, scene.Entities.Count), e);   // 昇順に戻せば元の位置
    }
}

public sealed class SetTransformEdit(EntityId id, Transform value) : SceneEdit
{
    private Transform _old;
    public EntityId Id { get; } = id;
    public Transform Value { get; } = value;
    public override string Label => $"配置: {Id}";

    public override void Apply(SceneDocument scene)
    {
        var e = Get(scene, Id);
        var (pp, sc, q) = (Value.Position, Value.Scale, Value.Rotation);
        bool ok = double.IsFinite(pp.X + pp.Y + pp.Z) && double.IsFinite(sc.X + sc.Y + sc.Z) && sc.X != 0 && sc.Y != 0 && sc.Z != 0
            && double.IsFinite(q.Norm) && q.Norm > 0;
        if (!ok) throw new SceneEditException("配置に不正な値 (NaN・無限・零の拡大・零の回転) があります");
        _old = e.Transform;
        e.Transform = Value with { Rotation = Value.Rotation.Normalized() };
    }

    public override void Revert(SceneDocument scene) => Get(scene, Id).Transform = _old;
}

/// <summary>コンポーネントを設定する。Value が null なら取り除く。</summary>
public sealed class SetComponentEdit(EntityId id, string name, JsonElement? value) : SceneEdit
{
    private JsonElement? _old;
    public EntityId Id { get; } = id;
    public string Name { get; } = name;
    public JsonElement? Value { get; } = value?.Clone();
    public override string Label => Value is null ? $"コンポーネント削除: {Name}" : $"コンポーネント: {Name}";

    public override void Apply(SceneDocument scene)
    {
        var e = Get(scene, Id);
        _old = e.Components.TryGetValue(Name, out var o) ? o : null;
        Put(e, Value);
    }

    public override void Revert(SceneDocument scene) => Put(Get(scene, Id), _old);

    private void Put(EntityDocument e, JsonElement? v)
    {
        if (v is { } x) e.Components[Name] = x;
        else e.Components.Remove(Name);
    }
}

/// <summary>描画の設定 (空・露出・格子など) を丸ごと置き換える。</summary>
public sealed class SetRenderSettingsEdit(RenderSettingsDocument value) : SceneEdit
{
    private RenderSettingsDocument? _old;
    public RenderSettingsDocument Value { get; } = value;
    public override string Label => "描画の設定";

    public override void Apply(SceneDocument scene)
    {
        if (!double.IsFinite(Value.ExposureEv))
            throw new SceneEditException("描画の設定の値が正しくありません");
        _old = scene.Render;
        scene.Render = Clone(Value);
    }

    public override void Revert(SceneDocument scene) => scene.Render = _old ?? new RenderSettingsDocument();

    private static RenderSettingsDocument Clone(RenderSettingsDocument r) => JsonSerializer.Deserialize<RenderSettingsDocument>(
        JsonSerializer.Serialize(r, SceneSerializer.Options), SceneSerializer.Options)!;
}

/// <summary>シーン設定 (時間刻み・重力・経路など、設計 06 §1.1, §2) を変える。</summary>
public sealed class SetSceneSettingsEdit(SceneSettings value) : SceneEdit
{
    private SceneSettings? _old;
    public SceneSettings Value { get; } = value;
    public override string Label => "シーンの設定";

    public static readonly string[] Routes = ["auto", "contact", "conservative"];

    public override void Apply(SceneDocument scene)
    {
        var v = Value;
        if (!(v.BaseDt > 0 && double.IsFinite(v.BaseDt)) || !double.IsFinite(v.Gravity.X) || !double.IsFinite(v.Gravity.Y) || !double.IsFinite(v.Gravity.Z)
            || !(v.GravitationalConstant > 0 && double.IsFinite(v.GravitationalConstant)) || !(v.UniformGravityRadius > 0 && double.IsFinite(v.UniformGravityRadius))
            || !Routes.Contains(v.IntegrationRoute))
            throw new SceneEditException("シーンの設定の値が正しくありません");
        _old = scene.Settings;
        scene.Settings = JsonSerializer.Deserialize<SceneSettings>(JsonSerializer.Serialize(v, SceneSerializer.Options), SceneSerializer.Options)!;
    }

    public override void Revert(SceneDocument scene) => scene.Settings = _old ?? new SceneSettings();
}

/// <summary>親を変える (null で最上位)。KeepWorld なら世界での配置を保つよう局所の配置を直す。</summary>
public sealed class ReparentEdit(EntityId id, EntityId? parent, bool keepWorld = true) : SceneEdit
{
    private EntityId? _oldParent;
    private Transform _oldTransform;
    public EntityId Id { get; } = id;
    public EntityId? Parent { get; } = parent;
    public override string Label => $"親子付け: {Id}";

    public override void Apply(SceneDocument scene)
    {
        var e = Get(scene, Id);
        if (Parent is { } p)
        {
            Get(scene, p);
            if (Subtree(scene, Id).Contains(p)) throw new SceneEditException("自分や子孫を親にはできません");
        }
        _oldParent = e.Parent;
        _oldTransform = e.Transform;
        if (keepWorld)
        {
            var world = SceneGraph.WorldTransform(scene, e);
            var parentWorld = Parent is { } pp ? SceneGraph.WorldTransform(scene, scene.Find(pp)!) : Transform.Identity;
            e.Transform = SceneGraph.Relative(parentWorld, world);
        }
        e.Parent = Parent;
    }

    public override void Revert(SceneDocument scene)
    {
        var e = Get(scene, Id);
        e.Parent = _oldParent;
        e.Transform = _oldTransform;
    }
}

public sealed class RenameEdit(EntityId id, string name) : SceneEdit
{
    private string _old = "";
    public EntityId Id { get; } = id;
    public string Name { get; } = name;
    public override string Label => $"名前: {Name}";

    public override void Apply(SceneDocument scene)
    {
        var e = Get(scene, Id);
        _old = e.Name;
        e.Name = Name;
    }

    public override void Revert(SceneDocument scene) => Get(scene, Id).Name = _old;
}

public sealed class SetVisibleEdit(EntityId id, bool visible) : SceneEdit
{
    private bool _old;
    public EntityId Id { get; } = id;
    public bool Visible { get; } = visible;
    public override string Label => Visible ? $"表示: {Id}" : $"非表示: {Id}";

    public override void Apply(SceneDocument scene)
    {
        var e = Get(scene, Id);
        _old = e.Visible;
        e.Visible = Visible;
    }

    public override void Revert(SceneDocument scene) => Get(scene, Id).Visible = _old;
}

/// <summary>複数の編集を 1 つにまとめる。途中で失敗したら適用済みのものを戻して例外を投げる (全部か無しか)。</summary>
public sealed class GroupEdit(IReadOnlyList<SceneEdit> edits, string? label = null) : SceneEdit
{
    public IReadOnlyList<SceneEdit> Edits { get; } = edits;
    public override string Label => label ?? (Edits.Count == 1 ? Edits[0].Label : $"{Edits.Count} 件の編集");

    public override void Apply(SceneDocument scene)
    {
        for (int i = 0; i < Edits.Count; i++)
        {
            try { Edits[i].Apply(scene); }
            catch
            {
                for (int j = i - 1; j >= 0; j--) Edits[j].Revert(scene);
                throw;
            }
        }
    }

    public override void Revert(SceneDocument scene)
    {
        for (int i = Edits.Count - 1; i >= 0; i--) Edits[i].Revert(scene);
    }
}

/// <summary>
/// 元に戻す/やり直しの履歴 (設計 03 §5、上限 1,000 件)。新しい編集を行うとやり直しの列は捨てる。
/// SavedMarker と比べて未保存の変更があるか (Dirty) を判定する。
/// </summary>
public sealed class EditHistory(int capacity = 1000)
{
    private readonly LinkedList<SceneEdit> _undo = new();
    private readonly Stack<SceneEdit> _redo = new();
    private long _position;      // 適用済みの編集の数 (先頭から数えた累計。容量で捨てても減らさない)
    private long _savedPosition;

    public int Capacity { get; } = capacity;
    public bool CanUndo => _undo.Count > 0;
    public bool CanRedo => _redo.Count > 0;
    public string? UndoLabel => _undo.Last?.Value.Label;
    public string? RedoLabel => _redo.TryPeek(out var e) ? e.Label : null;
    public int UndoCount => _undo.Count;
    public bool Dirty => _position != _savedPosition;

    /// <summary>適用して履歴に積む。失敗したら履歴は変わらない。</summary>
    public void Do(SceneDocument scene, SceneEdit edit)
    {
        edit.Apply(scene);
        _undo.AddLast(edit);
        _redo.Clear();
        if (_savedPosition > _position) _savedPosition = -1;   // 保存時点はやり直し側にあったので二度と戻れない
        _position++;
        if (_undo.Count > Capacity) _undo.RemoveFirst();
    }

    public bool Undo(SceneDocument scene)
    {
        if (_undo.Last is not { } node) return false;
        node.Value.Revert(scene);
        _undo.RemoveLast();
        _redo.Push(node.Value);
        _position--;
        return true;
    }

    public bool Redo(SceneDocument scene)
    {
        if (!_redo.TryPeek(out var e)) return false;
        e.Apply(scene);
        _redo.Pop();
        _undo.AddLast(e);
        _position++;
        return true;
    }

    public void MarkSaved() => _savedPosition = _position;

    public void Clear()
    {
        _undo.Clear();
        _redo.Clear();
        _position = _savedPosition = 0;
    }
}
