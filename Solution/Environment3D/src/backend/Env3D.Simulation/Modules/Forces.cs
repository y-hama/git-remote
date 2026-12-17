using Env3D.Core.Ids;
using Env3D.Core.Mathematics;

namespace Env3D.Simulation.Modules;

/// <summary>
/// 問い合わせ型の力の合計 (設計 01 §4 (a))。提供元は ModuleId の辞書順に足す (決定的)。
/// </summary>
public sealed class ForceRegistry
{
    private readonly List<IForceProvider> _providers = [];
    private readonly ForceQuery _query = new();

    public void Register(IForceProvider p)
    {
        _providers.Add(p);
        _providers.Sort((a, b) => a.Id.CompareTo(b.Id));
    }

    public IReadOnlyList<IForceProvider> Providers => _providers;

    public Vec3d Evaluate(EntityId target, Vec3d position, Vec3d velocity, double time, double mass)
    {
        _query.Target = target; _query.Position = position; _query.Velocity = velocity;
        _query.Time = time; _query.Mass = mass; _query.Force = Vec3d.Zero;
        foreach (var p in _providers) p.AddForces(_query);
        return _query.Force;
    }
}

/// <summary>
/// 受け渡し型の力 (設計 01 §4 (b))。Step 中は Next に書き、Current (前ステップの結果) を読む。
/// ステップの終わりに Swap で面を切り替える。1 ステップ遅れの陽的連成 (近似として登録する)。
/// </summary>
public sealed class ForceAccumulator
{
    private Dictionary<EntityId, Vec3d> _current = [];
    private Dictionary<EntityId, Vec3d> _next = [];

    public Vec3d Current(EntityId id) => _current.TryGetValue(id, out var f) ? f : Vec3d.Zero;

    public void AddNext(EntityId id, Vec3d force)
    {
        _next[id] = _next.TryGetValue(id, out var f) ? f + force : force;
    }

    public void Swap()
    {
        (_current, _next) = (_next, _current);
        _next.Clear();
    }

    public void Clear() { _current.Clear(); _next.Clear(); }

    /// <summary>スナップショット用: 今ステップの面 (EntityId 順)。</summary>
    public IEnumerable<(EntityId Id, Vec3d Force)> ExportCurrent() => _current.OrderBy(p => p.Key).Select(p => (p.Key, p.Value));

    public void ImportCurrent(IEnumerable<(EntityId Id, Vec3d Force)> items)
    {
        _current.Clear();
        _next.Clear();
        foreach (var (id, f) in items) _current[id] = f;
    }
}

/// <summary>積分の担当表 (設計 01 §4)。各エンティティはちょうど 1 つのモジュールが担当する。</summary>
public sealed class IntegrationOwnership
{
    private readonly Dictionary<EntityId, ModuleId> _owner = [];

    public void Assign(EntityId e, ModuleId m)
    {
        if (_owner.TryGetValue(e, out var cur) && cur != m)
            throw new InvalidOperationException($"エンティティ {e} はすでに {cur} が担当しています。引き渡しは Transfer を使います");
        _owner[e] = m;
    }

    /// <summary>担当の引き渡し (状態の変換は呼び出し側が行う)。</summary>
    public void Transfer(EntityId e, ModuleId from, ModuleId to)
    {
        if (!_owner.TryGetValue(e, out var cur) || cur != from)
            throw new InvalidOperationException($"エンティティ {e} の担当は {from} ではありません");
        _owner[e] = to;
    }

    public void Release(EntityId e) => _owner.Remove(e);
    public ModuleId? OwnerOf(EntityId e) => _owner.TryGetValue(e, out var m) ? m : null;
    public void Clear() => _owner.Clear();

    /// <summary>
    /// 各モジュールが積分しているエンティティの一覧と照合する。担当 0 個・2 個以上・表との不一致を返す。
    /// </summary>
    public IReadOnlyList<string> Verify(IEnumerable<(ModuleId Module, IEnumerable<EntityId> Integrated)> integrated)
    {
        var errors = new List<string>();
        var seen = new Dictionary<EntityId, ModuleId>();
        foreach (var (m, list) in integrated)
        {
            foreach (var e in list)
            {
                if (seen.TryGetValue(e, out var other))
                    errors.Add($"エンティティ {e} を {other} と {m} の両方が積分しています");
                else seen[e] = m;
            }
        }
        foreach (var (e, m) in _owner)
        {
            if (!seen.TryGetValue(e, out var actual)) errors.Add($"エンティティ {e} を積分するモジュールがありません (担当: {m})");
            else if (actual != m) errors.Add($"エンティティ {e} の担当は {m} ですが {actual} が積分しています");
        }
        foreach (var (e, m) in seen)
            if (!_owner.ContainsKey(e)) errors.Add($"エンティティ {e} は担当表にありませんが {m} が積分しています");
        return errors;
    }
}

/// <summary>担当表の検査で使う: このモジュールが積分しているエンティティを返す。</summary>
public interface IIntegratingState
{
    IEnumerable<EntityId> IntegratedEntities { get; }
}
