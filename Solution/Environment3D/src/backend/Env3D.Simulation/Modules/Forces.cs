using Env3D.Core.Ids;
using Env3D.Core.Mathematics;

namespace Env3D.Simulation.Modules;

/// <summary>
/// 受け渡し型の力 (設計 01 §4 (b))。Step 中は Next に書き、Current (前ステップの結果) を読む。
/// ステップの終わりに Swap で面を切り替える。1 ステップ遅れの陽的連成 (近似として登録する)。
/// </summary>
public sealed class ForceAccumulator
{
    private Dictionary<EntityId, Vec3d> _current = [];
    private Dictionary<EntityId, Vec3d> _next = [];
    // 力積と角力積 (重心の周り、世界座標。S09-T03・T07: 流体が剛体に及ぼす)。受け取る側は自分のステップの刻みで割って一定の力・トルクにする
    // (力で渡すと、次のステップの刻みが違うときに運動量が合わない)
    private Dictionary<EntityId, (Vec3d J, Vec3d L)> _currentImpulse = [];
    private Dictionary<EntityId, (Vec3d J, Vec3d L)> _nextImpulse = [];
    // 熱 (J、そのステップの間に渡す量。S09-T05: 液体が剛体に渡す)
    private Dictionary<EntityId, double> _currentHeat = [];
    private Dictionary<EntityId, double> _nextHeat = [];
    // 変形体の頂点ごとの力積と熱 (S09-T10: 液体が変形体に及ぼす)。物体ごとに頂点 4 つずつ (Jx, Jy, Jz, 熱) の並び
    private Dictionary<EntityId, double[]> _currentNodes = [];
    private Dictionary<EntityId, double[]> _nextNodes = [];

    public Vec3d Current(EntityId id) => _current.TryGetValue(id, out var f) ? f : Vec3d.Zero;
    /// <summary>前のステップで書かれた力積 J (N s) と角力積 L (N m s)。</summary>
    public (Vec3d J, Vec3d L) CurrentImpulse(EntityId id) => _currentImpulse.TryGetValue(id, out var t) ? t : default;
    public bool HasCurrent => _current.Count > 0 || _currentImpulse.Count > 0;
    public double CurrentHeat(EntityId id) => _currentHeat.TryGetValue(id, out var q) ? q : 0;
    public bool HasCurrentHeat => _currentHeat.Count > 0;
    /// <summary>前のステップで書かれた変形体の頂点ごとの力積と熱 (頂点 i が [4i..4i+3] = Jx, Jy, Jz, 熱)。なければ null。</summary>
    public double[]? CurrentNodes(EntityId id) => _currentNodes.TryGetValue(id, out var a) ? a : null;
    public bool HasCurrentNodes => _currentNodes.Count > 0;

    /// <summary>次のステップの間に変形体の頂点へ渡す力積と熱 (頂点 4 つずつ。同じ物体へ何度書いても足し合わせる)。</summary>
    public void AddNextNodes(EntityId id, ReadOnlySpan<double> values)
    {
        if (!_nextNodes.TryGetValue(id, out var a)) { _nextNodes[id] = values.ToArray(); return; }
        if (a.Length != values.Length) throw new ArgumentException($"エンティティ {id}: 頂点の数が合いません");
        for (int i = 0; i < a.Length; i++) a[i] += values[i];
    }

    /// <summary>次のステップの間に物体へ渡す熱 (J。刻みの長さに依らず、その量をそのまま渡す)。</summary>
    public void AddNextHeat(EntityId id, double heat)
    {
        _nextHeat[id] = _nextHeat.TryGetValue(id, out var q) ? q + heat : heat;
    }

    public void AddNext(EntityId id, Vec3d force)
    {
        _next[id] = _next.TryGetValue(id, out var f) ? f + force : force;
    }

    /// <summary>次のステップの間に物体へ渡す力積と角力積 (刻みの長さに依らず、その量をそのまま渡す)。</summary>
    public void AddNextImpulse(EntityId id, Vec3d impulse, Vec3d angularImpulse = default)
    {
        _nextImpulse[id] = _nextImpulse.TryGetValue(id, out var t) ? (t.J + impulse, t.L + angularImpulse) : (impulse, angularImpulse);
    }

    public void Swap()
    {
        (_current, _next) = (_next, _current);
        _next.Clear();
        (_currentImpulse, _nextImpulse) = (_nextImpulse, _currentImpulse);
        _nextImpulse.Clear();
        (_currentHeat, _nextHeat) = (_nextHeat, _currentHeat);
        _nextHeat.Clear();
        (_currentNodes, _nextNodes) = (_nextNodes, _currentNodes);
        _nextNodes.Clear();
    }

    public void Clear() { _current.Clear(); _next.Clear(); _currentImpulse.Clear(); _nextImpulse.Clear(); _currentHeat.Clear(); _nextHeat.Clear(); _currentNodes.Clear(); _nextNodes.Clear(); }

    /// <summary>スナップショット用: 今ステップの面 (EntityId 順)。</summary>
    public IEnumerable<(EntityId Id, Vec3d Force)> ExportCurrent() => _current.OrderBy(p => p.Key).Select(p => (p.Key, p.Value));
    public IEnumerable<(EntityId Id, Vec3d J, Vec3d L)> ExportCurrentImpulse() => _currentImpulse.OrderBy(p => p.Key).Select(p => (p.Key, p.Value.J, p.Value.L));
    public IEnumerable<(EntityId Id, double Heat)> ExportCurrentHeat() => _currentHeat.OrderBy(p => p.Key).Select(p => (p.Key, p.Value));
    public IEnumerable<(EntityId Id, double[] Values)> ExportCurrentNodes() => _currentNodes.OrderBy(p => p.Key).Select(p => (p.Key, p.Value));

    public void ImportCurrent(IEnumerable<(EntityId Id, Vec3d Force)> items, IEnumerable<(EntityId Id, Vec3d J, Vec3d L)>? impulses = null,
        IEnumerable<(EntityId Id, double Heat)>? heats = null, IEnumerable<(EntityId Id, double[] Values)>? nodes = null)
    {
        _currentNodes.Clear();
        _nextNodes.Clear();
        if (nodes is not null) foreach (var (id, a) in nodes) _currentNodes[id] = (double[])a.Clone();
        _currentHeat.Clear();
        _nextHeat.Clear();
        if (heats is not null) foreach (var (id, q) in heats) _currentHeat[id] = q;
        _current.Clear();
        _next.Clear();
        _currentImpulse.Clear();
        _nextImpulse.Clear();
        foreach (var (id, f) in items) _current[id] = f;
        if (impulses is not null) foreach (var (id, j, l) in impulses) _currentImpulse[id] = (j, l);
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
