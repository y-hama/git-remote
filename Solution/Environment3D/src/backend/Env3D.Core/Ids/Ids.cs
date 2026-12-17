namespace Env3D.Core.Ids;

/// <summary>エンティティの ID。シーン内で一意、再利用しない。決定的計算の乱数の種にも使う。</summary>
public readonly record struct EntityId(long Value) : IComparable<EntityId>
{
    public int CompareTo(EntityId other) => Value.CompareTo(other.Value);
    public override string ToString() => Value.ToString(System.Globalization.CultureInfo.InvariantCulture);
}

/// <summary>物理モジュールの識別子 (例: "classical")。</summary>
public readonly record struct ModuleId(string Value) : IComparable<ModuleId>
{
    public int CompareTo(ModuleId other) => string.CompareOrdinal(Value, other.Value);
    public override string ToString() => Value;
}

/// <summary>物理の時間の正本となるステップ番号。</summary>
public readonly record struct StepIndex(long Value) : IComparable<StepIndex>
{
    public static readonly StepIndex Zero = new(0);
    public StepIndex Next => new(Value + 1);
    public int CompareTo(StepIndex other) => Value.CompareTo(other.Value);
    public static bool operator <(StepIndex a, StepIndex b) => a.Value < b.Value;
    public static bool operator >(StepIndex a, StepIndex b) => a.Value > b.Value;
    public static bool operator <=(StepIndex a, StepIndex b) => a.Value <= b.Value;
    public static bool operator >=(StepIndex a, StepIndex b) => a.Value >= b.Value;
    public override string ToString() => Value.ToString(System.Globalization.CultureInfo.InvariantCulture);
}

/// <summary>EntityId を単調増加で発行する。</summary>
public sealed class EntityIdAllocator(long next = 1)
{
    private long _next = next;
    public long Peek => _next;
    public EntityId Allocate() => new(_next++);
    public void Observe(EntityId used) { if (used.Value >= _next) _next = used.Value + 1; }
}
