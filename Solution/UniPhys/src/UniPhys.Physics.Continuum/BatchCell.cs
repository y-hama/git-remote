using System.Numerics;
using System.Runtime.CompilerServices;
using ILGPU;

namespace UniPhys.Physics.Continuum;

/// <summary>同時に動かす世界の、数と、データの置き場所。1つの世界の中の番号で表す。</summary>
public struct BatchLayout
{
    /// <summary>動く物の数。番号 Bodies は、空間に固定した相手を表す。</summary>
    public int Bodies;
    /// <summary>ぶつかるかを調べる、物の組の数。</summary>
    public int Pairs;
    /// <summary>触れる点、衝突のばね、力積の行の数の上限。</summary>
    public int Contacts, Springs, Rows;
    /// <summary>自由度（独立に動ける向き）の数と、1つの組と、1つの力積で動く組の、自由度の数の上限。</summary>
    public int Ways, Span, RowSpan;
    /// <summary>力積の行どうしの効き方を、行列で持つ時の、行の数の上限。</summary>
    public int Dense;
    /// <summary>速さの内訳を測る時だけ使う。1 は姿勢と質量の行列まで、2 は触れる点を探すまでで止め、状態を進めない。0 は普通に進める。</summary>
    public int Stage;
    /// <summary>1ステップを分けて実行する時の、今の回（0 から）と、回の数。1 なら分けない。</summary>
    public int Round, Rounds;
    /// <summary>次の回へ持ち越す値の置き場所。</summary>
    public int HeldAt, HeldWhole;

    // 変わらない性質（すべての世界で共有する）。
    public int BodyAt, PartAt, JointAt;
    public int BodyWhole, PartWhole, PairWhole, WayWhole;
    // 状態。
    public int MotionAt, DriveAt, SumAt, OldAt, KeptRateAt, OldBiasAt, OldMassAt, LoadAt, ImpactAt;
    public int WeakWhole, CountWhole, OldWhole;
    // 途中の計算に使う場所。
    public int SpeedAt, OffsetAt, TurnAt, WholeAt, CurveAt, ForceAt, KeptAt, NeededAt, RateAt, FirstRateAt, ShiftAt, BiasAt, DampAt, AxisAt, MassAt, SplitAt, ContactAt, SpringAt, RowAt, DrivenAt, PointAt, EdgeAt, PairAt, PushAt, NearAt;
    public int FlagWhole, ContactWhole, SpringWhole, RowWhole, DrivenWhole, PointWhole;
    public int StateSize, StateWholeSize, WorkSize, WorkWholeSize;
}

/// <summary>1つの物、関節、点などが使う場所の大きさ。</summary>
internal static class BatchSize
{
    /// <summary>物体1つの、変わらない性質の数。</summary>
    public const int Body = 16, Part = 15, Joint = 25;
    public const int BodyWhole = 12, PartWhole = 2, PairWhole = 7;
    /// <summary>位置、位置の端数、向き、運動量、角運動量。</summary>
    public const int Motion = 16;
    /// <summary>関節1つの、今の値、位相、前の力4つ、値の端数、玉の関節の相対的な向き。</summary>
    public const int Drive = 11;
    /// <summary>関節1つへの指示。モーターの種類、設定6つ、力の上限、ブレーキ。</summary>
    public const int Order = 9;
    public const int Contact = 21, Spring = 15, Driven = 9, Point = 10;
    public const int ContactWhole = 5, SpringWhole = 1, DrivenWhole = 4;
    /// <summary>1組の物体の間で、途中に持つ点の数の上限。</summary>
    public const int MostPoints = 96;
    /// <summary>稜線どうしの向きを調べる時に、片側で覚える線の数の上限。</summary>
    public const int MostEdges = 12;
    /// <summary>これより行が多い時は、連立方程式を解くより、1つずつ直す方が速い。</summary>
    public const int MostDense = 48;
}

/// <summary>データの読み書きの仕方。</summary>
public interface IBatchMemory
{
    /// <param name="pointer">view の先頭の番地。CPU だけで使う。</param>
    static abstract ref TItem At<TItem>(ArrayView<TItem> view, long pointer, long index) where TItem : unmanaged;
}

/// <summary>カーネルでの読み書き。</summary>
public readonly struct KernelMemory : IBatchMemory
{
    public static ref TItem At<TItem>(ArrayView<TItem> view, long pointer, long index) where TItem : unmanaged => ref view[index];
}

/// <summary>CPU で直接呼ぶ時の読み書き。ArrayView を通すと、番地の計算だけで数倍遅くなる。</summary>
public readonly struct DirectMemory : IBatchMemory
{
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static unsafe ref TItem At<TItem>(ArrayView<TItem> view, long pointer, long index) where TItem : unmanaged => ref ((TItem*)pointer)[index];
}

/// <summary>1つの世界の、同じ種類の値の並び。</summary>
internal readonly struct Strip<T, TMemory>(ArrayView<T> view, long pointer, long start, long stride) where T : unmanaged where TMemory : struct, IBatchMemory
{
    private readonly ArrayView<T> view = view;
    private readonly long pointer = pointer, start = start, stride = stride;

    public ref T this[int i]
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => ref TMemory.At(view, pointer, start + i * stride);
    }
}

/// <summary>1つの世界から見た、データの全体。</summary>
internal struct BatchCell<T, TMemory> where T : unmanaged, INumber<T> where TMemory : struct, IBatchMemory
{
    public ArrayView<T> Fixed, State, Orders, Work;
    public ArrayView<int> FixedWhole, StateWhole, WorkWhole;
    public BatchLayout At;
    /// <summary>GPU では、同じ項目を世界の順に並べる。CPU では、世界ごとにまとめる。</summary>
    public long FixedPointer, StatePointer, OrderPointer, WorkPointer, FixedWholePointer, StateWholePointer, WorkWholePointer;
    public long StateStart, StateWholeStart, OrderStart, WorkStart, WorkWholeStart, Stride;

    public static BatchCell<T, TMemory> Of(BatchData<T> data, int world) => new()
    {
        Fixed = data.Fixed, State = data.State, Orders = data.Orders, Work = data.Work, FixedWhole = data.FixedWhole, StateWhole = data.StateWhole, WorkWhole = data.WorkWhole, At = data.At,
        FixedPointer = data.FixedPointer, StatePointer = data.StatePointer, OrderPointer = data.OrderPointer, WorkPointer = data.WorkPointer,
        FixedWholePointer = data.FixedWholePointer, StateWholePointer = data.StateWholePointer, WorkWholePointer = data.WorkWholePointer,
        StateStart = data.Mixed != 0 ? world : (long)world * data.At.StateSize,
        StateWholeStart = data.Mixed != 0 ? world : (long)world * data.At.StateWholeSize,
        OrderStart = data.Mixed != 0 ? world : (long)world * data.At.Bodies * BatchSize.Order,
        WorkStart = data.Mixed != 0 ? world : (long)world * data.At.WorkSize,
        WorkWholeStart = data.Mixed != 0 ? world : (long)world * data.At.WorkWholeSize,
        Stride = data.Mixed != 0 ? data.Worlds : 1,
    };

    // S: 状態、W: 途中の値、F: 変わらない性質。後ろに I の付くものは整数。
    public readonly T S(int i) => TMemory.At(State, StatePointer, StateStart + i * Stride);
    public readonly void S(int i, T v) => TMemory.At(State, StatePointer, StateStart + i * Stride) = v;
    public readonly int SI(int i) => TMemory.At(StateWhole, StateWholePointer, StateWholeStart + i * Stride);
    public readonly void SI(int i, int v) => TMemory.At(StateWhole, StateWholePointer, StateWholeStart + i * Stride) = v;
    public readonly T W(int i) => TMemory.At(Work, WorkPointer, WorkStart + i * Stride);
    /// <summary>途中の値の並びを、手元の変数に取り出すためのもの。何度も読み書きする繰り返しで使う。</summary>
    public readonly Strip<T, TMemory> Numbers => new(Work, WorkPointer, WorkStart, Stride);
    public readonly void W(int i, T v) => TMemory.At(Work, WorkPointer, WorkStart + i * Stride) = v;
    public readonly int WI(int i) => TMemory.At(WorkWhole, WorkWholePointer, WorkWholeStart + i * Stride);
    public readonly void WI(int i, int v) => TMemory.At(WorkWhole, WorkWholePointer, WorkWholeStart + i * Stride) = v;
    /// <summary>物 b の関節への指示の i 番目。</summary>
    public readonly T O(int b, int i) => TMemory.At(Orders, OrderPointer, OrderStart + (b * BatchSize.Order + i) * Stride);
    public readonly T F(int i) => TMemory.At(Fixed, FixedPointer, i);
    public readonly int FI(int i) => TMemory.At(FixedWhole, FixedWholePointer, i);

    public readonly Vec3<T> SV(int i) => new(S(i), S(i + 1), S(i + 2));
    public readonly void SV(int i, Vec3<T> v)
    {
        S(i, v.X);
        S(i + 1, v.Y);
        S(i + 2, v.Z);
    }
    public readonly Quat<T> SQ(int i) => new(S(i), S(i + 1), S(i + 2), S(i + 3));
    public readonly void SQ(int i, Quat<T> q)
    {
        S(i, q.X);
        S(i + 1, q.Y);
        S(i + 2, q.Z);
        S(i + 3, q.W);
    }
    public readonly Vec3<T> WV(int i) => new(W(i), W(i + 1), W(i + 2));
    public readonly void WV(int i, Vec3<T> v)
    {
        W(i, v.X);
        W(i + 1, v.Y);
        W(i + 2, v.Z);
    }
    public readonly Quat<T> WQ(int i) => new(W(i), W(i + 1), W(i + 2), W(i + 3));
    public readonly void WQ(int i, Quat<T> q)
    {
        W(i, q.X);
        W(i + 1, q.Y);
        W(i + 2, q.Z);
        W(i + 3, q.W);
    }
    public readonly Vec3<T> FV(int i) => new(F(i), F(i + 1), F(i + 2));
    public readonly Quat<T> FQ(int i) => new(F(i), F(i + 1), F(i + 2), F(i + 3));
}

/// <summary>カーネルに渡す、すべての世界のデータ。</summary>
public struct BatchData<T> where T : unmanaged, INumber<T>
{
    public ArrayView<T> Fixed, State, Orders, Work;
    public ArrayView<int> FixedWhole, StateWhole, WorkWhole;
    public BatchLayout At;
    public int Worlds;
    /// <summary>1 なら、同じ項目を世界の順に並べる。</summary>
    public int Mixed;
    /// <summary>それぞれの先頭の番地。CPU だけで使う。</summary>
    public long FixedPointer, StatePointer, OrderPointer, WorkPointer, FixedWholePointer, StateWholePointer, WorkWholePointer;
}
