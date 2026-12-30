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
    /// <summary>触れた所で出た熱を覚えておく数の上限（覚えない時は 0）と、その値（熱と位置）と、番号（数の後に、2つの物体の組）の場所。</summary>
    public int HeatMost, HeatAt, HeatWhole;
    /// <summary>自由度（独立に動ける向き）の数と、1つの組と、1つの力積で動く組の、自由度の数の上限。</summary>
    public int Ways, Span, RowSpan;
    /// <summary>力積の行どうしの効き方を、行列で持つ時の、行の数の上限。</summary>
    public int Dense;
    /// <summary>まとめて解く行が、全体のどの行か（整数の作業場所）。物ごとの、力の伝わる組の印（整数の作業場所）。</summary>
    public int RowMapAt, IslandAt;
    /// <summary>速さの内訳を測る時だけ使う。1 は姿勢と質量の行列まで、2 は触れる点を探すまでで止め、状態を進めない。0 は普通に進める。</summary>
    public int Stage;
    /// <summary>帯電した物体があるか。無い世界では、電気の力の計算をしない。</summary>
    public int Charged;
    /// <summary>指示の力（<see cref="BatchSize.Push"/> から）があるか。ある時は Charged も立てる。</summary>
    public int Pushed;
    /// <summary>式の水があるか。ある時は Charged も立て、水の力を外からの力に加える。</summary>
    public int Water;
    public int WaterAt, WetAt, SampleAt, CarriedAt;
    /// <summary>周りの媒質の <see cref="MediumKind"/>。真空（0）でなければ Charged も立て、媒質の力を外からの力に加える。</summary>
    public int Air;
    public int AirAt, AirPartAt, PanelAt;
    /// <summary>媒質の中の、1つだけでできた薄い板の数。あれば、刻みを短くする。</summary>
    public int Plates;
    /// <summary>物ごとの、媒質の力と重心のまわりのモーメント。系の外との出入りを数える。</summary>
    public int BlownAt;
    /// <summary>物体の数。</summary>
    public int Parts;
    /// <summary>部品の組ごとの摩擦係数の表。滑る時の表の後ろに、静止している時の表を続ける。</summary>
    public int FrictionAt;
    /// <summary>1ステップを分けて実行する時の、今の回（0 から）と、回の数。1 なら分けない。</summary>
    public int Round, Rounds;
    /// <summary>次の回へ持ち越す値の置き場所。</summary>
    public int HeldAt, HeldWhole;

    // 変わらない性質（すべての世界で共有する）。
    public int BodyAt, PartAt, JointAt;
    public int BodyWhole, PartWhole, PairWhole, WayWhole;
    /// <summary>条件で現れる・動くきまりの数と、置き場所（性質、整数の性質、状態）。</summary>
    public int Rules, RuleAt, RuleWhole, RuleStateAt;
    // 状態。
    public int ScaleAt;
    public int MotionAt, DriveAt, SumAt, OldAt, KeptRateAt, OldBiasAt, OldMassAt, LoadAt, ImpactAt;
    public int WeakWhole, CountWhole, OldWhole;
    /// <summary>固定した物から受けた力積を、物ごとに積み上げるか（画面の「確かめ」が読む）。置き場所は物ごとに、押す向き、摩擦、滑りの速さ×押す向き。</summary>
    public int Tally, TallyAt;
    // 途中の計算に使う場所。
    public int SpeedAt, OffsetAt, TurnAt, WholeAt, CurveAt, ForceAt, KeptAt, NeededAt, RateAt, FirstRateAt, ShiftAt, BiasAt, DampAt, AxisAt, MassAt, SplitAt, ContactAt, SpringAt, RowAt, DrivenAt, PointAt, EdgeAt, PairAt, PushAt, NearAt, OutsideAt;
    public int FlagWhole, ContactWhole, SpringWhole, RowWhole, DrivenWhole, PointWhole;
    public int StateSize, StateWholeSize, WorkSize, WorkWholeSize;
}

/// <summary>1つの物、関節、点などが使う場所の大きさ。</summary>
internal static class BatchSize
{
    /// <summary>物体1つの、変わらない性質の数。</summary>
    public const int Body = 16, Part = 16, Joint = 25;
    /// <summary>物1つの、世界ごとに変える性質の数: 質量の倍率、摩擦の倍率、加える乾いた摩擦のトルク、無負荷の速さ（0 なら関節の値）。</summary>
    public const int Scale = 4;
    public const int BodyWhole = 12, PartWhole = 2, PairWhole = 7;
    /// <summary>水の直方体の角2つと密度。物体ごとの、点の先頭、数、付加質量。点ごとの、位置と面積の向き。</summary>
    public const int Water = 7, Wet = 11, Sample = 6, Carried = 7;
    /// <summary>媒質の値と、流体を計算している直方体。物体ごとの、体積の中心、体積、表面積、小片の先頭と数、質量。</summary>
    public const int Air = 14, AirPart = 8;
    /// <summary>きまり1つの、性質、整数の性質、状態の数。</summary>
    public const int Rule = 19, RuleWhole = 12, RuleState = 25;
    /// <summary>位置、位置の端数、向き、運動量、角運動量。</summary>
    public const int Motion = 16;
    /// <summary>関節1つの、今の値、位相、前の力4つ、値の端数、玉の関節の相対的な向き。</summary>
    public const int Drive = 11;
    /// <summary>
    /// 物1つへの指示。根の側の関節のモーターの種類、設定6つ、力の上限、ブレーキ（ここまで Push 個）と、外から加える力
    /// （重心に働く力と、重心のまわりのモーメント。世界の向きの3つずつ）。
    /// </summary>
    public const int Order = 15, Push = 9;
    public const int Contact = 24, Spring = 15, Driven = 9, Point = 10;
    /// <summary>次の刻みへ持ち越す、触れた点1つの値: 位置3、支える力積、摩擦の力積3、柔らかい時の支える力積と摩擦の力積3。</summary>
    public const int Old = 11;
    public const int ContactWhole = 5, SpringWhole = 1, DrivenWhole = 4;
    /// <summary>1組の物体の間で、途中に持つ点の数の上限。</summary>
    public const int MostPoints = 96;
    /// <summary>稜線どうしの向きを調べる時に、片側で覚える線の数の上限。</summary>
    public const int MostEdges = 12;
    /// <summary>これより行が少なければ、初めから連立方程式にまとめて解く。多ければ、1つずつ直す方が速いので、先に直し、解き残しがある時だけまとめて解く。</summary>
    public const int DirectFirst = 48;
    /// <summary>まとめて解ける行の数の上限（力の伝わる組ごと）。1つの世界の行列は行の2乗の大きさになる。</summary>
    public const int MostDense = 192;
    /// <summary>
    /// 解けたとみなす、残った速さの誤り ÷ 力積が作る速さの変化。単精度の丸め（2^-23）の 64 倍。
    /// 画面（倍精度）と学習（単精度）で同じになるよう、精度によらない値にする。
    /// </summary>
    public const double Exact = 64.0 / (1 << 23);
}

/// <summary>データの読み書きの仕方。</summary>
public interface IBatchMemory
{
    /// <param name="pointer">view の先頭の番地。CPU だけで使う。</param>
    static abstract ref TItem At<TItem>(ArrayView<TItem> view, long pointer, long index) where TItem : unmanaged;

    // 力積の行の計算は、ほとんどの時間を占めるので、CPU では番地をたどる形にする。足す順番は同じで、結果は変わらない。

    /// <summary>sum に、a と b から stride おきに並ぶ n 個の積を順に足す。</summary>
    static abstract T Dot<T>(ArrayView<T> view, long pointer, long a, long b, long stride, int n, T sum) where T : unmanaged, INumber<T>;
    /// <summary>to の n 個に、from の n 個の scale 倍を足す。</summary>
    static abstract void Add<T>(ArrayView<T> view, long pointer, long to, long from, long stride, int n, T scale) where T : unmanaged, INumber<T>;
}

/// <summary>カーネルでの読み書き。</summary>
public readonly struct KernelMemory : IBatchMemory
{
    public static ref TItem At<TItem>(ArrayView<TItem> view, long pointer, long index) where TItem : unmanaged => ref view[index];

    public static T Dot<T>(ArrayView<T> view, long pointer, long a, long b, long stride, int n, T sum) where T : unmanaged, INumber<T>
    {
        for (var i = 0; i < n; i++)
            sum += view[a + i * stride] * view[b + i * stride];
        return sum;
    }

    public static void Add<T>(ArrayView<T> view, long pointer, long to, long from, long stride, int n, T scale) where T : unmanaged, INumber<T>
    {
        for (var i = 0; i < n; i++)
            view[to + i * stride] = view[to + i * stride] + view[from + i * stride] * scale;
    }
}

/// <summary>CPU で直接呼ぶ時の読み書き。ArrayView を通すと、番地の計算だけで数倍遅くなる。</summary>
public readonly struct DirectMemory : IBatchMemory
{
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static unsafe ref TItem At<TItem>(ArrayView<TItem> view, long pointer, long index) where TItem : unmanaged => ref ((TItem*)pointer)[index];

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static unsafe T Dot<T>(ArrayView<T> view, long pointer, long a, long b, long stride, int n, T sum) where T : unmanaged, INumber<T>
    {
        T* x = (T*)pointer + a, y = (T*)pointer + b;
        for (var end = x + n * stride; x < end; x += stride, y += stride)
            sum += *x * *y;
        return sum;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static unsafe void Add<T>(ArrayView<T> view, long pointer, long to, long from, long stride, int n, T scale) where T : unmanaged, INumber<T>
    {
        T* x = (T*)pointer + to, y = (T*)pointer + from;
        for (var end = x + n * stride; x < end; x += stride, y += stride)
            *x += *y * scale;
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
    public readonly void W(int i, T v) => TMemory.At(Work, WorkPointer, WorkStart + i * Stride) = v;
    /// <summary>sum に、途中の値の a と b から並ぶ n 個の積を順に足す。</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly T WDot(int a, int b, int n, T sum) => TMemory.Dot(Work, WorkPointer, WorkStart + a * Stride, WorkStart + b * Stride, Stride, n, sum);
    /// <summary>途中の値の to からの n 個に、from からの n 個の scale 倍を足す。</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly void WAdd(int to, int from, int n, T scale) => TMemory.Add(Work, WorkPointer, WorkStart + to * Stride, WorkStart + from * Stride, Stride, n, scale);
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
