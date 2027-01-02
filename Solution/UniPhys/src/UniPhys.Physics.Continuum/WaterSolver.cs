using System.Numerics;
using UniPhys.Compute;
using ILGPU;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>1つの格子が持つ量。水の密度と格子の体積を1とする。</summary>
public struct WaterState<T> where T : unmanaged, INumber<T>
{
    /// <summary>格子の中の水の質量。満ちていれば 1、水が無ければ 0。</summary>
    public T Mass;
    public Vec3<T> Momentum;
    /// <summary>質量 × 基準からの温度の差 [K]。</summary>
    public T Heat;
}

/// <summary>格子の中の水の速度と、水面の位置（意味は GprCell と同じ）。</summary>
public struct WaterCell<T> where T : unmanaged, INumber<T>
{
    /// <summary>水の質量、塞がれていない体積、そのうち水が占める割合。</summary>
    public T Mass, Room, Fill;
    public Vec3<T> Velocity;
    /// <summary>水面の外向きの法線。成分の絶対値の和を1とする。水面でない格子では 0。</summary>
    public Vec3<T> Facing;
    public T Cut;
    /// <summary>基準からの温度の差 [K]。</summary>
    public T Warmth;
    /// <summary>粘性率の、決めた温度での値に対する比。</summary>
    public T Thickness;
    /// <summary>水の中の変形する物が占めていて、水が無くても圧力を求める格子なら 1。</summary>
    public T Soaked;
}

/// <summary>格子のうち、固体に塞がれていない部分。</summary>
public struct WaterGap<T> where T : unmanaged, INumber<T>
{
    /// <summary>塞がれていない体積。わずかしか無い格子は、塞がれているとみなして 0 にする。</summary>
    public T Volume;
    /// <summary>x、y、z に垂直な下側と上側の面のうち、塞がれていない面積。</summary>
    public Vec3<T> Lower, Upper;
    /// <summary>格子の中心から固体の表面までの距離。固体の中では負。</summary>
    public T Distance;
    /// <summary>最も近い固体の番号。</summary>
    public int Body;
    /// <summary>格子の中の固体の表面の面積 × 水から固体へ向かう単位法線。</summary>
    public Vec3<T> Side;
    /// <summary>動く固体と、もう1つの固体が格子の中にある時の、最も近い固体ではない方の番号と、Side のうちその固体の分。</summary>
    public int Other;
    public Vec3<T> Rest;
    /// <summary>もう1つの固体だけがある時の、塞がれていない体積から、向かい合う面の塞がれていない面積の平均を引いた値。</summary>
    public Vec3<T> RestHead;
}

/// <summary>固体の位置と動き。回転行列は、物体の座標からワールドの座標へ移す。</summary>
public struct WaterMotion<T> where T : unmanaged, INumber<T>
{
    public Vec3<T> Center, Velocity, Angular;
    public Mat3<T> Rotation;
    /// <summary>質量の逆数。動かない固体では 0。</summary>
    public T Lightness;
    /// <summary>慣性モーメントの逆行列（ワールドの向き）。</summary>
    public Mat3<T> Softness;
    /// <summary>距離の表の、最初の点の位置（物体の座標）と間隔。</summary>
    public Vec3<T> Corner;
    public T Spacing;
    public int X, Y, Z, Start;
    /// <summary>位置や有無が変わりうる固体なら 1。形を毎回調べ直す。</summary>
    public int Moves;
    /// <summary>水に押されて動く固体なら 1。ほかの固体と触れ合う所に、水の入るすき間を残す。</summary>
    public int Free;
}

/// <summary>固体が水から受ける力積と、中心のまわりの角力積。または、それによる速度と角速度の変化。</summary>
public struct WaterPush<T> where T : unmanaged, INumber<T>
{
    public Vec3<T> Linear, Angular;
}

/// <summary>固体の配置。カーネルにまとめて渡す。</summary>
public struct WaterSolids<T> where T : unmanaged, INumber<T>
{
    public int Count;
    public ArrayView<WaterGap<T>> Gaps, Still;
    public ArrayView<WaterMotion<T>> Motions;
    /// <summary>距離の表。固体ごとに並べる。</summary>
    public ArrayView<T> Distances;
    /// <summary>Gaps が使えれば 1。</summary>
    public int Shaped;
    /// <summary>水の中で変形する物があれば 1。</summary>
    public int Soft;
    /// <summary>変形する物が占める割合。格子と、x、y、z の下側の面。</summary>
    public ArrayView<T> Cover;
    public ArrayView<Vec3<T>> FaceCover;
    /// <summary>下側の面を通る、変形する物の体積の流れと、圧力の差が物を動かすことによる結び付き。</summary>
    public ArrayView<Vec3<T>> Flux, Drag;
    /// <summary>変形する物が占めていて、圧力を求める格子なら 1。</summary>
    public ArrayView<int> Soak;
    /// <summary>水の外の所に気体の圧力があれば 1。乾いた格子の p に、その圧力を入れてある。</summary>
    public int Aired;
}

/// <summary>圧力の連立方程式の係数。</summary>
public struct WaterLinks<T> where T : unmanaged, INumber<T>
{
    /// <summary>格子と、x、y、z の下側の隣との結び付き。</summary>
    public ArrayView<Vec3<T>> Lower;
    /// <summary>対角の係数。圧力を求めない格子では 0。</summary>
    public ArrayView<T> Diagonal;
}

/// <summary>圧力の連立方程式を解く途中の値。</summary>
public struct WaterSearch<T> where T : unmanaged, INumber<T>
{
    /// <summary>解、残り、対角で割った残り、その像、探す向き、その像。</summary>
    public ArrayView<T> Solution, Residual, Shaped, Image, Direction, Sweep;
}

public struct WaterRules<T> where T : unmanaged, INumber<T>
{
    public int X, Y, Z;
    public FluidEdge EdgeX, EdgeY, EdgeZ;
    public T Viscosity;
    public Vec3<T> Acceleration;
    /// <summary>温度のむらが広がる速さと、1 K 温まった時に軽くなる割合。</summary>
    public T Diffusivity, Expansion;
    /// <summary>領域の底と天井の温度（基準からの差）。温度を決めない時は、熱を通さない。</summary>
    public T Floor, Ceiling;
    public int HasFloor, HasCeiling;
    /// <summary>水面から逃げる熱。空気への伝わりやすさ [W/(m²·K)]、放射率 × ステファン–ボルツマン定数、周りの温度（基準からの差）、基準の温度 [K]。</summary>
    public T Transfer, Glow, Outside, Reference;
    /// <summary>格子の真ん中から面までの熱の通りにくさ [m²·K/W] と、熱の流れ [W/m²] から単位時間の温度の変化への換算。</summary>
    public T Depth, Exchange;
    /// <summary>1 K 冷えた時に粘性率の対数が増える量と、粘性率を決めた温度（基準からの差）。</summary>
    public T Stiffening, Thin;

    /// <summary>
    /// 温度で変わる性質の表。等間隔の温度ごとに、密度の基準からの変化の割合、粘性率の倍率、熱伝導率の倍率を並べる。
    /// <see cref="Curved"/> は、どの列を使うか（1: 密度、2: 粘性率、4: 熱伝導率）。
    /// </summary>
    public ArrayView<T> Curve;
    public T CurveStart, CurvePerStep;
    public int CurveCount, Curved;

    /// <summary>表の column 列を、温度（基準からの差）で読む。表の外は端の値。</summary>
    public readonly T Table<TReal>(T warmth, int column) where TReal : struct, IReal<T>
    {
        var at = T.Min(TReal.From(CurveCount - 1), T.Max(T.Zero, (warmth - CurveStart) * CurvePerStep));
        var i = IntrinsicMath.Min(TReal.ToInt(at), CurveCount - 2);
        var low = Curve[i * 3 + column];
        return low + (Curve[(i + 1) * 3 + column] - low) * (at - TReal.From(i));
    }

    public readonly T Thickness<TReal>(T warmth) where TReal : struct, IReal<T> =>
        Stiffening != T.Zero ? TReal.Exp(T.Min(TReal.From(23), T.Max(TReal.From(-23), (Thin - warmth) * Stiffening)))
        : (Curved & 2) != 0 ? Table<TReal>(warmth, 1) : T.One;

    public readonly T Conducting<TReal>(T warmth) where TReal : struct, IReal<T> => (Curved & 4) != 0 ? Table<TReal>(warmth, 2) : T.One;

    public readonly int Index(int x, int y, int z) => (z * Y + y) * X + x;
    public readonly int Size(int axis) => axis == 0 ? X : axis == 1 ? Y : Z;
    public readonly FluidEdge Edge(int axis) => axis == 0 ? EdgeX : axis == 1 ? EdgeY : EdgeZ;
    /// <summary>1格子だけで反対側とつながり、何も変化しない方向か。</summary>
    public readonly bool IsFlat(int axis) => Size(axis) == 1 && Edge(axis) == FluidEdge.Periodic;
}

/// <summary>
/// 音速→∞の極限の GPR 流体（縮まない流体）と、真空に面した自由表面を解く。
/// </summary>
/// <remarks>
/// 質量と運動量は、GprSolver と同じく格子の中の平面で表した水面に従って、1方向ずつ動かす。
/// 圧力は状態方程式からではなく、「水が縮まない」という条件から求める。音の速さに時間刻みを縛られないため、流れの速さで刻みが決まる。
/// </remarks>
public sealed partial class WaterSolver<T, TReal> : IFluidSolver where T : unmanaged, INumber<T> where TReal : struct, IReal<T>
{
    /// <summary>
    /// 1ステップに水が進む距離の上限。格子の幅を1とし、3方向の速さの和で測る（方向ごとに分けて運ぶ方法は、和が 0.5 未満なら、
    /// 格子の水が満杯を超えない）。最も速い1方向だけで測ると、斜めの流れで和が3倍になり、水が詰まる。
    /// </summary>
    private const double Courant = 0.45;
    private const int MostIterations = 1000;
    private const double Margin = 0.1;
    /// <summary>固体の力積1つが持つ数の個数（力積と角力積の3成分ずつ）。</summary>
    private const int Parts6 = 6;
    private readonly Reduction<T> reduction;
    /// <summary>
    /// 1ステップに粘性が伝わる広さの上限。格子の面積を1とする。陰的に解くので 1/6 を超えてもよいが、変化の途中の精度のために抑える。
    /// 中点法（<see cref="Viscous"/>）では、固体が動かない流れは 4 でも理論との差が格子の粗さの分にとどまる。
    /// 動く固体があると、固体と水の結び付きの誤差が増える（沈む球で、20 格子は 6.5% から 7.5%、32 格子は 3.1% から 3.4%）ので、1 にする。
    /// </summary>
    private const double MostDiffusion = 4, MostDiffusionWithBodies = 1;
    /// <summary>冷えて粘る所で、1ステップに粘性が伝わる広さの上限。これより粘る所は、この粘りとみなす。連立方程式を単精度で解けるようにするため。</summary>
    public const double Thickest = 1000;
    private readonly int blockSize, blocks;
    /// <summary>区画ごとの合計を作らないカーネルで、1つのスレッドが受け持つ格子の数。GPU では 1 にして、隣のスレッドが隣の格子を読むようにする（メモリの読み出しがまとまる）。</summary>
    private readonly int each;
    /// <summary>計算する区画（<see cref="blockSize"/> 個の続いた格子）の数。水の近くの区画だけを計算する（<see cref="Activate"/>）。</summary>
    private int active;
    private readonly FluidGrid grid;
    private readonly ContinuumUnits units;
    private readonly double tolerance, viscosity, diffusivity, acceleration, longest;
    private readonly WaterHeat? heat;
    /// <summary>温度の基準 [K]。始めの水の平均。</summary>
    private readonly double reference;
    private readonly WaterRules<T> rules;
    private readonly MemoryBuffer1D<WaterCell<T>, Stride1D.Dense> cells;
    private readonly MemoryBuffer1D<Vec3<T>, Stride1D.Dense> faces, velocity;
    /// <summary>格子の水の加速度（重力、圧力、粘性の和）。水の無い格子には、近くの水の値を入れる。</summary>
    private readonly MemoryBuffer1D<Vec3<T>, Stride1D.Dense> change, nearby;
    /// <summary>粘性の連立方程式を解くための、残り、探す向き、その像と、先に加えておく圧力と重力の分。</summary>
    private readonly MemoryBuffer1D<Vec3<T>, Stride1D.Dense> lag, heading, drag, lead;
    private readonly MemoryBuffer1D<WaterState<T>, Stride1D.Dense> start;
    private readonly MemoryBuffer1D<T, Stride1D.Dense> pressure, residual, shaped, direction, sweep, image, sums, pair;
    private readonly Action<Index1D, WaterSpan, WaterRules<T>, WaterSolids<T>, ArrayView<WaterState<T>>, ArrayView<WaterCell<T>>> shape, refresh;
    private readonly Action<Index1D, WaterSpan, WaterRules<T>, ArrayView<WaterCell<T>>, ArrayView<WaterState<T>>> begin;
    private readonly Action<Index1D, WaterSpan, WaterRules<T>, WaterSolids<T>, int, int, T, ArrayView<WaterCell<T>>, ArrayView<Vec3<T>>, ArrayView<WaterState<T>>, ArrayView<WaterState<T>>, ArrayView<WaterState<T>>> advect;
    private readonly Action<Index1D, WaterSpan, int, ArrayView<WaterCell<T>>, ArrayView<WaterState<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>> lift;
    private readonly Action<Index1D, WaterSpan, WaterRules<T>, WaterSolids<T>, T, int, ArrayView<WaterCell<T>>, ArrayView<WaterPush<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<T>, ArrayView<WaterPush<T>>, ArrayView<T>> rub;
    private readonly Action<Index1D, WaterSpan, T, T, ArrayView<T>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<T>> ease;
    private readonly Action<Index1D, WaterSpan, T, ArrayView<T>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>> steer;
    private readonly Action<Index1D, WaterSpan, T, ArrayView<WaterCell<T>>, ArrayView<T>> rescale;
    private readonly Action<Index1D, WaterSpan, WaterRules<T>, WaterSolids<T>, T, ArrayView<WaterCell<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>> predict;
    private readonly Action<Index1D, WaterSpan, WaterRules<T>, WaterSolids<T>, WaterLinks<T>, T, T, T, ArrayView<WaterCell<T>>, ArrayView<Vec3<T>>, ArrayView<WaterPush<T>>, ArrayView<T>, ArrayView<T>> prepare;
    private readonly Action<Index1D, WaterSpan, WaterRules<T>, WaterSolids<T>, WaterLinks<T>, ArrayView<WaterPush<T>>, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>> apply;
    private readonly Action<Index1D, WaterSpan, WaterLinks<T>, T, T, WaterSearch<T>, ArrayView<T>> descend;
    private readonly Action<Index1D, WaterSpan, WaterRules<T>, WaterSolids<T>, ArrayView<WaterCell<T>>, WaterLinks<T>> weave;
    private readonly Action<Index1D, WaterSpan, WaterRules<T>, WaterSolids<T>, T, ArrayView<WaterCell<T>>, ArrayView<T>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<WaterState<T>>> correct;
    private readonly Action<Index1D, WaterSpan, WaterRules<T>, ArrayView<WaterCell<T>>, ArrayView<Vec3<T>>, ArrayView<T>> fastest;
    private readonly Action<Index1D, WaterSpan, WaterRules<T>, WaterSolids<T>, ArrayView<WaterCell<T>>, ArrayView<T>, ArrayView<WaterPush<T>>> press;
    private readonly Action<Index1D, WaterSpan, WaterRules<T>, WaterSolids<T>, T, ArrayView<WaterCell<T>>, ArrayView<WaterPush<T>>> buoy;
    private readonly Action<Index1D, int, int, int, int, WaterSolids<T>, ArrayView<T>, ArrayView<WaterPush<T>>> reply;
    private readonly Action<Index1D, WaterSpan, WaterRules<T>, WaterSolids<T>, int> carve;
    private readonly Action<Index1D, WaterSpan, WaterRules<T>, WaterSolids<T>> seal;
    private readonly Action<Index1D, WaterSpan, WaterRules<T>, WaterSolids<T>, ArrayView<WaterState<T>>, ArrayView<WaterState<T>>> evict;
    private readonly IReadOnlyList<WaterBody> bodies;
    private readonly IWaterBodies? others;
    /// <summary>固体の、ステップの中間の速度と角速度（無次元）。</summary>
    private readonly Twist[] motion;
    /// <summary>今の時刻より後の分として、まだ固体に渡していない力積。こうすると、固体の速度がいつも今の時刻の値になる。</summary>
    private readonly Twist[] pending;
    private readonly WaterMotion<T>[] motionValues;
    /// <summary>固体ごとの、前に見た姿勢と、同じ姿勢が続いた回数。</summary>
    private readonly (Vector3D Position, QuaternionD Orientation)[] posed;
    private readonly int[] calm;
    private readonly MemoryBuffer1D<WaterMotion<T>, Stride1D.Dense> motions;
    /// <summary>今の、塞がれていない部分と、動かない固体だけで求めたもの。</summary>
    private readonly MemoryBuffer1D<WaterGap<T>, Stride1D.Dense> gaps, still;
    private readonly MemoryBuffer1D<Vec3<T>, Stride1D.Dense> grips;
    private readonly MemoryBuffer1D<T, Stride1D.Dense> weights;
    private readonly WaterLinks<T> links;
    private readonly Multigrid<T, TReal> multigrid;
    private readonly MemoryBuffer1D<T, Stride1D.Dense> distances;
    private readonly MemoryBuffer1D<WaterPush<T>, Stride1D.Dense> pushes, replies;
    /// <summary>replies がすべて 0 のままか。</summary>
    private bool isUnanswered;
    private WaterSolids<T> solids;
    private readonly Action<Index1D, WaterSpan, int, ArrayView<WaterCell<T>>, ArrayView<T>, ArrayView<T>> gather;
    private readonly Action<Index1D, WaterSpan, T, ArrayView<Vec3<T>>, ArrayView<WaterState<T>>> lean;
    /// <summary>直前のステップの、圧力で直した後の状態。今の時刻の速度を求めるのに使う。</summary>
    private readonly MemoryBuffer1D<WaterState<T>, Stride1D.Dense> previous;
    private readonly Action<Index1D, WaterSpan, WaterRules<T>, T, ArrayView<WaterState<T>>, ArrayView<WaterCell<T>>, ArrayView<Vec3<T>>> note;
    private readonly Action<Index1D, WaterSpan, WaterRules<T>, ArrayView<WaterState<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>> spread;
    private readonly Action<Index1D, WaterSpan, T, ArrayView<WaterCell<T>>, ArrayView<T>> shift;
    private readonly Action<Index1D, WaterSpan, WaterRules<T>, WaterSolids<T>, T, ArrayView<WaterCell<T>>, ArrayView<T>, ArrayView<WaterState<T>>>? conduct;
    /// <summary>外から加わる熱（質量 × 温度の変化）。</summary>
    private readonly MemoryBuffer1D<T, Stride1D.Dense> given;
    /// <summary>温度で変わる性質の表（<see cref="WaterRules{T}.Curve"/>）。</summary>
    private readonly MemoryBuffer1D<T, Stride1D.Dense> curveTable;
    private readonly double[] waiting;
    private bool isGiven;
    /// <summary>領域が水で満ちていて、水面が無いか。</summary>
    private readonly bool isFull;
    private MemoryBuffer1D<WaterState<T>, Stride1D.Dense> state, next;
    private double lastStep;
    /// <summary>今、水か固体が最も速く動く速さ（無次元）。</summary>
    private double fast;
    /// <summary>速度の時刻と、その直前の変化のうち、今の時刻までの分の割合。</summary>
    private double velocityTime, share;

    /// <param name="fill">時刻0に、格子の体積のうち水が占める割合。引数は格子の中心。格子を分けて調べるので、複数の流れから同時に呼ばれる。</param>
    /// <param name="velocity">時刻0の速度。</param>
    /// <param name="longest">1ステップの長さの上限（秒）。呼び出し側が決まった間隔で RunUntil を呼ぶなら、その間隔にすると、速度を先に進め過ぎない。</param>
    /// <param name="heat">温度も計算するなら、熱の性質と始めの温度。</param>
    /// <param name="tolerance">縮まない条件を満たすまで繰り返す時の、許す誤差。1ステップで生じる体積の変化の割合で表す。</param>
    public WaterSolver(Accelerator accelerator, FluidGrid grid, FluidMaterial material, Func<Vector3D, double> fill, Func<Vector3D, Vector3D> velocity, Vector3D acceleration = default, IWaterBodies? immersed = null, double tolerance = 1e-5, double longest = double.PositiveInfinity, WaterHeat? heat = null, IMatter? soft = null, Vector3D softOrigin = default)
        : this(accelerator, grid, material, fill, velocity, acceleration, immersed, tolerance, longest, heat, soft, softOrigin, null, default) { }

    /// <param name="carried">領域を広げる前のソルバ。ある時は、fill と velocity を使わず、状態を shift 格子だけずらして引き継ぐ。</param>
    private WaterSolver(Accelerator accelerator, FluidGrid grid, FluidMaterial material, Func<Vector3D, double> fill, Func<Vector3D, Vector3D> velocity, Vector3D acceleration, IWaterBodies? immersed, double tolerance, double longest, WaterHeat? heat, IMatter? soft, Vector3D softOrigin, WaterSolver<T, TReal>? carried, (int X, int Y, int Z) offset)
    {
        given0 = (material, acceleration, fill, velocity);
        (this.soft, this.softOrigin) = (soft, softOrigin);
        pressKey = carried?.pressKey ?? new();
        this.heat = heat;
        (this.grid, this.longest) = (grid, longest);
        others = immersed;
        bodies = immersed?.Bodies ?? [];
        motion = new Twist[bodies.Count];
        pending = new Twist[bodies.Count];
        this.tolerance = tolerance;
        tension = material.SurfaceTension;
        this.accelerator = accelerator;
        // 固体ごとの力は、区画の数 × 固体の数だけ持つ。
        // CPU では、水の近くだけを選べるように区画を小さくする。
        blockSize = accelerator.AcceleratorType == AcceleratorType.CPU ? Active : BlockSize.For(accelerator, grid.Cells, bodies.Count);
        blocks = (grid.Cells + blockSize - 1) / blockSize;
        each = accelerator.AcceleratorType == AcceleratorType.CPU ? blockSize : 1;
        Ready();
        // 格子ごとに形の内外を何点も調べるので、GPU の細かさでは時間がかかる。格子は互いに独立なので、分けて調べる。
        var initial = new (double Fill, Vector3D Velocity)[grid.Cells];
        if (carried is null)
            Parallel.For(0, grid.Cells, new ParallelOptions { MaxDegreeOfParallelism = Math.Max(1, Environment.ProcessorCount - 1) },
            i => initial[i] = (fill(grid.Center(i)), velocity(grid.Center(i))));
        // 速さの単位は、水が領域の高さを落ちる速さか、初めの速さ。
        var height = Math.Max(grid.X, Math.Max(grid.Y, grid.Z)) * grid.CellSize;
        var speed = Math.Max(Math.Sqrt(acceleration.Length * height), Math.Max(initial.Max(p => p.Velocity.Length), bodies.Select(b => b.Velocity.Length).DefaultIfEmpty().Max()));
        speed = Math.Max(speed, soft?.Read().Select(p => p.Velocity.Length).DefaultIfEmpty().Max() ?? 0);
        units = carried?.units ?? new(grid.CellSize, speed > 0 ? speed : 1, material.Density);
        viscosity = material.Viscosity / (units.Stress * units.Time);
        this.acceleration = (acceleration * (units.Time / units.Speed)).Length;
        // 平均からの差で持つと、単精度でも小さな温度差が丸めに埋もれない。
        var warmth = initial.Select((q, i) => heat is not null && q.Fill > 0 ? heat.Temperature(grid.Center(i)) : 0).ToArray();
        reference = carried?.reference ?? (heat is null ? 0 : warmth.Zip(initial, (t, q) => t * q.Fill).Sum() / Math.Max(initial.Sum(q => q.Fill), 1e-30));
        diffusivity = heat is null ? 0 : heat.Conductivity / (material.Density * heat.Capacity) * units.Time / (units.Length * units.Length);
        rules = new()
        {
            X = grid.X, Y = grid.Y, Z = grid.Z, EdgeX = grid.EdgeX, EdgeY = grid.EdgeY, EdgeZ = grid.EdgeZ,
            Viscosity = TReal.From(viscosity), Acceleration = ToReal(acceleration * (units.Time / units.Speed)),
            Diffusivity = TReal.From(diffusivity), Expansion = TReal.From(heat?.Expansion ?? 0),
            HasFloor = heat?.Floor is null ? 0 : 1, Floor = TReal.From((heat?.Floor ?? 0) - reference),
            HasCeiling = heat?.Ceiling is null ? 0 : 1, Ceiling = TReal.From((heat?.Ceiling ?? 0) - reference),
            Stiffening = TReal.From(heat?.Thickening is { } law ? Math.Log(10) / law.Tenfold : 0), Thin = TReal.From((heat?.Thickening?.Temperature ?? 0) - reference),
            Transfer = TReal.From(heat?.Outside.Transfer ?? 0), Glow = TReal.From((heat?.Emissivity ?? 0) * HeatMaterial.Radiation),
            Outside = TReal.From((heat?.Outside.Temperature ?? 0) - reference), Reference = TReal.From(reference),
            Depth = TReal.From(heat is null ? 0 : units.Length / 2 / heat.Conductivity), Exchange = TReal.From(heat is null ? 0 : units.Time / (material.Density * heat.Capacity * units.Length)),
        };
        var (curve, curved, most) = Sampled(heat, reference);
        curveTable = accelerator.Allocate1D(curve.Values);
        (rules.Curve, rules.CurveStart, rules.CurvePerStep, rules.CurveCount, rules.Curved) = (curveTable.View, TReal.From(curve.Start - reference), TReal.From(curve.PerStep), curve.Values.Length / 3, curved);
        // 熱伝導は前の値から陽に進めるので、刻みは最も大きい熱伝導率に合わせる。
        diffusivity *= most;
        state = accelerator.Allocate1D([.. initial.Select((p, i) => new WaterState<T> { Mass = TReal.From(p.Fill), Momentum = ToReal(p.Velocity * (p.Fill / units.Speed)), Heat = TReal.From(heat is null || p.Fill <= 0 ? 0 : p.Fill * (warmth[i] - reference)) })]);
        next = accelerator.AllocateZeroed<WaterState<T>>(grid.Cells);
        start = accelerator.AllocateZeroed<WaterState<T>>(grid.Cells);
        cells = accelerator.AllocateZeroed<WaterCell<T>>(grid.Cells);
        faces = accelerator.AllocateZeroed<Vec3<T>>(grid.Cells);
        previous = accelerator.Allocate1D(new WaterState<T>[grid.Cells]);
        this.velocity = accelerator.AllocateZeroed<Vec3<T>>(grid.Cells);
        change = accelerator.Allocate1D(new Vec3<T>[grid.Cells]);
        nearby = accelerator.Allocate1D(new Vec3<T>[grid.Cells]);
        lag = accelerator.AllocateZeroed<Vec3<T>>(grid.Cells);
        heading = accelerator.AllocateZeroed<Vec3<T>>(grid.Cells);
        drag = accelerator.AllocateZeroed<Vec3<T>>(grid.Cells);
        lead = accelerator.AllocateZeroed<Vec3<T>>(grid.Cells);
        pressure = accelerator.Allocate1D(new T[grid.Cells]);
        residual = accelerator.AllocateZeroed<T>(grid.Cells);
        shaped = accelerator.AllocateZeroed<T>(grid.Cells);
        direction = accelerator.Allocate1D(new T[grid.Cells]);
        sweep = accelerator.Allocate1D(new T[grid.Cells]);
        image = accelerator.AllocateZeroed<T>(grid.Cells);
        sums = accelerator.AllocateZeroed<T>(blocks);
        pair = accelerator.AllocateZeroed<T>(3 * blocks);
        shape = accelerator.LoadKernel<WaterSpan, WaterRules<T>, WaterSolids<T>, ArrayView<WaterState<T>>, ArrayView<WaterCell<T>>>(ShapeBlock);
        refresh = accelerator.LoadKernel<WaterSpan, WaterRules<T>, WaterSolids<T>, ArrayView<WaterState<T>>, ArrayView<WaterCell<T>>>(RefreshBlock);
        begin = accelerator.LoadKernel<WaterSpan, WaterRules<T>, ArrayView<WaterCell<T>>, ArrayView<WaterState<T>>>(BeginBlock);
        advect = accelerator.LoadKernel<WaterSpan, WaterRules<T>, WaterSolids<T>, int, int, T, ArrayView<WaterCell<T>>, ArrayView<Vec3<T>>, ArrayView<WaterState<T>>, ArrayView<WaterState<T>>, ArrayView<WaterState<T>>>(AdvectBlock);
        lift = accelerator.LoadKernel<WaterSpan, int, ArrayView<WaterCell<T>>, ArrayView<WaterState<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>>(LiftBlock);
        rub = accelerator.LoadKernel<WaterSpan, WaterRules<T>, WaterSolids<T>, T, int, ArrayView<WaterCell<T>>, ArrayView<WaterPush<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<T>, ArrayView<WaterPush<T>>, ArrayView<T>>(RubBlock);
        ease = accelerator.LoadKernel<WaterSpan, T, T, ArrayView<T>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<T>>(EaseBlock);
        steer = accelerator.LoadKernel<WaterSpan, T, ArrayView<T>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>>(SteerBlock);
        rescale = accelerator.LoadKernel<WaterSpan, T, ArrayView<WaterCell<T>>, ArrayView<T>>(RescaleBlock);
        vent = accelerator.LoadKernel<WaterSpan, T, ArrayView<WaterCell<T>>, ArrayView<T>, ArrayView<T>>(VentBlock);
        predict = accelerator.LoadKernel<WaterSpan, WaterRules<T>, WaterSolids<T>, T, ArrayView<WaterCell<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>>(PredictBlock);
        prepare = accelerator.LoadKernel<WaterSpan, WaterRules<T>, WaterSolids<T>, WaterLinks<T>, T, T, T, ArrayView<WaterCell<T>>, ArrayView<Vec3<T>>, ArrayView<WaterPush<T>>, ArrayView<T>, ArrayView<T>>(PrepareBlock);
        apply = accelerator.LoadKernel<WaterSpan, WaterRules<T>, WaterSolids<T>, WaterLinks<T>, ArrayView<WaterPush<T>>, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>>(ApplyBlock);
        descend = accelerator.LoadKernel<WaterSpan, WaterLinks<T>, T, T, WaterSearch<T>, ArrayView<T>>(DescendBlock);
        weave = accelerator.LoadKernel<WaterSpan, WaterRules<T>, WaterSolids<T>, ArrayView<WaterCell<T>>, WaterLinks<T>>(WeaveBlock);
        correct = accelerator.LoadKernel<WaterSpan, WaterRules<T>, WaterSolids<T>, T, ArrayView<WaterCell<T>>, ArrayView<T>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<WaterState<T>>>(CorrectBlock);
        fastest = accelerator.LoadKernel<WaterSpan, WaterRules<T>, ArrayView<WaterCell<T>>, ArrayView<Vec3<T>>, ArrayView<T>>(FastestBlock);
        lean = accelerator.LoadKernel<WaterSpan, T, ArrayView<Vec3<T>>, ArrayView<WaterState<T>>>(LeanBlock);
        note = accelerator.LoadKernel<WaterSpan, WaterRules<T>, T, ArrayView<WaterState<T>>, ArrayView<WaterCell<T>>, ArrayView<Vec3<T>>>(NoteBlock);
        spread = accelerator.LoadKernel<WaterSpan, WaterRules<T>, ArrayView<WaterState<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>>(SpreadBlock);
        gather = accelerator.LoadKernel<WaterSpan, int, ArrayView<WaterCell<T>>, ArrayView<T>, ArrayView<T>>(GatherBlock);
        if (heat is not null)
            conduct = accelerator.LoadKernel<WaterSpan, WaterRules<T>, WaterSolids<T>, T, ArrayView<WaterCell<T>>, ArrayView<T>, ArrayView<WaterState<T>>>(ConductBlock);
        waiting = new double[heat is null ? 0 : grid.Cells];
        given = accelerator.Allocate1D(new T[Math.Max(1, waiting.Length)]);
        shift = accelerator.LoadKernel<WaterSpan, T, ArrayView<WaterCell<T>>, ArrayView<T>>(ShiftBlock);
        press = accelerator.LoadKernel<WaterSpan, WaterRules<T>, WaterSolids<T>, ArrayView<WaterCell<T>>, ArrayView<T>, ArrayView<WaterPush<T>>>(PressBlock);
        buoy = accelerator.LoadKernel<WaterSpan, WaterRules<T>, WaterSolids<T>, T, ArrayView<WaterCell<T>>, ArrayView<WaterPush<T>>>(BuoyBlock);
        reply = accelerator.LoadKernel<int, int, int, int, WaterSolids<T>, ArrayView<T>, ArrayView<WaterPush<T>>>(ReplyKernel);
        reduction = new(accelerator);
        carve = accelerator.LoadKernel<WaterSpan, WaterRules<T>, WaterSolids<T>, int>(CarveBlock);
        seal = accelerator.LoadKernel<WaterSpan, WaterRules<T>, WaterSolids<T>>(SealBlock);
        evict = accelerator.LoadKernel<WaterSpan, WaterRules<T>, WaterSolids<T>, ArrayView<WaterState<T>>, ArrayView<WaterState<T>>>(EvictBlock);
        var count = bodies.Count;
        (motionValues, var table) = Tables();
        posed = new (Vector3D, QuaternionD)[count];
        calm = new int[count];
        motions = accelerator.Allocate1D(count > 0 ? motionValues : new WaterMotion<T>[1]);
        distances = accelerator.Allocate1D(count > 0 ? table : new T[1]);
        gaps = accelerator.AllocateZeroed<WaterGap<T>>(count > 0 || soft is not null ? grid.Cells : 1);
        still = accelerator.AllocateZeroed<WaterGap<T>>(count > 0 || soft is not null ? grid.Cells : 1);
        grips = accelerator.AllocateZeroed<Vec3<T>>(grid.Cells);
        weights = accelerator.AllocateZeroed<T>(grid.Cells);
        links = new() { Lower = grips.View, Diagonal = weights.View };
        multigrid = new(accelerator, new()
        {
            X = grid.X, Y = grid.Y, Z = grid.Z,
            PeriodicX = grid.EdgeX == FluidEdge.Periodic ? 1 : 0, PeriodicY = grid.EdgeY == FluidEdge.Periodic ? 1 : 0, PeriodicZ = grid.EdgeZ == FluidEdge.Periodic ? 1 : 0,
        }, grips.View, weights.View, residual.View, shaped.View, blockSize, each);
        // 初めは全部の区画を計算する。決めておかないと、初めの圧力の計算で粗い段が働かない。
        multigrid.Activate([.. Enumerable.Range(0, blocks)]);
        pushes = accelerator.Allocate1D(new WaterPush<T>[Math.Max(1, blocks * count)]);
        replies = accelerator.Allocate1D(new WaterPush<T>[Math.Max(1, count)]);
        this.solids = Softened(accelerator, new() { Count = count, Gaps = gaps.View, Still = still.View, Motions = motions.View, Distances = distances.View, Shaped = count > 0 || soft is not null ? 1 : 0 });
        if (carried is not null)
        {
            Adopt(carried, offset);
            return;
        }
        var room = (double)grid.Cells;
        if (count > 0 || soft is not null)
        {
            Place(true);
            // 固体のある所の水を除く。
            var open = gaps.GetAsArray1D();
            var values = state.GetAsArray1D();
            for (var i = 0; i < values.Length; i++)
                values[i] = new() { Mass = values[i].Mass * open[i].Volume, Momentum = values[i].Momentum * open[i].Volume, Heat = values[i].Heat * open[i].Volume };
            state.CopyFromCPU(values);
            room = open.Sum(g => TReal.ToDouble(g.Volume));
            isFull = values.Sum(q => TReal.ToDouble(q.Mass)) > room * (1 - 1e-5);
        }
        else
            isFull = initial.Sum(p => p.Fill) > room * (1 - 1e-6);
        // 初めの速度から、縮まない条件を満たす面の速度を作る。
        shape(Each(active), Fine, rules, solids, state.View, cells.View);
        Project(0, 1, 0);
        TimeStep = Next() * units.Time;
        Kick();
        Activate();
    }

    /// <summary>次の1ステップの長さ。水の速さに合わせて毎回変わる。</summary>
    public double TimeStep { get; private set; }
    public double Time { get; private set; }
    public long Steps { get; private set; }
    /// <summary>圧力を求めるための繰り返しの、これまでの合計。</summary>
    public long Iterations { get; private set; }
    /// <summary>反復の上限に達し、目標まで解けなかった連立方程式の数。0 でなければ、結果にその分の解き残しがある。</summary>
    public long Unfinished { get; private set; }

    public void Step(int count = 1)
    {
        for (var n = 0; n < count; n++)
            Step(TimeStep);
    }

    /// <summary>時刻 time まで進める。最後のステップを縮めて、時刻をちょうど合わせる。</summary>
    public void RunUntil(double time)
    {
        while (time - Time > 1e-9 * TimeStep)
            Step(Math.Min(TimeStep, time - Time));
    }

    private void Step(double seconds)
    {
        var dt = seconds / units.Time;
        if (conduct is not null)
        {
            if (isGiven)
                given.CopyFromCPU([.. waiting.Select(TReal.From)]);
            conduct(Each(active), Fine, rules, solids, TReal.From(dt), cells.View, given.View, state.View);
            if (isGiven)
            {
                given.View.MemSetToZero();
                Array.Clear(waiting);
                isGiven = false;
            }
        }
        // 動かす間も圧力は働き続ける。半ステップ分を先に加えて動かし、動かした後に引くと、渦が余分に弱まらない。
        state.View.CopyTo(previous.View);
        lean(Each(active), Fine, TReal.From(dt / 2), nearby.View, state.View);
        // 前の形を求めた後に変わったのは速度と温度だけなので、水面の向きは求め直さない。
        refresh(Each(active), Fine, rules, solids, state.View, cells.View);
        begin(Each(active), Fine, rules, cells.View, start.View);
        var first = 1;
        for (var k = 0; k < 3; k++)
        {
            var axis = Steps % 2 == 0 ? k : 2 - k;
            if (rules.IsFlat(axis))
                continue;
            advect(Each(active), Fine, rules, solids, axis, first, TReal.From(dt), cells.View, faces.View, start.View, state.View, next.View);
            (state, next) = (next, state);
            shape(Each(active), Fine, rules, solids, state.View, cells.View);
            first = 0;
        }
        lean(Each(active), Fine, TReal.From(-dt / 2), nearby.View, state.View);
        if (bodies.Count > 0 || soft is not null)
        {
            for (var i = 0; i < bodies.Count; i++)
                Push(i, pending[i]);
            Drift(seconds);
            if (bodies.Count > 0)
                others!.Advance(seconds);
            Place();
            evict(Each(active), Fine, rules, solids, state.View, next.View);
            (state, next) = (next, state);
        }
        // 固体が動かなければ、最後に運んだ後に水の量は変わっていない。
        if (soft is null && !bodies.Any(Moves))
            refresh(Each(active), Fine, rules, solids, state.View, cells.View);
        else
            shape(Each(active), Fine, rules, solids, state.View, cells.View);
        Activate();
        Time += seconds;
        Steps++;
        TimeStep = Next() * units.Time;
        Kick();
    }

    /// <summary>速度を、次のステップの中間の時刻まで進める。位置と速度を半ステップずらして交互に進めると、時間について2次の精度になる（かえる跳び法）。</summary>
    private void Kick()
    {
        var lead = TimeStep / 2;
        var span = Math.Max(Time + lead - velocityTime, 0);
        velocityTime = Time + lead;
        share = span > 0 ? 1 - lead / span : 0;
        Project(span / units.Time, TimeStep / units.Time, lead);
        if (span <= 0)
            return;
        note(Each(active), Fine, rules, TReal.From(units.Time / span), state.View, cells.View, change.View);
        spread(Each(active), Fine, rules, state.View, change.View, nearby.View);
    }

    /// <summary>重力と粘性を force の間だけ加え、水が縮まないように圧力で速度を直す。ahead は、直した速度で水を動かす時間、half は今の時刻から速度の時刻までの秒数。</summary>
    private void Project(double force, double ahead, double half)
    {
        var pushed = new Twist[bodies.Count];
        var coasting = new Twist[bodies.Count];
        if (bodies.Count > 0)
        {
            buoy(active, Whole, rules, solids, TReal.From(force), cells.View, pushes.View);
            Receive(pushed);
            for (var i = 0; i < bodies.Count; i++)
            {
                var b = bodies[i];
                motion[i] = new Twist((b.Velocity + b.Acceleration * half) * (1 / units.Speed), b.Angular * units.Time);
                // 固体の速度には重力が力をかける時間の分だけ先に入っているので、その前の速度に戻す。
                coasting[i] = new Twist((b.Velocity + b.Acceleration * (half - force * units.Time)) * (1 / units.Speed), motion[i].Angular);
            }
            var softened = Soften(pushed);
            for (var i = 0; i < bodies.Count; i++)
                motion[i] += softened[i];
            Upload();
        }
        // 圧力の初めの見積もりには、前のステップの値を、刻みの違いに合わせて使う。
        rescale(Each(active), Fine, TReal.From(lastStep > 0 ? force / lastStep : 0), cells.View, pressure.View);
        lift(Each(active), Fine, 0, cells.View, next.View, velocity.View, lead.View);
        if (viscosity * force > 0)
            Viscous(force, pushed, coasting);
        predict(Each(active), Fine, rules, solids, TReal.From(force), cells.View, velocity.View, faces.View);
        Drive(force);
        Reply(pressure);
        // 粘性の計算などが pressure を作業用に使うので、解く直前に入れる。
        Vent(force);
        weave(Each(active), Fine, rules, solids, cells.View, links);
        prepare(Each(active), Fine, rules, solids, links, TReal.From(0.5 / ahead), TReal.From(0.1 * fast), TReal.From((fast * fast + acceleration * Math.Max(grid.X, Math.Max(grid.Y, grid.Z))) * force), cells.View, faces.View, replies.View, pressure.View, residual.View);
        lastStep = force;
        Solve(tolerance / ahead);
        if (bodies.Count > 0)
        {
            press(active, Whole, rules, solids, cells.View, pressure.View, pushes.View);
            var squeezed = new Twist[bodies.Count];
            Receive(squeezed);
            var softened = Soften(squeezed);
            for (var i = 0; i < bodies.Count; i++)
            {
                motion[i] += softened[i];
                var total = pushed[i] + squeezed[i];
                Push(i, total * share);
                pending[i] = total * (1 - share);
            }
            Upload();
        }
        correct(Each(active), Fine, rules, solids, TReal.From(force), cells.View, pressure.View, velocity.View, faces.View, state.View);
        Yield(force);
    }

    private void Push(int body, Twist push) => others!.Push(body, push.Linear * (units.Mass * units.Speed), push.Angular * (units.Mass * units.Speed * units.Length));

    /// <summary>
    /// 粘性を、時間の中央の速度で解く（中点法）。半分の時間を <see cref="Rub"/> で陰的に解き、同じ変化をもう半分続けたものを終わりの速度にする。
    /// 時間について2次の精度になり、終わりの速度で解くより、大きな刻みで理論に合う。解く回数は増えない。
    /// </summary>
    /// <param name="coasting">力を加える前の、固体の速度と角速度。</param>
    private void Viscous(double force, Twist[] total, Twist[] coasting)
    {
        var given = total.ToArray();
        for (var i = 0; i < bodies.Count; i++)
            motion[i] = (motion[i] + coasting[i]) * 0.5;
        if (bodies.Count > 0)
            Upload();
        rescale(Each(active), Fine, TReal.From(0.5), cells.View, pressure.View);
        Rub(force / 2, total);
        rescale(Each(active), Fine, TReal.From(2), cells.View, pressure.View);
        lift(Each(active), Fine, 3, cells.View, next.View, velocity.View, lead.View);
        for (var i = 0; i < bodies.Count; i++)
        {
            motion[i] = motion[i] * 2 + coasting[i] * -1;
            total[i] = total[i] * 2 + given[i] * -1;
        }
        if (bodies.Count > 0)
            Upload();
    }

    /// <summary>粘性による速度の変化を、陰的に解く。粘りが強くても、時間刻みを縮めずに済む。</summary>
    /// <param name="total">固体が受けた力積。粘性の分を加える。</param>
    /// <remarks>
    /// 圧力と重力を後から加えるだけだと、固体の表面で止まるはずの水がその分だけ滑る。
    /// 前のステップの圧力と重力を先に加えて解き、解いた後に引くと、流れが定常になった時に滑りが残らない。
    /// </remarks>
    private void Rub(double force, Twist[] total)
    {
        Reply(pressure);
        var pressed = bodies.Count > 0 ? replies.GetAsArray1D() : [];
        correct(Each(active), Fine, rules, solids, TReal.From(force), cells.View, pressure.View, velocity.View, faces.View, next.View);
        lift(Each(active), Fine, 1, cells.View, next.View, velocity.View, lead.View);
        // 固体の速度と角速度も、水の速度と一緒に解く。
        var moving = motion.Select((m, i) => m + ToTwist(pressed[i])).ToArray();
        var (turn, weigh) = (moving, new Twist[bodies.Count]);
        var (behind, gained) = (new Twist[bodies.Count], new Twist[bodies.Count]);
        Send(turn);
        lag.View.MemSetToZero();
        rub(active, Whole, rules, solids, TReal.From(force), 0, cells.View, replies.View, velocity.View, drag.View, image.View, pushes.View, sums.View);
        Receive(behind);
        ease(active, Whole, T.Zero, T.One, image.View, velocity.View, drag.View, velocity.View, lag.View, sums.View);
        var rate = Sum() + Energy(behind);
        steer(Each(active), Fine, T.Zero, image.View, lag.View, heading.View);
        turn = Soften(behind);
        behind.CopyTo(weigh, 0);
        var goal = Math.Pow(1e-5 * Math.Max(fast, 1e-6), 2) * grid.Cells;
        var n = 0;
        for (; n < MostIterations && rate > goal; n++)
        {
            Send(turn);
            rub(active, Whole, rules, solids, TReal.From(force), 1, cells.View, replies.View, heading.View, drag.View, image.View, pushes.View, sums.View);
            // 動かない固体は、力を受けても速度が変わらない。
            var reaction = new Twist[bodies.Count];
            Receive(reaction);
            var curve = Sum() + turn.Select((d, i) => d.Dot(weigh[i] + reaction[i] * -1)).Sum();
            if (!(curve > 0))
                break;
            var step = rate / curve;
            ease(active, Whole, TReal.From(step), TReal.From(step), image.View, heading.View, drag.View, velocity.View, lag.View, sums.View);
            for (var i = 0; i < bodies.Count; i++)
            {
                moving[i] += turn[i] * step;
                gained[i] += weigh[i] * step;
                behind[i] += (weigh[i] + reaction[i] * -1) * -step;
            }
            var soft = Soften(behind);
            var now = Sum() + behind.Select((q, i) => q.Dot(soft[i])).Sum();
            var keep = now / rate;
            steer(Each(active), Fine, TReal.From(keep), image.View, lag.View, heading.View);
            for (var i = 0; i < bodies.Count; i++)
            {
                turn[i] = soft[i] + turn[i] * keep;
                weigh[i] = behind[i] + weigh[i] * keep;
            }
            rate = now;
            Iterations++;
        }
        if (n == MostIterations && rate > goal)
            Unfinished++;
        lift(Each(active), Fine, 2, cells.View, next.View, velocity.View, lead.View);
        for (var i = 0; i < bodies.Count; i++)
        {
            motion[i] = moving[i] + ToTwist(pressed[i]) * -1;
            // 動かない向きの力積は、すべて残りに入っている。
            total[i] += behind[i] + new Twist(bodies[i].Lightness > 0 ? gained[i].Linear : Vector3D.Zero, Vector3D.Dot(turn[i].Angular, turn[i].Angular) > 0 ? gained[i].Angular : Vector3D.Zero);
        }
        if (bodies.Count > 0)
            Upload();
    }

    /// <summary>固体の速度と角速度、または力積と角力積の組（無次元）。</summary>
    private readonly record struct Twist(Vector3D Linear, Vector3D Angular)
    {
        public double Dot(Twist other) => Vector3D.Dot(Linear, other.Linear) + Vector3D.Dot(Angular, other.Angular);
        public static Twist operator +(Twist a, Twist b) => new(a.Linear + b.Linear, a.Angular + b.Angular);
        public static Twist operator *(Twist a, double k) => new(a.Linear * k, a.Angular * k);
    }

    private static Twist ToTwist(WaterPush<T> push) => new(ToVector(push.Linear), ToVector(push.Angular));

    private double Energy(Twist[] pushes) => Soften(pushes).Select((s, i) => s.Dot(pushes[i])).Sum();

    /// <summary>力積から速度の変化を求める。固体がつながっていれば、ほかの固体に加えた力積の分も含む。</summary>
    private Twist[] Soften(Twist[] pushes)
    {
        if (others is not { Linked: true })
            return [.. pushes.Select((q, i) => new Twist(q.Linear * TReal.ToDouble(motionValues[i].Lightness), ToVector(motionValues[i].Softness * ToReal(q.Angular))))];
        var (impulses, turns) = (new Vector3D[pushes.Length], new Vector3D[pushes.Length]);
        for (var i = 0; i < pushes.Length; i++)
            (impulses[i], turns[i]) = (pushes[i].Linear * (units.Mass * units.Speed), pushes[i].Angular * (units.Mass * units.Speed * units.Length));
        var (velocity, angular) = (new Vector3D[pushes.Length], new Vector3D[pushes.Length]);
        others.Respond(impulses, turns, velocity, angular, Math.Max(lastStep, 1e-6) * units.Time);
        return [.. velocity.Select((v, i) => new Twist(v * (1 / units.Speed), angular[i] * units.Time))];
    }

    private void Send(Twist[] values)
    {
        isUnanswered = false;
        if (values.Length > 0)
            replies.CopyFromCPU([.. values.Select(q => new WaterPush<T> { Linear = ToReal(q.Linear), Angular = ToReal(q.Angular) })]);
    }

    /// <summary>区画ごとの力積を、固体ごとに合計する。</summary>
    private void Receive(Twist[] totals)
    {
        if (totals.Length == 0)
            return;
        var found = reduction.Read(pushes.View.AsContiguous().Cast<T>(), active, Parts6 * totals.Length, Parts6 * totals.Length, 1);
        for (var i = 0; i < totals.Length; i++)
        {
            var at = i * Parts6;
            totals[i] += new Twist(new(found[at], found[at + 1], found[at + 2]), new(found[at + 3], found[at + 4], found[at + 5]));
        }
    }

    /// <summary>圧力が固体を押した時の、固体の速度の変化を replies に求める。</summary>
    private void Reply(MemoryBuffer1D<T, Stride1D.Dense> pressures)
    {
        if (bodies.Count == 0)
            return;
        if (Immovable())
        {
            // どの固体も力を受けても速度が変わらないので、力積を集めて読むまでもなく、変化は 0 である。
            if (!isUnanswered)
                replies.View.MemSetToZero();
            isUnanswered = true;
            return;
        }
        isUnanswered = false;
        press(active, Whole, rules, solids, cells.View, pressures.View, pushes.View);
        if (others is { Linked: true })
        {
            var totals = new Twist[bodies.Count];
            Receive(totals);
            Send(Soften(totals));
        }
        else
            {
            var found = reduction.Fold(pushes.View.AsContiguous().Cast<T>(), active, Parts6 * bodies.Count, Parts6 * bodies.Count, 1);
            reply(bodies.Count, found.Records, found.RecordStride, found.ChannelStride, found.Width, solids, found.Values, replies.View);
        }
    }

    private bool Immovable()
    {
        if (others is { Linked: true })
            return false;
        for (var i = 0; i < bodies.Count; i++)
            if (motionValues[i].Lightness != T.Zero || !motionValues[i].Softness.Equals(default(Mat3<T>)))
                return false;
        return true;
    }

    /// <summary>
    /// 圧力が固体を押す計算（<see cref="PressBlock"/>）を、1スレッドが受け持つ格子の数を変えて起動し、1回の時間を返す。
    /// GPU で時間がかかる原因を調べる。書き換えるのは、次に使う前に作り直す値だけである。
    /// </summary>
    public IReadOnlyList<string> ExaminePress()
    {
        const int times = 20;
        var found = new List<string>();
        if (bodies.Count == 0)
            return found;
        // 区画を大きくする分には、途中の値の場所は足りる。
        foreach (var scale in (int[])[1, 4, 16, 64])
        {
            var size = blockSize * scale;
            var count = (grid.Cells + size - 1) / size;
            void Once()
            {
                press(count, new WaterSpan { Size = size, Per = 1, List = everywhere!.View }, rules, solids, cells.View, pressure.View, pushes.View);
                accelerator.Synchronize();
            }
            Once();
            var clock = System.Diagnostics.Stopwatch.StartNew();
            for (var i = 0; i < times; i++)
                Once();
            found.Add(string.Create(System.Globalization.CultureInfo.InvariantCulture, $"PressBlock: 格子 {grid.Cells}、固体 {bodies.Count}、1スレッドの格子 {size}、スレッド {count}: {clock.Elapsed.TotalMilliseconds / times:F3} ms"));
        }
        return found;
    }

    /// <summary>固体の位置と速度を計算デバイスへ送る。</summary>
    private void Upload()
    {
        for (var i = 0; i < bodies.Count; i++)
        {
            var (b, scale) = (bodies[i], 1 / units.Length);
            var (x, y, z) = (b.Orientation.Rotate(Vector3D.UnitX), b.Orientation.Rotate(Vector3D.UnitY), b.Orientation.Rotate(Vector3D.UnitZ));
            // 角力積の単位は 質量 × 長さ × 速さ。
            var soft = b.Softness * (units.Mass * units.Length * units.Length);
            ref var m = ref motionValues[i];
            (m.Center, m.Velocity, m.Angular) = (ToReal(Within(b.Position) * scale), ToReal(motion[i].Linear), ToReal(motion[i].Angular));
            m.Rotation = new()
            {
                M00 = TReal.From(x.X), M10 = TReal.From(x.Y), M20 = TReal.From(x.Z), M01 = TReal.From(y.X), M11 = TReal.From(y.Y), M21 = TReal.From(y.Z),
                M02 = TReal.From(z.X), M12 = TReal.From(z.Y), M22 = TReal.From(z.Z),
            };
            m.Lightness = TReal.From(units.Mass * b.Lightness);
            m.Softness = new()
            {
                M00 = TReal.From(soft.XX), M11 = TReal.From(soft.YY), M22 = TReal.From(soft.ZZ), M01 = TReal.From(soft.XY), M10 = TReal.From(soft.XY),
                M12 = TReal.From(soft.YZ), M21 = TReal.From(soft.YZ), M02 = TReal.From(soft.ZX), M20 = TReal.From(soft.ZX),
            };
        }
        if (bodies.Count > 0)
            motions.CopyFromCPU(motionValues);
    }

    /// <summary>反対側とつながる方向では、領域の中の位置に移す。</summary>
    private Vector3D Within(Vector3D p)
    {
        double Wrap(double at, int size, FluidEdge edge) => edge == FluidEdge.Periodic ? at - Math.Floor(at / (size * units.Length)) * size * units.Length : at;
        return new(Wrap(p.X, grid.X, grid.EdgeX), Wrap(p.Y, grid.Y, grid.EdgeY), Wrap(p.Z, grid.Z, grid.EdgeZ));
    }

    /// <summary>固体の今の位置に合わせて、格子の塞がれていない部分を求め直す。</summary>
    /// <param name="first">初めてか。動かない固体の分は、初めに1度だけ求める。</param>
    private void Place(bool first = false)
    {
        var rested = Rest(first);
        Upload();
        if (rested)
        {
            carve(Each(blocks), Everywhere, rules, solids, 1);
            seal(Each(blocks), Everywhere, rules, solids);
            still.View.CopyFrom(gaps.View);
        }
        if (first || bodies.Any(Moves) || soft is not null)
        {
            carve(Each(blocks), Everywhere, rules, solids, 0);
            seal(Each(blocks), Everywhere, rules, solids);
        }
        Soak();
    }

    /// <summary>条件で置き場所が決まる固体が、この回数だけ同じ姿勢でいたら、動かない固体に数え直す。</summary>
    private const int Settled = 8;

    /// <summary>
    /// 条件で置き場所や有無が決まる固体は、姿勢が変わらない間は、動かない固体に数える。塞ぐ割合の式は同じなので、値は変わらず、
    /// 毎ステップ求め直す格子が減る。
    /// </summary>
    /// <returns>動かない固体だけの値を、求め直すか。</returns>
    private bool Rest(bool first)
    {
        var changed = first;
        for (var i = 0; i < bodies.Count; i++)
        {
            var b = bodies[i];
            if (!b.Held || Free(b))
                continue;
            var pose = (b.Position, b.Orientation);
            var same = first || pose == posed[i];
            posed[i] = pose;
            calm[i] = same ? calm[i] + 1 : 0;
            var moves = first || (same && (motionValues[i].Moves == 0 || calm[i] >= Settled)) ? 0 : 1;
            changed |= moves != motionValues[i].Moves;
            motionValues[i].Moves = moves;
        }
        return changed;
    }

    /// <summary>すべての固体の距離の表の点の数の目安。水の格子の数に対する倍率と、下限。</summary>
    private const double TablePointsPerCell = 16, LeastTablePoints = 16e6;
    /// <summary>
    /// 距離の表の間隔。格子の幅を1とする。表を線で補間すると角が丸まり、塞がれた体積がその分だけ小さくなって浮力が足りなくなる。
    /// 1/2 では、一辺 6 格子ほどの沈んだ箱の浮力が 1〜2% 足りず、水と同じ密度の物が沈んだ。1/6 では 0.1% ほど。
    /// </summary>
    private const double TableSpacing = 1.0 / 6;

    /// <summary>固体ごとに、表面までの距離の表を作る。表の間隔は <see cref="TableSpacing"/>。表が大きくなりすぎる固体だけ、粗くする。</summary>
    /// <remarks>
    /// 表を補間すると、角の近くで間隔の 1/4 ほどずれる。間隔が格子の幅より粗いと、ずれが <see cref="Seam"/> を超え、
    /// 固体の中に、水の入る体積があるように見える格子ができる。そこに水がたまると、実際には無い速い流れが出て、時間の刻みも短くなる。
    /// </remarks>
    private (WaterMotion<T>[] Motions, T[] Distances) Tables()
    {
        var (found, table) = (new WaterMotion<T>[bodies.Count], new List<T>());
        // 水の格子を細かくしたら、固体の形も同じように細かく表せるようにする。
        var points = Math.Max(LeastTablePoints, TablePointsPerCell * grid.Cells);
        for (var i = 0; i < bodies.Count; i++)
        {
            var size = bodies[i].Max - bodies[i].Min;
            double Most(double h) => (size.X / h + 5) * (size.Y / h + 5) * (size.Z / h + 5);
            var spacing = TableSpacing * units.Length;
            while (Most(spacing) > points / bodies.Count)
                spacing *= 1.05;
            var corner = bodies[i].Min - new Vector3D(1, 1, 1) * (2 * spacing);
            int Points(double length) => (int)Math.Ceiling(length / spacing) + 5;
            var (nx, ny, nz) = (Points(size.X), Points(size.Y), Points(size.Z));
            found[i] = new() { Corner = ToReal(corner * (1 / units.Length)), Spacing = TReal.From(spacing / units.Length), X = nx, Y = ny, Z = nz, Start = table.Count, Moves = Moves(bodies[i]) ? 1 : 0, Free = Free(bodies[i]) ? 1 : 0 };
            // 点は互いに独立なので、分けて調べる。
            var values = new T[nx * ny * nz];
            var (body, unit) = (bodies[i], units.Length);
            Parallel.For(0, values.Length, new ParallelOptions { MaxDegreeOfParallelism = Math.Max(1, Environment.ProcessorCount - 1) },
                k => values[k] = TReal.From(body.Distance(corner + new Vector3D(k % nx, k / nx % ny, k / (nx * ny)) * spacing) / unit));
            table.AddRange(values);
        }
        return (found, [.. table]);
    }

    private static bool Moves(WaterBody body) => body.Held || Free(body);

    private static bool Free(WaterBody body) => body.Lightness > 0 || body.Softness.Trace > 0;

    /// <summary>圧力の連立1次方程式を、前処理つきの共役勾配法で解く。</summary>
    /// <remarks>1回の繰り返しに要る2つの内積を、同時に求める（Chronopoulos–Gear の並べ方）。求まる値は普通の並べ方と同じで、GPU の計算を待つ回数が半分になる。</remarks>
    private void Solve(double limit)
    {
        if (isFull)
        {
            // 水面が無いと圧力は差しか決まらず、押し出す先も無い。丸めで残る、体積の変化の合計を除いてから解く。
            Center(residual);
        }
        var search = new WaterSearch<T> { Solution = pressure.View, Residual = residual.View, Shaped = shaped.View, Image = image.View, Direction = direction.View, Sweep = sweep.View };
        // 粗い格子を使うと、残りが少ない回数でまとまって減り、同じ基準で止めても答えの誤りの出方が変わる。
        // 直接解くより誤りが大きくならないように、基準を厳しくする。
        var goal = limit * limit * grid.Cells / 6 * (multigrid.Coarsens ? Margin : 1);
        multigrid.Prepare();
        // residual には、圧力の初めの見積もりでの残りが入っている。
        var (rate, curve, left) = Advance(0, 0);
        var step = rate / curve;
        var keep = 0.0;
        // curve が正でなければ、丸めの範囲まで解けている。
        var turns = 0;
        for (; turns < MostIterations && left > goal && curve > 0; turns++)
        {
            var (now, bend, remaining) = Advance(step, keep);
            left = remaining;
            keep = now / rate;
            curve = bend - keep * now / step;
            step = now / curve;
            rate = now;
            Iterations++;
        }
        if (turns == MostIterations && left > goal)
            Unfinished++;

        // 解と残りを step だけ進め、残りと前処理した値の内積、次の向きの内積、残りの大きさを返す。
        // 残りの大きさ（残り × 残り ÷ 対角）は、前処理の方法によらず、解き終えたかの基準にする。
        (double Rate, double Curve, double Left) Advance(double step, double keep)
        {
            descend(active, Whole, links, TReal.From(step), TReal.From(keep), search, pair.View.SubView(2L * blocks, blocks));
            multigrid.Solve();
            Reply(shaped);
            apply(active, Whole, rules, solids, links, replies.View, residual.View, shaped.View, image.View, pair.View.SubView(0, 2L * blocks));
            var found = reduction.Read(pair.View, active, 3, 1, blocks);
            return (found[0], found[1], found[2]);
        }
        // 決まらない一定の値がたまって、差が丸めに埋もれないようにする。
        if (isFull)
            Center(pressure);
    }

    /// <summary>水のある格子での平均が 0 になるように、全体をずらす。</summary>
    private void Center(MemoryBuffer1D<T, Stride1D.Dense> values)
    {
        gather(active, Whole, 1, cells.View, values.View, sums.View);
        var count = Sum();
        gather(active, Whole, 0, cells.View, values.View, sums.View);
        shift(Each(active), Fine, TReal.From(-Sum() / Math.Max(count, 1)), cells.View, values.View);
    }

    private double Sum() => reduction.Read(sums.View, active, 1, 1, 1)[0];

    /// <summary>次のステップの長さ（無次元）。</summary>
    private double Next()
    {
        fastest(active, Whole, rules, cells.View, faces.View, sums.View);
        var speed = reduction.Read(sums.View, active, 1, 1, 1, largest: true)[0];
        for (var i = 0; i < bodies.Count; i++)
            speed = Math.Max(speed, motion[i].Linear.Length + motion[i].Angular.Length * (bodies[i].Max - bodies[i].Min).Length / 2 / units.Length);
        speed = Math.Max(speed, SoftSpeed() / units.Speed);
        fast = speed;
        // 止まった水が重力で動き始める時も、1ステップに進む距離を抑える。
        var step = Math.Min(longest / units.Time, Courant / Math.Max(speed + Math.Sqrt(acceleration * Courant), 1e-3));
        // 熱は陽的に解くので、1ステップに伝わる広さを、安定な範囲に抑える。
        if (diffusivity > 0)
            step = Math.Min(step, 0.1 / diffusivity);
        step = Math.Min(step, CapillaryStep());
        return viscosity > 0 ? Math.Min(step, (soft is not null || bodies.Any(Moves) ? MostDiffusionWithBodies : MostDiffusion) / viscosity) : step;
    }

    /// <summary>格子ごとの状態。密度は、水が占める割合 × 水の密度。</summary>
    public FluidPoint[] Read()
    {
        var (values, before, p) = (hostState.Read(accelerator, state), hostCells.Read(accelerator, cells), hostPressure.Read(accelerator, pressure));
        var last = hostPrevious.Read(accelerator, previous);
        // 速度は次のステップの中間まで進めてあるので、直前の値との間で今の時刻の値を求める。
        Vector3D Velocity(int i)
        {
            if (values[i].Mass <= T.Zero)
                return Vector3D.Zero;
            var now = ToVector(values[i].Momentum) * (1 / TReal.ToDouble(values[i].Mass));
            // 半分より多く水のある格子は、前と今の圧力で直した速度の間で求める（どちらも縮まない流れ）。
            // 運んだ直後の値（圧力を加える前）を使うと、渦のように圧力と移流がつり合う流れで、時間刻みに比例する誤差が出る。
            // 水の少ない格子は、前の時刻にはそこに水が無いことがあるので、運んだ直後の値を使う。
            var old = last[i].Mass > TReal.From(0.5) && values[i].Mass > TReal.From(0.5) ? ToVector(last[i].Momentum) * (1 / TReal.ToDouble(last[i].Mass)) : ToVector(before[i].Velocity);
            return (old + (now - old) * share) * units.Speed;
        }
        // 格子は互いに独立なので、分けて求める。
        var points = new FluidPoint[values.Length];
        Parallel.ForEach(System.Collections.Concurrent.Partitioner.Create(0, values.Length), range =>
        {
            for (var i = range.Item1; i < range.Item2; i++)
                points[i] = new(TReal.ToDouble(values[i].Mass) * units.Density, lastStep > 0 ? TReal.ToDouble(p[i]) / lastStep * units.Stress : 0, Velocity(i));
        });
        return points;
    }

    /// <summary>格子ごとの、塞がれていない体積のうち水が占める割合。固体に塞がれた格子では −1。</summary>
    public double[] Fill()
    {
        var values = hostCells.Read(accelerator, cells);
        var fill = new double[values.Length];
        Parallel.For(0, fill.Length, i => fill[i] = values[i].Room > T.Zero ? TReal.ToDouble(values[i].Fill) : -1);
        return fill;
    }

    /// <summary>格子ごとの、固体に塞がれていない体積の割合。</summary>
    public double[] Room()
    {
        var values = hostCells.Read(accelerator, cells);
        var room = new double[values.Length];
        Parallel.For(0, room.Length, i => room[i] = TReal.ToDouble(values[i].Room));
        return room;
    }

    /// <summary>格子の水に、次のステップで熱を加える [J]。水の無い格子では、水が来るまで待たずに捨てられる。</summary>
    public void Warm(int cell, double joules)
    {
        waiting[cell] += joules / (heat!.Capacity * units.Mass);
        isGiven = true;
    }

    /// <summary>格子ごとの水の質量 [kg] と温度 [K]。水の無い格子の温度は NaN。</summary>
    public (double Mass, double Temperature)[] Temperatures() => [.. state.GetAsArray1D().Select((q, i) => (TReal.ToDouble(q.Mass) * units.Mass, q.Mass > T.Zero ? reference + (TReal.ToDouble(q.Heat) + (isGiven ? waiting[i] : 0)) / TReal.ToDouble(q.Mass) : double.NaN))];

    public IEnumerable<MaterialSample> Samples()
    {
        var points = Read();
        var volume = Math.Pow(grid.CellSize, 3);
        for (var i = 0; i < points.Length; i++)
            if (points[i].Density > 0)
                yield return new(0, points[i].Density * volume, points[i].Density / units.Density * volume, grid.Center(i), points[i].Velocity);
    }

    public ConservedTotals[] Totals()
    {
        var sum = new ConservedTotals();
        foreach (var s in Samples())
            sum += new ConservedTotals(s.Mass, s.Velocity * s.Mass, Vector3D.Cross(s.Position, s.Velocity) * s.Mass, Vector3D.Dot(s.Velocity, s.Velocity) * s.Mass / 2, 0);
        return [sum];
    }

    public void Dispose()
    {
        foreach (var buffer in new IDisposable[] { previous, state, next, start, cells, faces, velocity, change, nearby, lag, heading, drag, lead, pressure, residual, shaped, direction, sweep, image, sums, pair, activeList!, everywhere!, flags!, motions, distances, gaps, still, grips, weights, pushes, replies, given, curveTable })
            buffer.Dispose();
        multigrid.Dispose();
        reduction.Dispose();
        air?.Dispose();
        reaching?.Dispose();
    }

    /// <summary>温度の表を、等間隔の温度に並べ直す。表の範囲は、どれか1つの表がある温度の全体。</summary>
    private static ((T[] Values, double Start, double PerStep), int Curved, double Most) Sampled(WaterHeat? heat, double reference)
    {
        const int count = 1001;
        var curves = heat?.Curves;
        HeatCurve?[] all = [curves?.Density, curves?.Viscosity, curves?.Conductivity];
        var curved = all.Index().Sum(c => c.Item is null ? 0 : 1 << c.Index);
        if (curved == 0)
            return ((new T[6], reference, 0), 0, 1);
        var (low, high) = (all.OfType<HeatCurve>().Min(c => c.Span.Low), all.OfType<HeatCurve>().Max(c => c.Span.High));
        var step = Math.Max(high - low, 1) / (count - 1);
        var values = new T[count * 3];
        var most = 1.0;
        for (var i = 0; i < count; i++)
        {
            var temperature = low + i * step;
            double Ratio(HeatCurve? c) => c is null ? 1 : c.At(temperature) / c.At(reference);
            (values[i * 3], values[i * 3 + 1], values[i * 3 + 2]) = (TReal.From(Ratio(curves!.Density) - 1), TReal.From(Ratio(curves.Viscosity)), TReal.From(Ratio(curves.Conductivity)));
            most = Math.Max(most, Ratio(curves.Conductivity));
        }
        return ((values, low, 1 / step), curved, most);
    }

    private static Vec3<T> ToReal(Vector3D v) => new(TReal.From(v.X), TReal.From(v.Y), TReal.From(v.Z));
    private static Vector3D ToVector(Vec3<T> v) => new(TReal.ToDouble(v.X), TReal.ToDouble(v.Y), TReal.ToDouble(v.Z));

    // ---- 水面 ----

    private static void ShapeBlock(Index1D block, WaterSpan size, WaterRules<T> rules, WaterSolids<T> solids, ArrayView<WaterState<T>> states, ArrayView<WaterCell<T>> cells)
    {
        var head = size.First(block);
        var end = IntrinsicMath.Min(head + size.Size, cells.IntLength);
        for (var i = head; i < end; i++)
            Reshape(rules, solids, states, cells, i);
    }

    private static void Reshape(WaterRules<T> rules, WaterSolids<T> solids, ArrayView<WaterState<T>> states, ArrayView<WaterCell<T>> cells, int i)
    {
        // 固体が動いて水とのずれが少し出た格子や、開いたばかりで空の格子は、水の中のすき間であって水面ではない。
        if (solids.Shaped == 1 && IsImmersed(states, rules, solids, i))
            cells[i] = new() { Mass = states[i].Mass, Room = solids.Gaps[i].Volume, Fill = T.One, Velocity = states[i].Mass > T.Zero ? states[i].Momentum * (T.One / states[i].Mass) : new(), Warmth = states[i].Mass > T.Zero ? states[i].Heat / states[i].Mass : T.Zero };
        else
            cells[i] = Shape(states[i], Room(solids, i), Facing(states, rules, solids, i));
        cells[i].Thickness = rules.Thickness<TReal>(cells[i].Warmth);
        cells[i].Soaked = solids.Soft == 1 && solids.Soak[i] == 1 ? T.One : T.Zero;
    }

    /// <summary>固体のそばにあって、隣がすべて水で満ちている格子か。すき間の狭い隣は、それ自体のずれが大きいので数えない。</summary>
    /// <summary>水の量が変わっていない格子は、形をそのままにして、速度と温度だけを直す。量の変わった格子は、形から求め直す。</summary>
    private static void RefreshBlock(Index1D block, WaterSpan size, WaterRules<T> rules, WaterSolids<T> solids, ArrayView<WaterState<T>> states, ArrayView<WaterCell<T>> cells)
    {
        var head = size.First(block);
        var end = IntrinsicMath.Min(head + size.Size, cells.IntLength);
        for (var i = head; i < end; i++)
        {
            var q = states[i];
            if (q.Mass != cells[i].Mass)
            {
                Reshape(rules, solids, states, cells, i);
                continue;
            }
            var wet = q.Mass > T.Zero;
            cells[i].Velocity = wet ? q.Momentum * (T.One / q.Mass) : new();
            cells[i].Warmth = wet ? q.Heat / q.Mass : T.Zero;
            cells[i].Thickness = rules.Thickness<TReal>(cells[i].Warmth);
        }
    }

    private static bool IsImmersed(ArrayView<WaterState<T>> states, WaterRules<T> rules, WaterSolids<T> solids, int i)
    {
        var gap = solids.Gaps[i];
        if (gap.Volume == T.Zero || gap.Distance > TReal.From(2))
            return false;
        int x = i % rules.X, y = i / rules.X % rules.Y, z = i / (rules.X * rules.Y);
        var count = 0;
        for (var k = 0; k < 6; k++)
        {
            var at = Neighbor(rules, x, y, z, k / 2, k % 2 * 2 - 1);
            if (at < 0 || solids.Gaps[at].Volume < TReal.From(0.5))
                continue;
            if (Ratio(states[at].Mass, solids.Gaps[at].Volume) < TReal.From(0.9))
                return false;
            count++;
        }
        return count > 0;
    }

    private static WaterCell<T> Shape(WaterState<T> q, T room, Vec3<T> n)
    {
        if (q.Mass <= T.Zero)
            return new() { Room = room };
        var fill = Ratio(q.Mass, room);
        var cut = Vec3<T>.Dot(n, n) == T.Zero ? T.Zero : Plane.Cut<T, TReal>(T.Abs(n.X), T.Abs(n.Y), T.Abs(n.Z), fill);
        return new() { Mass = q.Mass, Room = room, Fill = fill, Velocity = q.Momentum * (T.One / q.Mass), Facing = n, Cut = cut, Warmth = q.Heat / q.Mass };
    }

    /// <summary>塞がれていない体積のうち、水が占める割合。</summary>
    private static T Ratio(T mass, T room) => room > T.Zero ? T.Min(T.One, mass / room) : T.Zero;

    /// <summary>水面の向き。周りの27格子が占める割合の勾配と、列の高さの傾きから求める（GprSolver と同じ）。</summary>
    private static Vec3<T> Facing(ArrayView<WaterState<T>> states, WaterRules<T> rules, WaterSolids<T> solids, int i)
    {
        var mass = Ratio(states[i].Mass, Room(solids, i));
        if (mass <= T.Zero || mass >= T.One)
            return new();
        int x = i % rules.X, y = i / rules.X % rules.Y, z = i / (rules.X * rules.Y);
        var n = new Vec3<T>();
        for (var k = 0; k < 27; k++)
        {
            int dx = k % 3 - 1, dy = k / 3 % 3 - 1, dz = k / 9 - 1;
            var weight = Fill(states, rules, solids, x + dx, y + dy, z + dz, mass) * TReal.From((dx == 0 ? 2 : 1) * (dy == 0 ? 2 : 1) * (dz == 0 ? 2 : 1) / 32.0);
            n += new Vec3<T>(TReal.From(-dx), TReal.From(-dy), TReal.From(-dz)) * weight;
        }
        var size = T.Abs(n.X) + T.Abs(n.Y) + T.Abs(n.Z);
        if (size < (mass > TReal.From(0.5) ? TReal.From(1e-2) : TReal.From(1e-20)))
            return new();
        n = Leveled(states, rules, solids, x, y, z, n);
        return n * (T.One / (T.Abs(n.X) + T.Abs(n.Y) + T.Abs(n.Z)));
    }

    private static Vec3<T> Leveled(ArrayView<WaterState<T>> states, WaterRules<T> rules, WaterSolids<T> solids, int x, int y, int z, Vec3<T> n)
    {
        T ax = T.Abs(n.X), ay = T.Abs(n.Y), az = T.Abs(n.Z);
        var axis = ax >= ay && ax >= az ? 0 : ay >= az ? 1 : 2;
        var up = Component(n, axis) > T.Zero ? 1 : -1;
        var slope = Unit(axis) * TReal.From(up);
        for (var k = 1; k <= 2; k++)
        {
            var side = (axis + k) % 3;
            var (low, high) = (Height(states, rules, solids, x, y, z, axis, up, side, -1), Height(states, rules, solids, x, y, z, axis, up, side, 1));
            if (low < T.Zero || high < T.Zero)
                return n;
            slope += Unit(side) * ((low - high) * TReal.From(0.5));
        }
        return slope;
    }

    /// <summary>side の方向に shift だけ離れた列で、水が占める長さ。決まらなければ −1。</summary>
    private static T Height(ArrayView<WaterState<T>> states, WaterRules<T> rules, WaterSolids<T> solids, int x, int y, int z, int axis, int up, int side, int shift)
    {
        const int reach = 3;
        var sum = T.Zero;
        for (var k = -reach; k <= reach; k++)
        {
            var step = k * up;
            var fill = Fill(states, rules, solids, x + (side == 0 ? shift : 0) + (axis == 0 ? step : 0), y + (side == 1 ? shift : 0) + (axis == 1 ? step : 0), z + (side == 2 ? shift : 0) + (axis == 2 ? step : 0), -T.One);
            // 固体に塞がれた格子があると、列の高さは決まらない。
            if (fill < T.Zero || k == -reach && fill < TReal.From(0.99) || k == reach && fill > TReal.From(0.01))
                return -T.One;
            sum += fill;
        }
        return sum;
    }

    /// <summary>水が占める割合。壁の向こうは、壁に映した格子の値とする（水面は壁に垂直に接する）。固体に塞がれた格子では closed。</summary>
    private static T Fill(ArrayView<WaterState<T>> states, WaterRules<T> rules, WaterSolids<T> solids, int x, int y, int z, T closed)
    {
        var at = rules.Index(Mirror(x, rules.X, rules.EdgeX), Mirror(y, rules.Y, rules.EdgeY), Mirror(z, rules.Z, rules.EdgeZ));
        var room = Room(solids, at);
        return room > T.Zero ? Ratio(states[at].Mass, room) : closed;
    }

    private static int Mirror(int at, int size, FluidEdge edge)
    {
        if (edge == FluidEdge.Periodic)
            return (at + 4 * size) % size;
        at = at < 0 ? -1 - at : at >= size ? 2 * size - 1 - at : at;
        return IntrinsicMath.Clamp(at, 0, size - 1);
    }

    /// <summary>axis に垂直な面のうち upper の側から厚さ thickness の中にある水の量。</summary>
    private static T Passing(WaterCell<T> c, int axis, bool upper, T thickness)
    {
        if (Vec3<T>.Dot(c.Facing, c.Facing) == T.Zero)
            return c.Fill < TReal.From(0.5) ? c.Fill : c.Fill * thickness;
        var n = Component(c.Facing, axis);
        var part = thickness * Plane.Slab<T, TReal>(T.Abs(n), T.Abs(Component(c.Facing, (axis + 1) % 3)), T.Abs(Component(c.Facing, (axis + 2) % 3)), c.Cut, thickness, n > T.Zero == upper);
        return T.Min(part, c.Fill);
    }

    // ---- 移動 ----

    private static void LeanBlock(Index1D block, WaterSpan size, T dt, ArrayView<Vec3<T>> change, ArrayView<WaterState<T>> states)
    {
        var head = size.First(block);
        var end = IntrinsicMath.Min(head + size.Size, states.IntLength);
        for (var i = head; i < end; i++)
            states[i].Momentum += change[i] * (states[i].Mass * dt);
    }

    /// <summary>cells の速度から states の速度への変化を、加速度に直す。</summary>
    private static void NoteBlock(Index1D block, WaterSpan size, WaterRules<T> rules, T rate, ArrayView<WaterState<T>> states, ArrayView<WaterCell<T>> cells, ArrayView<Vec3<T>> change)
    {
        var head = size.First(block);
        var end = IntrinsicMath.Min(head + size.Size, states.IntLength);
        for (var i = head; i < end; i++)
            change[i] = states[i].Mass > T.Zero ? (states[i].Momentum * (T.One / states[i].Mass) - cells[i].Velocity) * rate : rules.Acceleration;
    }

    /// <summary>水の少ない格子の加速度を、周りの27格子のうち水のある格子の平均にする。</summary>
    private static void SpreadBlock(Index1D block, WaterSpan size, WaterRules<T> rules, ArrayView<WaterState<T>> states, ArrayView<Vec3<T>> change, ArrayView<Vec3<T>> to)
    {
        var head = size.First(block);
        var end = IntrinsicMath.Min(head + size.Size, states.IntLength);
        for (var i = head; i < end; i++)
        {
            to[i] = change[i];
            if (states[i].Mass >= TReal.From(0.5))
                continue;
            int x = i % rules.X, y = i / rules.X % rules.Y, z = i / (rules.X * rules.Y);
            var (sum, count) = (new Vec3<T>(), 0);
            for (var k = 0; k < 27; k++)
            {
                var at = rules.Index(Mirror(x + k % 3 - 1, rules.X, rules.EdgeX), Mirror(y + k / 3 % 3 - 1, rules.Y, rules.EdgeY), Mirror(z + k / 9 - 1, rules.Z, rules.EdgeZ));
                if (states[at].Mass < TReal.From(0.5))
                    continue;
                sum += change[at];
                count++;
            }
            if (count > 0)
                to[i] = sum * (T.One / TReal.From(count));
        }
    }

    private static void BeginBlock(Index1D block, WaterSpan size, WaterRules<T> rules, ArrayView<WaterCell<T>> cells, ArrayView<WaterState<T>> start)
    {
        var head = size.First(block);
        var end = IntrinsicMath.Min(head + size.Size, cells.IntLength);
        for (var i = head; i < end; i++)
            start[i] = IsWater(cells[i]) && cells[i].Room >= T.One ? new() { Mass = T.One, Momentum = cells[i].Velocity, Heat = cells[i].Warmth } : new WaterState<T>();
    }

    private static void AdvectBlock(Index1D block, WaterSpan size, WaterRules<T> rules, WaterSolids<T> solids, int axis, int first, T dt, ArrayView<WaterCell<T>> cells, ArrayView<Vec3<T>> faces, ArrayView<WaterState<T>> start, ArrayView<WaterState<T>> from, ArrayView<WaterState<T>> to)
    {
        var head = size.First(block);
        var end = IntrinsicMath.Min(head + size.Size, cells.IntLength);
        for (var i = head; i < end; i++)
            AdvectKernel(i, rules, solids, axis, first, dt, cells, faces, start, from, to);
    }

    /// <summary>水を axis の方向に動かす。</summary>
    /// <remarks>
    /// 1方向だけを見ると、流れは格子の中で縮んだり伸びたりする。その分を先に補っておくと、3方向を終えた時に、満ちた格子はちょうど満ちたままになる
    /// （Weymouth と Yue の方法）。補った分の和は速度の発散なので、最初の方向で差し引けば、質量も運動量も変わらない。
    /// </remarks>
    /// <summary>axis の方向に offset だけ離れた格子に水が無いか。端の外も無いとみなす。</summary>
    private static bool IsDry(ArrayView<WaterCell<T>> cells, WaterRules<T> rules, int x, int y, int z, int axis, int offset)
    {
        var at = Neighbor(rules, x, y, z, axis, offset);
        return at < 0 || cells[at].Mass <= T.Zero;
    }

    /// <summary>axis の方向の下の隣が、圧力を持つか。</summary>
    private static bool IsWetAt(ArrayView<WaterCell<T>> cells, WaterRules<T> rules, int x, int y, int z, int axis)
    {
        var at = Neighbor(rules, x, y, z, axis, -1);
        return at >= 0 && IsWet(cells[at]);
    }

    private static void AdvectKernel(int i, WaterRules<T> rules, WaterSolids<T> solids, int axis, int first, T dt, ArrayView<WaterCell<T>> cells, ArrayView<Vec3<T>> faces, ArrayView<WaterState<T>> start, ArrayView<WaterState<T>> from, ArrayView<WaterState<T>> to)
    {
        int x = i % rules.X, y = i / rules.X % rules.Y, z = i / (rules.X * rules.Y);
        // 水が無く、面の両隣にも無い格子には、何も入ってこない。面の流れを調べずに、空のままにする。
        if (from[i].Mass == T.Zero && start[i].Mass == T.Zero && IsDry(cells, rules, x, y, z, axis, -1) && IsDry(cells, rules, x, y, z, axis, 0) && IsDry(cells, rules, x, y, z, axis, 1))
        {
            to[i] = new();
            return;
        }
        var widen = (Flow(faces, rules, solids, x, y, z, axis, 1) - Flow(faces, rules, solids, x, y, z, axis, 0)) * dt;
        if (first == 1)
            widen -= Divergence(faces, rules, solids, x, y, z) * dt;
        var q = Added(Added(from[i], start[i], widen), Crossing(cells, faces, rules, solids, x, y, z, axis, 0, dt), T.One);
        q = Added(q, Crossing(cells, faces, rules, solids, x, y, z, axis, 1, dt), -T.One);
        // 水が抜けた後に残る、丸め程度の質量は捨てる。
        to[i] = q.Mass > TReal.From(1e-6) ? q : new WaterState<T>();
    }

    private static WaterState<T> Added(WaterState<T> q, WaterState<T> other, T scale) => new() { Mass = q.Mass + other.Mass * scale, Momentum = q.Momentum + other.Momentum * scale, Heat = q.Heat + other.Heat * scale };

    /// <summary>下側（side = 0）か上側（side = 1）の面を、1ステップで上向きに通る水。</summary>
    private static WaterState<T> Crossing(ArrayView<WaterCell<T>> cells, ArrayView<Vec3<T>> faces, WaterRules<T> rules, WaterSolids<T> solids, int x, int y, int z, int axis, int side, T dt)
    {
        var speed = FaceSpeed(faces, rules, x, y, z, axis, side);
        if (speed == T.Zero)
            return new();
        var up = speed > T.Zero;
        var source = up ? side - 1 : side;
        var thickness = T.Abs(speed) * dt;
        var c = cells[Neighbor(rules, x, y, z, axis, source)];
        if (c.Mass <= T.Zero)
            return new();
        var shift = (T.One - thickness) * TReal.From(up ? 0.5 : -0.5);
        var (below, above) = (Neighbor(rules, x, y, z, axis, source - 1), Neighbor(rules, x, y, z, axis, source + 1));
        var area = Area(solids, rules, x, y, z, axis, side);
        // 固体に狭められた格子では、面の広さに比べて水が少ない。両側の面から出ても足りなくならないようにする。
        var mass = T.Min(Passing(c, axis, up, thickness) * area, c.Room < T.One ? c.Mass * TReal.From(0.5) : c.Mass) * TReal.From(up ? 1 : -1);
        var v = below < 0 || above < 0 ? c.Velocity : Extrapolate(cells[below], c, cells[above], shift);
        var warmth = below < 0 || above < 0 ? c.Warmth : Warmth(cells[below], c, cells[above], shift);
        return new() { Mass = mass, Momentum = v * mass, Heat = warmth * mass };
    }

    /// <summary>格子 c の中心から shift だけ離れた位置の温度。傾きを制限し、周りに無かった熱さや冷たさが現れないようにする。</summary>
    private static T Warmth(WaterCell<T> a, WaterCell<T> c, WaterCell<T> b, T shift)
    {
        if (!IsWater(a) || !IsWater(b))
            return c.Warmth;
        var (low, high) = (c.Warmth - a.Warmth, b.Warmth - c.Warmth);
        if (low * high <= T.Zero)
            return c.Warmth;
        var most = T.Min(T.Abs(low), T.Abs(high)) * TReal.From(2);
        var slope = T.Min(T.Abs(low + high) * TReal.From(0.5), most);
        return c.Warmth + (low > T.Zero ? slope : -slope) * shift;
    }

    /// <summary>格子 c の中心から shift だけ離れた位置の速度。隣に水がほとんど無ければ、中心の値を使う。</summary>
    private static Vec3<T> Extrapolate(WaterCell<T> a, WaterCell<T> c, WaterCell<T> b, T shift)
    {
        if (!IsWater(a) || !IsWater(b))
            return c.Velocity;
        // 縮まない流れに衝撃波は無いので、傾きに制限を掛けない。掛けると、渦の山が削れて余分に弱まる。
        return c.Velocity + (b.Velocity - a.Velocity) * (shift * TReal.From(0.5));
    }

    // ---- 粘性と重力 ----

    /// <summary>stage が 0 なら今の速度を取り出す。1 なら圧力と重力を加えた速度にして、加えた分を lead に残す。2 なら加えた分を引く。</summary>
    private static void LiftBlock(Index1D block, WaterSpan size, int stage, ArrayView<WaterCell<T>> cells, ArrayView<WaterState<T>> pushed, ArrayView<Vec3<T>> velocity, ArrayView<Vec3<T>> lead)
    {
        var head = size.First(block);
        var end = IntrinsicMath.Min(head + size.Size, cells.IntLength);
        for (var i = head; i < end; i++)
        {
            if (stage == 0)
                velocity[i] = cells[i].Velocity;
            else if (stage == 2)
                velocity[i] = velocity[i] - lead[i];
            else if (stage == 3)
                // 時間の中央の速度から、終わりの速度を求める。
                velocity[i] = velocity[i] + velocity[i] - cells[i].Velocity;
            else
            {
                lead[i] = cells[i].Mass > T.Zero ? pushed[i].Momentum * (T.One / cells[i].Mass) - velocity[i] : new();
                velocity[i] += lead[i];
            }
        }
    }

    /// <summary>
    /// 速度 v の時に粘性が水の運動量を減らす量 q と、固体が受ける力積を求める。
    /// whole が 1 なら、q に運動量そのもの（質量 × v）を加える。diagonal は、q のうち格子自身の v に比例する分の係数。
    /// </summary>
    private static void RubBlock(Index1D block, WaterSpan size, WaterRules<T> rules, WaterSolids<T> solids, T dt, int whole, ArrayView<WaterCell<T>> cells, ArrayView<WaterPush<T>> motions, ArrayView<Vec3<T>> v, ArrayView<Vec3<T>> q, ArrayView<T> diagonal, ArrayView<WaterPush<T>> pushes, ArrayView<T> sums)
    {
        for (var b = 0; b < solids.Count; b++)
            pushes[block * solids.Count + b] = new();
        var head = size.First(block);
        var (total, end) = (T.Zero, IntrinsicMath.Min(head + size.Size, cells.IntLength));
        for (var i = head; i < end; i++)
        {
            var c = cells[i];
            (q[i], diagonal[i]) = (new(), T.Zero);
            if (c.Fill <= T.Zero)
                continue;
            int x = i % rules.X, y = i / rules.X % rules.Y, z = i / (rules.X * rules.Y);
            var (sum, own, rate) = (new Vec3<T>(), T.Zero, T.Min(TReal.From(Thickest), rules.Viscosity * dt * c.Thickness));
            for (var k = 0; k < 6; k++)
            {
                var axis = k / 2;
                if (rules.IsFlat(axis))
                    continue;
                var at = Neighbor(rules, x, y, z, axis, k % 2 * 2 - 1);
                // 粘りの違う所の間では、力がつり合うように調和平均を使う。
                var next = at < 0 || cells[at].Thickness == c.Thickness ? rate : T.Min(TReal.From(Thickest), rules.Viscosity * dt * cells[at].Thickness);
                var open = Area(solids, rules, x, y, z, axis, k % 2) * (next == rate ? rate : next * rate * TReal.From(2) / (next + rate));
                // 壁までの距離は、隣の格子の半分。水面には力がかからない。
                var grip = at < 0 ? open * TReal.From(2) : open * T.Min(c.Fill, cells[at].Fill) / Apart(solids, rules, i, at, axis, k % 2 * 2 - 1);
                own += grip;
                if (at >= 0)
                    sum -= v[at] * grip;
            }
            var side = Side(solids, rules, x, y, z);
            var area = TReal.Sqrt(Vec3<T>.Dot(side, side));
            if (area > TReal.From(1e-3))
            {
                // 固体の表面から、格子の中の水の重心までの距離。重心は、塞がれた体積の半分だけ格子の中心から離れる（表面が面に平行なら厳密）。
                var away = T.Max(solids.Gaps[i].Distance + (T.One - c.Room) * TReal.From(0.5), c.Room / (area * TReal.From(2)) * T.Min(T.One, T.Max(T.Zero, TReal.From(2) - TReal.From(4) * c.Room)));
                var body = solids.Gaps[i].Body;
                var grip = rate * area * c.Fill / T.Max(away, TReal.From(0.01));
                var arm = Arm(solids, rules, body, x, y, z);
                var surface = Turned(motions[body], arm);
                own += grip;
                sum -= surface * grip;
                Add(pushes, block * solids.Count + body, (v[i] - surface) * grip, arm);
            }
            var weight = own + c.Mass;
            q[i] = sum + v[i] * (whole == 1 ? weight : own);
            diagonal[i] = weight;
            total += Vec3<T>.Dot(q[i], v[i]);
        }
        sums[block] = total;
    }

    /// <summary>隣り合う格子の、水の重心の間の距離。固体に塞がれた格子では、重心が固体から離れる側へずれる。</summary>
    private static T Apart(WaterSolids<T> solids, WaterRules<T> rules, int i, int at, int axis, int sign)
    {
        if (solids.Shaped == 0)
            return T.One;
        return T.Max(TReal.From(0.25), T.One + (Offset(solids, rules, at, axis) - Offset(solids, rules, i, axis)) * TReal.From(sign));
    }

    private static T Offset(WaterSolids<T> solids, WaterRules<T> rules, int i, int axis)
    {
        var room = solids.Gaps[i].Volume;
        if (room <= T.Zero || room >= T.One)
            return T.Zero;
        var side = Side(solids, rules, i % rules.X, i / rules.X % rules.Y, i / (rules.X * rules.Y));
        var area = TReal.Sqrt(Vec3<T>.Dot(side, side));
        return area > TReal.From(1e-3) ? Component(side, axis) / area * (room - T.One) * TReal.From(0.5) : T.Zero;
    }

    /// <summary>粘性の方程式の解 v と残り r を進め、残りの大きさを合計する。</summary>
    private static void EaseBlock(Index1D block, WaterSpan size, T step, T cut, ArrayView<T> diagonal, ArrayView<Vec3<T>> d, ArrayView<Vec3<T>> q, ArrayView<Vec3<T>> v, ArrayView<Vec3<T>> r, ArrayView<T> sums)
    {
        var head = size.First(block);
        var (sum, end) = (T.Zero, IntrinsicMath.Min(head + size.Size, v.IntLength));
        for (var i = head; i < end; i++)
        {
            if (diagonal[i] <= T.Zero)
                continue;
            v[i] += d[i] * step;
            r[i] = r[i] - q[i] * cut;
            sum += Vec3<T>.Dot(r[i], r[i]) / diagonal[i];
        }
        sums[block] = sum;
    }

    private static void SteerBlock(Index1D block, WaterSpan size, T keep, ArrayView<T> diagonal, ArrayView<Vec3<T>> r, ArrayView<Vec3<T>> d)
    {
        var head = size.First(block);
        var end = IntrinsicMath.Min(head + size.Size, d.IntLength);
        for (var i = head; i < end; i++)
        {
            var next = diagonal[i] > T.Zero ? r[i] * (T.One / diagonal[i]) : new Vec3<T>();
            d[i] = keep == T.Zero ? next : next + d[i] * keep;
        }
    }

    private static void RescaleBlock(Index1D block, WaterSpan size, T scale, ArrayView<WaterCell<T>> cells, ArrayView<T> p)
    {
        var head = size.First(block);
        var end = IntrinsicMath.Min(head + size.Size, cells.IntLength);
        for (var i = head; i < end; i++)
            p[i] = IsWet(cells[i]) ? p[i] * scale : T.Zero;
    }

    /// <summary>乾いた格子に、そこの気体の圧力（外の圧力との差）を入れる。</summary>
    private static void VentBlock(Index1D block, WaterSpan size, T scale, ArrayView<WaterCell<T>> cells, ArrayView<T> air, ArrayView<T> p)
    {
        var head = size.First(block);
        var end = IntrinsicMath.Min(head + size.Size, cells.IntLength);
        for (var i = head; i < end; i++)
            if (!IsWet(cells[i]))
                p[i] = air[i] * scale;
    }

    private static void Add(ArrayView<WaterPush<T>> pushes, int at, Vec3<T> impulse, Vec3<T> arm)
    {
        pushes[at].Linear += impulse;
        pushes[at].Angular += Vec3<T>.Cross(arm, impulse);
    }

    private static void PredictBlock(Index1D block, WaterSpan size, WaterRules<T> rules, WaterSolids<T> solids, T dt, ArrayView<WaterCell<T>> cells, ArrayView<Vec3<T>> velocity, ArrayView<Vec3<T>> faces)
    {
        var head = size.First(block);
        var end = IntrinsicMath.Min(head + size.Size, cells.IntLength);
        for (var i = head; i < end; i++)
        {
            int x = i % rules.X, y = i / rules.X % rules.Y, z = i / (rules.X * rules.Y);
            var f = new Vec3<T>();
            for (var axis = 0; axis < 3; axis++)
            {
                var at = Neighbor(rules, x, y, z, axis, -1);
                if (at < 0)
                    continue;
                var (m, n) = (cells[i].Mass, cells[at].Mass);
                if (solids.Shaped == 1 && (cells[i].Room < T.One || cells[at].Room < T.One) && m > T.Zero && n > T.Zero)
                {
                    // 固体に狭められた格子では、水の重心から面までの距離に応じて補間する。質量で重みを付けると、固体に近い側の遅い流れが数えられない。
                    var (near, far) = (TReal.From(0.5) + Offset(solids, rules, i, axis), TReal.From(0.5) - Offset(solids, rules, at, axis));
                    (m, n) = (cells[i].Fill * T.Max(far, TReal.From(0.1)), cells[at].Fill * T.Max(near, TReal.From(0.1)));
                }
                if (m + n > T.Zero)
                    f += Unit(axis) * ((Component(velocity[i], axis) * m + Component(velocity[at], axis) * n) / (m + n) + Component(rules.Acceleration, axis) * dt * (T.One + Swelling(rules, cells[i], cells[at])));
            }
            faces[i] = f;
        }
    }

    /// <summary>隣り合う格子の間の水の重さの、基準からの変化の割合。温かい水は軽い。体積の変化は、重さにだけ効くとみなす（ブシネスク近似）。</summary>
    private static T Swelling(WaterRules<T> rules, WaterCell<T> a, WaterCell<T> b)
    {
        var warmth = a.Mass <= T.Zero ? b.Warmth : b.Mass <= T.Zero ? a.Warmth : (a.Warmth + b.Warmth) * TReal.From(0.5);
        return (rules.Curved & 1) != 0 ? rules.Table<TReal>(warmth, 0) : -(rules.Expansion * warmth);
    }

    // ---- 熱 ----

    /// <summary>格子の間を熱が伝わる。隣どうしで等しく逆向きなので、熱の総量は変わらない。</summary>
    private static void ConductBlock(Index1D block, WaterSpan size, WaterRules<T> rules, WaterSolids<T> solids, T dt, ArrayView<WaterCell<T>> cells, ArrayView<T> given, ArrayView<WaterState<T>> states)
    {
        var head = size.First(block);
        var end = IntrinsicMath.Min(head + size.Size, cells.IntLength);
        for (var i = head; i < end; i++)
        {
            var c = cells[i];
            if (c.Mass <= T.Zero)
                continue;
            int x = i % rules.X, y = i / rules.X % rules.Y, z = i / (rules.X * rules.Y);
            var (gain, rate, bare, own) = (given[i], rules.Diffusivity * dt, T.Zero, rules.Conducting<TReal>(c.Warmth));
            for (var k = 0; k < 6; k++)
            {
                if (rules.IsFlat(k / 2))
                    continue;
                var at = Neighbor(rules, x, y, z, k / 2, k % 2 * 2 - 1);
                var open = Area(solids, rules, x, y, z, k / 2, k % 2) * rate;
                if (at < 0)
                {
                    if (k == 4 && rules.HasFloor == 1)
                        gain += (rules.Floor - c.Warmth) * open * own * TReal.From(2);
                    if (k == 5 && rules.HasCeiling == 1)
                        gain += (rules.Ceiling - c.Warmth) * open * own * TReal.From(2);
                    continue;
                }
                var other = cells[at];
                // 水の占める割合が減る分が、水面の広さになる。水平な水面なら、ちょうど 1 になる。
                bare += T.Max(T.Zero, c.Fill - other.Fill) * Area(solids, rules, x, y, z, k / 2, k % 2);
                if (other.Mass <= T.Zero)
                    continue;
                // 固体に狭められて水の少ない格子では、行き過ぎないように抑える。
                // 隣との熱伝導率は、両側の平均。どちらから見ても同じ値なので、熱の総量は変わらない。
                var pass = T.Min(open * (own + rules.Conducting<TReal>(other.Warmth)) * TReal.From(0.5) * T.Min(c.Fill, other.Fill) / Apart(solids, rules, i, at, k / 2, k % 2 * 2 - 1), T.Min(c.Mass, other.Mass) * TReal.From(0.125));
                gain += (other.Warmth - c.Warmth) * pass;
            }
            if (bare > T.Zero && (rules.Transfer > T.Zero || rules.Glow > T.Zero))
            {
                // 向きごとの広さの和を、傾いた面の広さに直す。Facing は成分の絶対値の和が 1 なので、その長さを掛ければよい。
                var lean = Vec3<T>.Dot(c.Facing, c.Facing);
                if (lean > T.Zero)
                    bare *= TReal.Sqrt(lean);
                var (hot, far) = (rules.Reference + c.Warmth, rules.Reference + rules.Outside);
                var pass = rules.Transfer + rules.Glow * (hot + far) * (hot * hot + far * far);
                gain += (rules.Outside - c.Warmth) * T.Min(pass / (T.One + pass * rules.Depth / own) * bare * rules.Exchange * dt, c.Mass * TReal.From(0.25));
            }
            states[i].Heat += gain;
        }
    }

    // ---- 圧力 ----

    /// <summary>圧力を求める格子か。水が半分以上を占め、中心が水の中にある格子とする。</summary>
    private static bool IsWet(WaterCell<T> c) => c.Soaked > T.Zero || IsWater(c);
    /// <summary>水が半分以上を占める格子か。</summary>
    private static bool IsWater(WaterCell<T> c) => c.Room > T.Zero && c.Fill >= TReal.From(0.5);
    /// <summary>圧力の式で使う、占める割合。変形する物が占める格子は、満ちているとみなす。</summary>
    private static T Full(WaterCell<T> c) => c.Soaked > T.Zero ? T.One : c.Fill;

    /// <summary>格子 i と隣 at の間で、圧力の差が面の速度を変える強さ。at の側が水面の外なら、水面までの距離の逆数。</summary>
    private static T Grip(T mass, T other)
    {
        var half = TReal.From(0.5);
        if (mass >= half && other >= half)
            return T.One;
        return T.One / T.Max(mass + other - half, TReal.From(0.1));
    }

    /// <summary>圧力の方程式の係数を、格子ごとに求める。</summary>
    private static void WeaveBlock(Index1D block, WaterSpan size, WaterRules<T> rules, WaterSolids<T> solids, ArrayView<WaterCell<T>> cells, WaterLinks<T> links)
    {
        var head = size.First(block);
        var end = IntrinsicMath.Min(head + size.Size, cells.IntLength);
        for (var i = head; i < end; i++)
        {
            int x = i % rules.X, y = i / rules.X % rules.Y, z = i / (rules.X * rules.Y);
            var (lower, diagonal, wet) = (new Vec3<T>(), T.Zero, IsWet(cells[i]));
            for (var k = 0; k < 6; k++)
            {
                if (rules.IsFlat(k / 2))
                    continue;
                var at = Neighbor(rules, x, y, z, k / 2, k % 2 * 2 - 1);
                if (at < 0 || !wet && !IsWet(cells[at]))
                    continue;
                var open = Area(solids, rules, x, y, z, k / 2, k % 2);
                if (solids.Soft == 1)
                    open += Component(solids.Drag[k % 2 == 0 ? (int)i : at], k / 2);
                var grip = Grip(Full(cells[i]), Full(cells[at])) * open;
                diagonal += grip;
                if (k % 2 == 0)
                    lower += Unit(k / 2) * grip;
            }
            links.Lower[i] = lower;
            links.Diagonal[i] = wet ? diagonal : T.Zero;
        }
    }

    /// <summary>格子 i から見た「A p」のうち、隣の格子との間の分。水の外では p が 0 になっている。</summary>
    private static T Image(WaterLinks<T> links, ArrayView<T> p, WaterRules<T> rules, int i)
    {
        int x = i % rules.X, y = i / rules.X % rules.Y, z = i / (rules.X * rules.Y);
        var sum = links.Diagonal[i] * p[i];
        for (var axis = 0; axis < 3; axis++)
        {
            int below = Neighbor(rules, x, y, z, axis, -1), above = Neighbor(rules, x, y, z, axis, 1);
            if (below >= 0)
                sum -= Component(links.Lower[i], axis) * p[below];
            if (above >= 0)
                sum -= Component(links.Lower[above], axis) * p[above];
        }
        return sum;
    }

    private static void PrepareBlock(Index1D block, WaterSpan size, WaterRules<T> rules, WaterSolids<T> solids, WaterLinks<T> links, T rate, T most, T strongest, ArrayView<WaterCell<T>> cells, ArrayView<Vec3<T>> faces, ArrayView<WaterPush<T>> replies, ArrayView<T> p, ArrayView<T> r)
    {
        var head = size.First(block);
        var end = IntrinsicMath.Min(head + size.Size, cells.IntLength);
        for (var i = head; i < end; i++)
        {
            if (!IsWet(cells[i]))
            {
                r[i] = T.Zero;
                continue;
            }
            int x = i % rules.X, y = i / rules.X % rules.Y, z = i / (rules.X * rules.Y);
            // 丸めなどで格子の体積より多く入った水は、次のステップで押し出す。
            var excess = cells[i].Mass - cells[i].Room;
            if (excess < T.Zero && !(solids.Shaped == 1 && IsInside(cells, rules, x, y, z)))
                excess = T.Zero;
            // 急に押し出すと水がはじけるので、流れの速さに見合う分ずつにする。固体に狭められた格子では、開いた面が狭い分だけ減らす。
            var limit = most;
            if (cells[i].Room < T.One)
            {
                var open = T.Zero;
                for (var k = 0; k < 6; k++)
                    open += Area(solids, rules, x, y, z, k / 2, k % 2);
                limit *= open / TReal.From(6);
            }
            var source = T.Max(-limit, T.Min(limit, excess * rate));
            // 固体どうしのすき間に挟まれた水は逃げ道が狭く、決まった速さで押し出すと、いくらでも高い圧力がかかる。
            // 流れが実際に出せる圧力 strongest に近づくほど、押し出すのを遅らせる。残った分は、次のステップに回す。
            if (source != T.Zero && strongest > T.Zero)
                links.Diagonal[i] += T.Max(source, -source) / strongest;
            r[i] = source - Divergence(faces, rules, solids, x, y, z) - Image(links, p, rules, i);
            if (solids.Soft == 1)
                r[i] -= Carried(solids, rules, x, y, z);
            if (solids.Count > 0)
            {
                for (var k = 0; k < 2; k++)
                {
                    var (side, body) = Share(solids.Gaps[i], k);
                    r[i] -= Vec3<T>.Dot(side, SolidVelocity(solids, rules, body, x, y, z)) + Vec3<T>.Dot(side, Turned(replies[body], Arm(solids, rules, body, x, y, z)));
                }
            }
        }
    }

    /// <summary>隣がすべて、水で満ちているか塞がれている格子か。固体が通った後のわずかなすき間は、水で埋める。</summary>
    private static bool IsInside(ArrayView<WaterCell<T>> cells, WaterRules<T> rules, int x, int y, int z)
    {
        for (var k = 0; k < 6; k++)
        {
            var at = Neighbor(rules, x, y, z, k / 2, k % 2 * 2 - 1);
            if (at >= 0 && cells[at].Room > T.Zero && cells[at].Fill < TReal.From(0.9))
                return false;
        }
        return true;
    }

    private static void ApplyBlock(Index1D block, WaterSpan size, WaterRules<T> rules, WaterSolids<T> solids, WaterLinks<T> links, ArrayView<WaterPush<T>> replies, ArrayView<T> r, ArrayView<T> d, ArrayView<T> q, ArrayView<T> sums)
    {
        var rate = T.Zero;
        var head = size.First(block);
        var (sum, end) = (T.Zero, IntrinsicMath.Min(head + size.Size, d.IntLength));
        for (var i = head; i < end; i++)
        {
            q[i] = T.Zero;
            if (links.Diagonal[i] <= T.Zero)
                continue;
            q[i] = Image(links, d, rules, i);
            if (solids.Count > 0 && solids.Gaps[i].Distance < TReal.From(2))
            {
                int x = i % rules.X, y = i / rules.X % rules.Y, z = i / (rules.X * rules.Y);
                for (var k = 0; k < 2; k++)
                {
                    var (side, body) = Share(solids.Gaps[i], k);
                    q[i] += Vec3<T>.Dot(side, Turned(replies[body], Arm(solids, rules, body, x, y, z)));
                }
            }
            sum += q[i] * d[i];
            rate += r[i] * d[i];
        }
        sums[block] = rate;
        sums[(int)sums.Length / 2 + block.X] = sum;
    }

    // ---- 固体 ----

    /// <summary>圧力 p が固体を押す力積を、区画ごとに足し合わせる。</summary>
    private static void PressBlock(Index1D block, WaterSpan size, WaterRules<T> rules, WaterSolids<T> solids, ArrayView<WaterCell<T>> cells, ArrayView<T> p, ArrayView<WaterPush<T>> pushes)
    {
        for (var b = 0; b < solids.Count; b++)
            pushes[block * solids.Count + b] = new();
        var head = size.First(block);
        var end = IntrinsicMath.Min(head + size.Size, cells.IntLength);
        for (var i = head; i < end; i++)
        {
            if (solids.Gaps[i].Distance > TReal.From(2) || !IsWet(cells[i]) && (solids.Aired == 0 || p[i] == T.Zero))
                continue;
            int x = i % rules.X, y = i / rules.X % rules.Y, z = i / (rules.X * rules.Y);
            for (var k = 0; k < 2; k++)
            {
                var (side, body) = Share(solids.Gaps[i], k);
                if (Vec3<T>.Dot(side, side) > T.Zero)
                    Add(pushes, block * solids.Count + body, side * p[i], Arm(solids, rules, body, x, y, z));
            }
        }
    }

    /// <summary>格子の中心と固体の表面の、深さの違いによる水圧の差が、固体を押す力積。これが無いと、浮く物の深さが格子の半分までずれる。</summary>
    private static void BuoyBlock(Index1D block, WaterSpan size, WaterRules<T> rules, WaterSolids<T> solids, T dt, ArrayView<WaterCell<T>> cells, ArrayView<WaterPush<T>> pushes)
    {
        for (var b = 0; b < solids.Count; b++)
            pushes[block * solids.Count + b] = new();
        var head = size.First(block);
        var end = IntrinsicMath.Min(head + size.Size, cells.IntLength);
        for (var i = head; i < end; i++)
        {
            if (!IsWater(cells[i]))
                continue;
            int x = i % rules.X, y = i / rules.X % rules.Y, z = i / (rules.X * rules.Y);
            var gap = solids.Gaps[i];
            if (Vec3<T>.Dot(gap.Side, gap.Side) <= TReal.From(1e-6) && Vec3<T>.Dot(gap.Rest, gap.Rest) <= TReal.From(1e-6))
                continue;
            // 格子の中心から測った深さを固体の表面で積分した値は、発散定理により、体積と両側の面の面積だけで決まる。
            var (push, rest) = (new Vec3<T>(), new Vec3<T>());
            for (var axis = 0; axis < 3; axis++)
            {
                var (weight, other) = (Component(rules.Acceleration, axis) * dt * (T.One + Swelling(rules, cells[i], cells[i])), Component(gap.RestHead, axis));
                push += Unit(axis) * (weight * (cells[i].Room - Component(gap.Lower + gap.Upper, axis) * TReal.From(0.5) - other));
                rest += Unit(axis) * (weight * other);
            }
            Add(pushes, block * solids.Count + gap.Body, push, Arm(solids, rules, gap.Body, x, y, z));
            Add(pushes, block * solids.Count + gap.Other, rest, Arm(solids, rules, gap.Other, x, y, z));
        }
    }

    /// <summary>固体ごとに力積を合計し、それによる速度と角速度の変化を求める。</summary>
    private static void ReplyKernel(Index1D body, int records, int recordStride, int channelStride, int width, WaterSolids<T> solids, ArrayView<T> pushes, ArrayView<WaterPush<T>> replies)
    {
        var sum = new WaterPush<T>();
        var at = body * Parts6;
        sum.Linear = new(Total(pushes, records, recordStride, channelStride, width, at), Total(pushes, records, recordStride, channelStride, width, at + 1), Total(pushes, records, recordStride, channelStride, width, at + 2));
        sum.Angular = new(Total(pushes, records, recordStride, channelStride, width, at + 3), Total(pushes, records, recordStride, channelStride, width, at + 4), Total(pushes, records, recordStride, channelStride, width, at + 5));
        replies[body] = new() { Linear = sum.Linear * solids.Motions[body].Lightness, Angular = solids.Motions[body].Softness * sum.Angular };
    }

    /// <summary>量 channel を、区画（またはまとめた区画）の順に足す。</summary>
    private static T Total(ArrayView<T> pushes, int records, int recordStride, int channelStride, int width, int channel)
    {
        var (total, lost) = (T.Zero, T.Zero);
        for (var k = 0; k < records; k++)
        {
            var at = k * recordStride + channel * channelStride;
            total += pushes[at];
            if (width == 2)
                lost += pushes[at + 1];
        }
        return total + lost;
    }

    /// <summary>固体の今の位置から、格子ごとに塞がれていない部分を求める。</summary>
    /// <param name="only">1 なら、動かない固体だけを調べる。0 なら、動く固体から離れた格子では、前に動かない固体だけで求めた値を使う。</param>
    private static void CarveBlock(Index1D block, WaterSpan size, WaterRules<T> rules, WaterSolids<T> solids, int only)
    {
        var head = size.First(block);
        var end = IntrinsicMath.Min(head + size.Size, solids.Gaps.IntLength);
        for (var i = head; i < end; i++)
        {
            int x = i % rules.X, y = i / rules.X % rules.Y, z = i / (rules.X * rules.Y);
            var half = TReal.From(0.5);
            var center = new Vec3<T>(TReal.From(x) + half, TReal.From(y) + half, TReal.From(z) + half);
            // 格子に届きうる固体だけを、細かく調べる。63 番目より後は、いつも調べる。
            var (distance, body, near) = (TReal.From(1e6), 0, 0L);
            for (var b = 0; b < solids.Count; b++)
            {
                if (solids.Motions[b].Moves == only)
                    continue;
                var d = Look(solids, solids.Motions[b], Apart(rules, center - solids.Motions[b].Center));
                if (d < distance)
                    (distance, body) = (d, b);
                if (d < TReal.From(2))
                    near |= 1L << IntrinsicMath.Min(b, 63);
            }
            if (only == 0)
            {
                if (near == 0)
                {
                    solids.Gaps[i] = solids.Still[i];
                    continue;
                }
                for (var b = 0; b < solids.Count; b++)
                {
                    if (solids.Motions[b].Moves == 1)
                        continue;
                    var d = Look(solids, solids.Motions[b], Apart(rules, center - solids.Motions[b].Center));
                    if (d < distance)
                        (distance, body) = (d, b);
                    if (d < TReal.From(2))
                        near |= 1L << IntrinsicMath.Min(b, 63);
                }
            }
            var gap = new WaterGap<T> { Volume = T.One, Lower = new(T.One, T.One, T.One), Upper = new(T.One, T.One, T.One), Distance = distance, Body = body };
            if (distance <= -T.One)
                gap = new() { Distance = distance, Body = body };
            else if (distance < T.One)
            {
                var volume = T.Zero;
                for (var k = 0; k < Parts; k++)
                    volume += Opening(solids, rules, near, center + Unit(2) * (Part(k) - half), 0, 1);
                gap.Volume = volume / TReal.From(Parts);
                if (gap.Volume < TReal.From(0.02))
                    gap.Volume = T.Zero;
                gap.Lower = new(Opening(solids, rules, near, center - Unit(0) * half, 1, 2), Opening(solids, rules, near, center - Unit(1) * half, 2, 0), Opening(solids, rules, near, center - Unit(2) * half, 0, 1));
                gap.Upper = new(Opening(solids, rules, near, center + Unit(0) * half, 1, 2), Opening(solids, rules, near, center + Unit(1) * half, 2, 0), Opening(solids, rules, near, center + Unit(2) * half, 0, 1));
                if (only == 0)
                    Separate(ref gap, solids, rules, center);
            }
            solids.Gaps[i] = gap;
        }
    }

    /// <summary>格子の中に動く固体ともう1つの固体がある時に、それぞれの表面の分を分ける。</summary>
    private static void Separate(ref WaterGap<T> gap, WaterSolids<T> solids, WaterRules<T> rules, Vec3<T> center)
    {
        var (nearest, other, half) = (T.One, -1, TReal.From(0.5));
        for (var b = 0; b < IntrinsicMath.Min(solids.Count, 63); b++)
        {
            if (b == gap.Body || solids.Motions[b].Moves + solids.Motions[gap.Body].Moves == 0)
                continue;
            var d = Look(solids, solids.Motions[b], Apart(rules, center - solids.Motions[b].Center));
            if (d < nearest)
                (nearest, other) = (d, b);
        }
        if (other < 0)
            return;
        var (alone, volume) = (1L << other, T.Zero);
        for (var k = 0; k < Parts; k++)
            volume += Opening(solids, rules, alone, center + Unit(2) * (Part(k) - half), 0, 1);
        volume /= TReal.From(Parts);
        var lower = new Vec3<T>(Opening(solids, rules, alone, center - Unit(0) * half, 1, 2), Opening(solids, rules, alone, center - Unit(1) * half, 2, 0), Opening(solids, rules, alone, center - Unit(2) * half, 0, 1));
        var upper = new Vec3<T>(Opening(solids, rules, alone, center + Unit(0) * half, 1, 2), Opening(solids, rules, alone, center + Unit(1) * half, 2, 0), Opening(solids, rules, alone, center + Unit(2) * half, 0, 1));
        gap.Other = other;
        gap.Rest = lower + upper * -T.One;
        gap.RestHead = new Vec3<T>(volume, volume, volume) + (lower + upper) * -half;
    }

    /// <summary>格子の中の固体の番号と、その固体の表面の分の Side。</summary>
    private static (Vec3<T> Side, int Body) Share(WaterGap<T> gap, int k) => k == 0 ? (gap.Side - gap.Rest, gap.Body) : (gap.Rest, gap.Other);

    /// <summary>塞がれた格子との間の面を閉じ、格子の中の固体の表面の面積と向きを求める。</summary>
    private static void SealBlock(Index1D block, WaterSpan size, WaterRules<T> rules, WaterSolids<T> solids)
    {
        var head = size.First(block);
        var end = IntrinsicMath.Min(head + size.Size, solids.Gaps.IntLength);
        for (var i = head; i < end; i++)
        {
            var gap = solids.Gaps[i];
            if (gap.Distance > TReal.From(2))
                continue;
            int x = i % rules.X, y = i / rules.X % rules.Y, z = i / (rules.X * rules.Y);
            for (var axis = 0; axis < 3; axis++)
            {
                int below = Neighbor(rules, x, y, z, axis, -1), above = Neighbor(rules, x, y, z, axis, 1);
                if (gap.Volume == T.Zero || below >= 0 && solids.Gaps[below].Volume == T.Zero)
                    gap.Lower += Unit(axis) * -Component(gap.Lower, axis);
                if (gap.Volume == T.Zero || above >= 0 && solids.Gaps[above].Volume == T.Zero)
                    gap.Upper += Unit(axis) * -Component(gap.Upper, axis);
            }
            gap.Side = gap.Lower + gap.Upper * -T.One;
            ShareMover(ref gap, size, rules, solids, x, y, z);
            solids.Gaps[i] = gap;
        }
    }

    /// <summary>
    /// 動く固体と動かない固体が同じ格子にある時は、動く方の表面の分を、その固体だけがある時の形から求め、残りを動かない方に渡す。
    /// 面は、隣が動く固体に塞がれている時だけ閉じる。動かない固体の側の面まで閉じると、底に置いた物の下の面が圧力を受けず、
    /// 浮力が格子の切り方で 2 割近く足りなくなる。
    /// </summary>
    private static void ShareMover(ref WaterGap<T> gap, WaterSpan size, WaterRules<T> rules, WaterSolids<T> solids, int x, int y, int z)
    {
        if (Vec3<T>.Dot(gap.Rest, gap.Rest) == T.Zero && Vec3<T>.Dot(gap.RestHead, gap.RestHead) == T.Zero)
            return;
        var (first, second) = (solids.Motions[gap.Body].Moves == 1, solids.Motions[gap.Other].Moves == 1);
        if (first == second || (first ? gap.Body : gap.Other) >= 63)
            return;
        var mover = first ? gap.Body : gap.Other;
        var (alone, half, volume) = (1L << mover, TReal.From(0.5), T.Zero);
        var center = new Vec3<T>(TReal.From(x) + half, TReal.From(y) + half, TReal.From(z) + half);
        for (var k = 0; k < Parts; k++)
            volume += Opening(solids, rules, alone, center + Unit(2) * (Part(k) - half), 0, 1);
        volume /= TReal.From(Parts);
        var (lower, upper) = (new Vec3<T>(), new Vec3<T>());
        for (var axis = 0; axis < 3; axis++)
        {
            int u = (axis + 1) % 3, v = (axis + 2) % 3;
            int below = Neighbor(rules, x, y, z, axis, -1), above = Neighbor(rules, x, y, z, axis, 1);
            // 隣の Volume と Body は、この計算では書き換わらない。
            if (below < 0 || solids.Gaps[below].Volume > T.Zero || solids.Gaps[below].Body != mover)
                lower += Unit(axis) * Opening(solids, rules, alone, center - Unit(axis) * half, u, v);
            if (above < 0 || solids.Gaps[above].Volume > T.Zero || solids.Gaps[above].Body != mover)
                upper += Unit(axis) * Opening(solids, rules, alone, center + Unit(axis) * half, u, v);
        }
        var side = lower + upper * -T.One;
        var head = new Vec3<T>(volume, volume, volume) + (lower + upper) * -half;
        gap.Rest = first ? gap.Side + side * -T.One : side;
        gap.RestHead = first ? new Vec3<T>(gap.Volume, gap.Volume, gap.Volume) + (gap.Lower + gap.Upper) * -half + head * -T.One : head;
    }

    /// <summary>面や体積のうち固体の外にある割合を求める時に、1辺を分ける数。</summary>
    private const int Parts = 4;
    /// <summary>触れ合う固体の間に残すすき間。格子の幅を1とする。</summary>
    private const double Film = 0.06;
    /// <summary>動かない固体どうしの継ぎ目とみなす、すき間の半分。距離の表の、角でのずれ（間隔 1/2 の 1/4 ほど）より大きくする。格子の幅を1とする。</summary>
    private const double Seam = 0.15;

    private static T Part(int k) => (TReal.From(k) + TReal.From(0.5)) / TReal.From(Parts);

    /// <summary>middle を中心とし、軸 u と v に沿う一辺1の正方形のうち、固体の外にある割合。</summary>
    private static T Opening(WaterSolids<T> solids, WaterRules<T> rules, long near, Vec3<T> middle, int u, int v)
    {
        var (sum, half) = (T.Zero, TReal.From(0.5));
        for (var k = 0; k < Parts * Parts; k++)
        {
            sum += T.One - Closed(solids, rules, near, middle + Unit(u) * (Part(k % Parts) - half) + Unit(v) * (Part(k / Parts) - half));
        }
        return sum / TReal.From(Parts * Parts);
    }

    /// <summary>near に印のある固体が、p を中心とする小さな正方形のうち塞ぐ割合。p は格子の幅を1とした位置。</summary>
    private static T Closed(WaterSolids<T> solids, WaterRules<T> rules, long near, Vec3<T> p)
    {
        var far = TReal.From(1e6);
        var (still, next, first, second) = (far, far, far, far);
        for (var b = 0; b < solids.Count; b++)
        {
            if ((near >> IntrinsicMath.Min(b, 63) & 1) == 0)
                continue;
            var d = Look(solids, solids.Motions[b], Apart(rules, p - solids.Motions[b].Center));
            if (solids.Motions[b].Free == 0)
                (still, next) = d < still ? (d, still) : (still, T.Min(next, d));
            else
                (first, second) = d < first ? (d, first) : (first, T.Min(second, d));
        }
        // 触れ合う固体の表面にも、実際にはわずかなすき間があり、水が入り込んで圧力を伝える。これが無いと、底に置いた物が浮かない。
        var between = first + T.Min(still, second);
        var widen = between > TReal.From(-0.5) ? T.Max(T.Zero, TReal.From(Film) - between) * TReal.From(0.5) : T.Zero;
        // 水槽の床と壁や仕切りのように、水に押されて動くことのない固体どうしが触れ合う所には、すき間を残さない。両側が塞ぐ分を足すと、継ぎ目がちょうど閉じる。
        // 距離の表は、物体の角の近くで少しずれる。その分だけ開いて残ると、継ぎ目の中の水が速く流れ続けるので、広げて閉じる。
        var join = still + next < TReal.From(2 * Seam) ? TReal.From(-Seam) : T.Zero;
        return T.Max(Covered(first + widen), T.Min(T.One, Covered(still + widen + join) + Covered(next + widen + join)));
    }

    /// <summary>表面までの距離が d の時に、小さな正方形のうち塞がれる割合。表面が横切る分をなめらかに数える。</summary>
    private static T Covered(T d) => T.Min(T.One, T.Max(T.Zero, TReal.From(0.5) - d * TReal.From(Parts)));

    /// <summary>距離の表を3方向に補間する。表の外では、表の端からの距離を足す。</summary>
    private static T Look(WaterSolids<T> solids, WaterMotion<T> m, Vec3<T> apart)
    {
        var local = m.Rotation.Transposed() * apart;
        var at = (local - m.Corner) * (T.One / m.Spacing);
        var inside = new Vec3<T>(Limit(at.X, m.X), Limit(at.Y, m.Y), Limit(at.Z, m.Z));
        var beyond = (at - inside) * m.Spacing;
        int x = IntrinsicMath.Min(TReal.ToInt(inside.X), m.X - 2), y = IntrinsicMath.Min(TReal.ToInt(inside.Y), m.Y - 2), z = IntrinsicMath.Min(TReal.ToInt(inside.Z), m.Z - 2);
        T fx = inside.X - TReal.From(x), fy = inside.Y - TReal.From(y), fz = inside.Z - TReal.From(z);
        var sum = T.Zero;
        for (var k = 0; k < 8; k++)
        {
            int i = k & 1, j = k >> 1 & 1, l = k >> 2;
            sum += solids.Distances[m.Start + ((z + l) * m.Y + y + j) * m.X + x + i] * (i == 1 ? fx : T.One - fx) * (j == 1 ? fy : T.One - fy) * (l == 1 ? fz : T.One - fz);
        }
        return sum + TReal.Sqrt(Vec3<T>.Dot(beyond, beyond));
    }

    private static T Limit(T at, int size) => T.Min(T.Max(at, T.Zero), TReal.From(size - 1));

    /// <summary>反対側とつながる方向では、近い側の像までのずれにする。</summary>
    private static Vec3<T> Apart(WaterRules<T> rules, Vec3<T> d) => new(Apart(d.X, rules.X, rules.EdgeX), Apart(d.Y, rules.Y, rules.EdgeY), Apart(d.Z, rules.Z, rules.EdgeZ));

    private static T Apart(T d, int size, FluidEdge edge)
    {
        if (edge != FluidEdge.Periodic)
            return d;
        var (whole, half) = (TReal.From(size), TReal.From(size * 0.5));
        return d > half ? d - whole : d < -half ? d + whole : d;
    }

    /// <summary>塞がれた格子に残った水を、最も開けた隣の格子へ移す。</summary>
    private static void EvictBlock(Index1D block, WaterSpan size, WaterRules<T> rules, WaterSolids<T> solids, ArrayView<WaterState<T>> from, ArrayView<WaterState<T>> to)
    {
        var head = size.First(block);
        var end = IntrinsicMath.Min(head + size.Size, from.IntLength);
        for (var i = head; i < end; i++)
        {
            var q = Shelter(rules, solids, i) == i ? from[i] : new WaterState<T>();
            if (solids.Gaps[i].Volume > T.Zero && solids.Gaps[i].Distance < TReal.From(3))
                for (var k = 0; k < 27; k++)
                {
                    var at = Around(rules, i, k);
                    if (at >= 0 && at != i && from[at].Mass > T.Zero && solids.Gaps[at].Volume == T.Zero && Shelter(rules, solids, at) == i)
                        q = Added(q, from[at], T.One);
                }
            to[i] = q;
        }
    }

    /// <summary>格子 i の水が移る先。塞がれていないか、周りがすべて塞がれていれば i。</summary>
    private static int Shelter(WaterRules<T> rules, WaterSolids<T> solids, int i)
    {
        if (solids.Gaps[i].Volume > T.Zero)
            return i;
        var (best, most) = (i, TReal.From(-1e6));
        for (var k = 0; k < 27; k++)
        {
            var at = Around(rules, i, k);
            if (at >= 0 && solids.Gaps[at].Volume > T.Zero && solids.Gaps[at].Distance > most)
                (best, most) = (at, solids.Gaps[at].Distance);
        }
        return best;
    }

    /// <summary>格子 i を囲む27格子のうち k 番目。壁の向こうは −1。</summary>
    private static int Around(WaterRules<T> rules, int i, int k)
    {
        int x = i % rules.X, y = i / rules.X % rules.Y, z = i / (rules.X * rules.Y);
        var at = Neighbor(rules, x, y, z, 0, k % 3 - 1);
        if (at >= 0)
            at = Neighbor(rules, at % rules.X, y, z, 1, k / 3 % 3 - 1);
        return at < 0 ? -1 : Neighbor(rules, at % rules.X, at / rules.X % rules.Y, z, 2, k / 9 - 1);
    }

    private static T Room(WaterSolids<T> solids, int i) => solids.Shaped == 0 ? T.One : solids.Gaps[i].Volume;

    /// <summary>axis に垂直な下側（side = 0）か上側（side = 1）の面のうち、塞がれていない面積。</summary>
    private static T Area(WaterSolids<T> solids, WaterRules<T> rules, int x, int y, int z, int axis, int side)
    {
        if (solids.Shaped == 0)
            return T.One;
        var i = rules.Index(x, y, z);
        return Component(side == 0 ? solids.Gaps[i].Lower : solids.Gaps[i].Upper, axis);
    }

    /// <summary>格子の中の固体の表面の面積 × 水から固体へ向かう単位法線。閉じた形なので、6面の差から決まる。</summary>
    private static Vec3<T> Side(WaterSolids<T> solids, WaterRules<T> rules, int x, int y, int z) => solids.Shaped == 0 ? new() : solids.Gaps[rules.Index(x, y, z)].Side;

    /// <summary>固体の重心から見た、格子の中心の位置。</summary>
    private static Vec3<T> Arm(WaterSolids<T> solids, WaterRules<T> rules, int body, int x, int y, int z)
    {
        var half = TReal.From(0.5);
        return Apart(rules, new Vec3<T>(TReal.From(x) + half, TReal.From(y) + half, TReal.From(z) + half) - solids.Motions[body].Center);
    }

    private static Vec3<T> SolidVelocity(WaterSolids<T> solids, WaterRules<T> rules, int body, int x, int y, int z) =>
        solids.Motions[body].Velocity + Vec3<T>.Cross(solids.Motions[body].Angular, Arm(solids, rules, body, x, y, z));

    private static Vec3<T> Turned(WaterPush<T> change, Vec3<T> arm) => change.Linear + Vec3<T>.Cross(change.Angular, arm);

    /// <summary>探す向きを直し、解と残りを step だけ進め、残りの大きさを合計する。step が 0 なら、残りの大きさだけを求める。</summary>
    private static void DescendBlock(Index1D block, WaterSpan size, WaterLinks<T> links, T step, T keep, WaterSearch<T> at, ArrayView<T> sums)
    {
        var head = size.First(block);
        var (sum, end) = (T.Zero, IntrinsicMath.Min(head + size.Size, at.Solution.IntLength));
        for (var i = head; i < end; i++)
        {
            if (links.Diagonal[i] <= T.Zero)
            {
                at.Shaped[i] = T.Zero;
                continue;
            }
            if (step != T.Zero)
            {
                // keep が 0 の時は、前に解いた時の値が残っているので、使わない。
                at.Direction[i] = keep == T.Zero ? at.Shaped[i] : at.Shaped[i] + at.Direction[i] * keep;
                at.Sweep[i] = keep == T.Zero ? at.Image[i] : at.Image[i] + at.Sweep[i] * keep;
                at.Solution[i] += at.Direction[i] * step;
                at.Residual[i] -= at.Sweep[i] * step;
            }
            at.Shaped[i] = at.Residual[i] / links.Diagonal[i];
            sum += at.Residual[i] * at.Shaped[i];
        }
        sums[block] = sum;
    }

    /// <summary>水のある格子の値を合計する。counting が 1 なら、格子の数を数える。</summary>
    private static void GatherBlock(Index1D block, WaterSpan size, int counting, ArrayView<WaterCell<T>> cells, ArrayView<T> r, ArrayView<T> sums)
    {
        var head = size.First(block);
        var (sum, end) = (T.Zero, IntrinsicMath.Min(head + size.Size, r.IntLength));
        for (var i = head; i < end; i++)
            if (IsWet(cells[i]))
                sum += counting == 1 ? T.One : r[i];
        sums[block] = sum;
    }

    private static void ShiftBlock(Index1D block, WaterSpan size, T by, ArrayView<WaterCell<T>> cells, ArrayView<T> r)
    {
        var head = size.First(block);
        var end = IntrinsicMath.Min(head + size.Size, r.IntLength);
        for (var i = head; i < end; i++)
            if (IsWet(cells[i]))
                r[i] += by;
    }

    private static void CorrectBlock(Index1D block, WaterSpan size, WaterRules<T> rules, WaterSolids<T> solids, T dt, ArrayView<WaterCell<T>> cells, ArrayView<T> p, ArrayView<Vec3<T>> velocity, ArrayView<Vec3<T>> faces, ArrayView<WaterState<T>> to)
    {
        var head = size.First(block);
        var end = IntrinsicMath.Min(head + size.Size, cells.IntLength);
        for (var i = head; i < end; i++)
            CorrectKernel(i, rules, solids, dt, cells, p, velocity, faces, to);
    }

    /// <summary>圧力の差で、面と格子の速度を直す。格子の速度は、両側の面が受けた変化を、面の塞がれていない面積で重みを付けて平均した分だけ変える。</summary>
    /// <remarks>重みを付けないと、すき間が急に広がる所で、水のエネルギーが増え続ける。</remarks>
    private static void CorrectKernel(int i, WaterRules<T> rules, WaterSolids<T> solids, T dt, ArrayView<WaterCell<T>> cells, ArrayView<T> p, ArrayView<Vec3<T>> velocity, ArrayView<Vec3<T>> faces, ArrayView<WaterState<T>> to)
    {
        int x = i % rules.X, y = i / rules.X % rules.Y, z = i / (rules.X * rules.Y);
        // 水が無く、下側の面の相手も圧力を持たない格子は、面の速度が変わらず、空のままになる。
        if (cells[i].Mass == T.Zero && !IsWet(cells[i]) && !IsWetAt(cells, rules, x, y, z, 0) && !IsWetAt(cells, rules, x, y, z, 1) && !IsWetAt(cells, rules, x, y, z, 2))
        {
            to[i] = new();
            return;
        }
        var own = Swelling(rules, cells[i], cells[i]);
        var (f, v) = (faces[i], velocity[i] + rules.Acceleration * (dt * (T.One + own)));
        var wet = IsWet(cells[i]);
        for (var axis = 0; axis < 3; axis++)
        {
            if (rules.IsFlat(axis))
                continue;
            var fall = Component(rules.Acceleration, axis) * dt;
            var (sum, count, closed) = (T.Zero, T.Zero, 0);
            for (var side = 0; side < 2; side++)
            {
                var at = Neighbor(rules, x, y, z, axis, side * 2 - 1);
                var area = Area(solids, rules, x, y, z, axis, side);
                if (area == T.Zero)
                {
                    closed++;
                    continue;
                }
                if (at < 0)
                {
                    // 壁は、壁に向かう力を打ち消す。水が少ない格子では、壁から離れる力は打ち消さない。
                    if (!wet && fall * TReal.From(side * 2 - 1) <= T.Zero)
                        continue;
                    sum -= fall * (T.One + own) * area;
                    count += area;
                    continue;
                }
                var other = IsWet(cells[at]);
                if (!wet && !other)
                    continue;
                var change = Grip(Full(cells[i]), Full(cells[at])) * ((wet || solids.Aired == 1 ? p[i] : T.Zero) - (other || solids.Aired == 1 ? p[at] : T.Zero)) * TReal.From(side * 2 - 1);
                if (side == 0)
                    f += Unit(axis) * change;
                // 面の重さは、両側の格子の平均。格子の重さとの差を、圧力の分に加える。
                sum += (change + fall * (Swelling(rules, cells[i], cells[at]) - own)) * area;
                count += area;
            }
            if (count > T.Zero)
                v += Unit(axis) * (sum / count);
            else if (closed == 2 && solids.Count > 0)
                // 両側を固体に挟まれた水は、固体と一緒に動く。
                v += Unit(axis) * Component(SolidVelocity(solids, rules, solids.Gaps[i].Body, x, y, z) - v, axis);
            // 壁に向かって進む水は、壁で止まる。
            var along = Component(v, axis);
            if (!wet && (along < T.Zero && Neighbor(rules, x, y, z, axis, -1) < 0 || along > T.Zero && Neighbor(rules, x, y, z, axis, 1) < 0))
                v += Unit(axis) * -along;
        }
        faces[i] = f;
        to[i] = new() { Mass = cells[i].Mass, Momentum = v * cells[i].Mass, Heat = cells[i].Warmth * cells[i].Mass };
    }

    private static void FastestBlock(Index1D block, WaterSpan size, WaterRules<T> rules, ArrayView<WaterCell<T>> cells, ArrayView<Vec3<T>> faces, ArrayView<T> most)
    {
        var head = size.First(block);
        var (max, end) = (T.Zero, IntrinsicMath.Min(head + size.Size, faces.IntLength));
        for (var i = head; i < end; i++)
        {
            // 両側に水が無い面は、何も運ばない。残っている古い速さで、時間の刻みを短くしない。
            int x = i % rules.X, y = i / rules.X % rules.Y, z = i / (rules.X * rules.Y);
            var sum = T.Zero;
            for (var axis = 0; axis < 3; axis++)
                if (cells[i].Mass > T.Zero || IsWet(cells[i]) || IsWetAt(cells, rules, x, y, z, axis))
                    sum += T.Abs(Component(faces[i], axis));
            max = T.Max(max, sum);
        }
        most[block] = max;
    }

    // ---- 格子 ----

    private static T Divergence(ArrayView<Vec3<T>> faces, WaterRules<T> rules, WaterSolids<T> solids, int x, int y, int z)
    {
        var sum = T.Zero;
        for (var axis = 0; axis < 3; axis++)
            sum += Flow(faces, rules, solids, x, y, z, axis, 1) - Flow(faces, rules, solids, x, y, z, axis, 0);
        return sum;
    }

    /// <summary>下側（side = 0）か上側（side = 1）の面を、単位時間に通る水の体積。</summary>
    private static T Flow(ArrayView<Vec3<T>> faces, WaterRules<T> rules, WaterSolids<T> solids, int x, int y, int z, int axis, int side) =>
        FaceSpeed(faces, rules, x, y, z, axis, side) * Area(solids, rules, x, y, z, axis, side);

    /// <summary>axis の方向に offset だけ離れた格子の、下側の面の速度。壁では 0。</summary>
    private static T FaceSpeed(ArrayView<Vec3<T>> faces, WaterRules<T> rules, int x, int y, int z, int axis, int offset)
    {
        var at = Neighbor(rules, x, y, z, axis, offset);
        return at < 0 ? T.Zero : Component(faces[at], axis);
    }

    /// <summary>axis の方向に offset だけ離れた格子の番号。壁の向こうは −1。</summary>
    private static int Neighbor(WaterRules<T> rules, int x, int y, int z, int axis, int offset)
    {
        int at = (axis == 0 ? x : axis == 1 ? y : z) + offset, size = rules.Size(axis);
        if (rules.Edge(axis) == FluidEdge.Periodic)
            at = (at + 2 * size) % size;
        if (at < 0 || at >= size)
            return -1;
        return axis == 0 ? rules.Index(at, y, z) : axis == 1 ? rules.Index(x, at, z) : rules.Index(x, y, at);
    }

    private static Vec3<T> Unit(int axis) => new(axis == 0 ? T.One : T.Zero, axis == 1 ? T.One : T.Zero, axis == 2 ? T.One : T.Zero);
    private static T Component(Vec3<T> v, int axis) => axis == 0 ? v.X : axis == 1 ? v.Y : v.Z;
}
