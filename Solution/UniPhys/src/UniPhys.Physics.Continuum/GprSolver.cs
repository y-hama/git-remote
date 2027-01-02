using System.Numerics;
using UniPhys.Compute;
using ILGPU;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>1つの物体が1つの格子に持つ量。単位は ContinuumUnits を1とし、格子の体積あたりで表す。</summary>
public struct GprState<T> where T : unmanaged, INumber<T>
{
    /// <summary>格子の中の物体の質量。物体が無ければ 0。</summary>
    public T Mass;
    public Vec3<T> Momentum;
    public T Energy;
    /// <summary>質量 ×（変形していない状態への写像の勾配 A − I）。引いたまま持つと、小さな変形が FP32 の丸めで失われない。</summary>
    public Mat3<T> Distortion;
    /// <summary>質量 × 相当塑性ひずみ。</summary>
    public T Plastic;
    /// <summary>塑性変形で失われ、まだ熱として数えていないエネルギー。</summary>
    public T Released;
    /// <summary>質量 × これまでで最も大きかった、引っ張りのひずみ（最大主応力 ÷ ヤング率）。ひびの進みを表す。</summary>
    public T Crack;
    /// <summary>質量 ×（温度によるヤング率の倍率 − 1）と、質量 ×（降伏応力の倍率 − 1）。物質と一緒に運ぶ。0 なら倍率は 1。</summary>
    public T Stiff, Weak;

    public static GprState<T> operator +(GprState<T> a, GprState<T> b) => new()
    {
        Mass = a.Mass + b.Mass, Momentum = a.Momentum + b.Momentum, Energy = a.Energy + b.Energy, Distortion = a.Distortion + b.Distortion,
        Plastic = a.Plastic + b.Plastic, Released = a.Released + b.Released, Crack = a.Crack + b.Crack,
        Stiff = a.Stiff + b.Stiff, Weak = a.Weak + b.Weak,
    };

    public static GprState<T> operator *(GprState<T> a, T s) => new()
    {
        Mass = a.Mass * s, Momentum = a.Momentum * s, Energy = a.Energy * s, Distortion = a.Distortion * s,
        Plastic = a.Plastic * s, Released = a.Released * s, Crack = a.Crack * s,
        Stiff = a.Stiff * s, Weak = a.Weak * s,
    };
}

public struct GprMaterial<T> where T : unmanaged, INumber<T>
{
    /// <summary>変形していない時の密度、体積弾性率、横波の速さの2乗、縦波と横波の速さ。</summary>
    public T Density, Bulk, ShearSpeed2, LongitudinalSpeed, ShearSpeed;
    /// <summary>降伏応力、硬化係数、硬化が止まる降伏応力。降伏応力が 0 なら弾性体。</summary>
    public T Yield, Hardening, Limit;
    /// <summary>
    /// ヤング率。引っ張りのひずみが Onset を超えるとひびが進み、Final で切れる。塑性ひずみが Ductile を超えてから Span 増えると切れる。
    /// Onset が 0 なら割れない。Final と Span は、格子1つの幅で破壊エネルギーを使い切るように決める。
    /// </summary>
    public T Young, Onset, Final, Ductile, Span;

    /// <summary>温度でヤング率が 1 + stiff 倍、降伏応力が 1 + weak 倍になった材料。波の速さは、ヤング率の倍率の平方根で変わる。</summary>
    public readonly GprMaterial<T> Softened<TReal>(T stiff, T weak) where TReal : struct, IReal<T>
    {
        var result = this;
        if (stiff == T.Zero && weak == T.Zero)
            return result;
        var (hard, strong) = (T.One + stiff, T.One + weak);
        var root = TReal.Sqrt(hard);
        result.Bulk *= hard;
        result.ShearSpeed2 *= hard;
        result.Young *= hard;
        result.LongitudinalSpeed *= root;
        result.ShearSpeed *= root;
        result.Yield *= strong;
        result.Hardening *= strong;
        result.Limit *= strong;
        return result;
    }
}

public struct GprGrid
{
    public int X, Y, Z;
    public Edge EdgeX, EdgeY, EdgeZ;

    public readonly int Cells => X * Y * Z;
    public readonly bool IsMirrored(int axis, int at) => at < 0 && (axis == 0 ? EdgeX : axis == 1 ? EdgeY : EdgeZ) == Edge.Mirror;
    public readonly int Index(int x, int y, int z) => (z * Y + y) * X + x;
}

/// <summary>質量で割った量。Mass が 0 なら、その格子に物体は無い。</summary>
public struct GprCell<T> where T : unmanaged, INumber<T>
{
    public T Mass, Energy;
    /// <summary>格子の体積のうち物体が占める割合。質量と変形から決まる。</summary>
    public T Fill;
    /// <summary>表面の外向きの法線。成分の絶対値の和を1とする。表面でない格子では 0。</summary>
    public Vec3<T> Facing;
    /// <summary>格子の中の表面の位置。Facing の各軸を正に折り返した座標で、Facing·x ≤ Cut の側に物体がある。</summary>
    public T Cut;
    /// <summary>格子の中の表面の面積 × 外向きの単位法線。格子の6面のうち物体が占める面積の差から決まる。</summary>
    public Vec3<T> Surface;
    /// <summary>向かい合う、他の物体の表面の面積。接触の力を分け合う重みに使う。</summary>
    public T Opposite;
    /// <summary>他の物体から受ける力と、その仕事率。</summary>
    public Vec3<T> Push;
    /// <summary>Push のうち摩擦の分と、力が表面に働くために生じる、格子の中心のまわりの偶力。</summary>
    public Vec3<T> Drag, Couple;
    public T Power;
    /// <summary>表面の位置での速度と変形。内側の隣との差を延ばして求める。</summary>
    public Vec3<T> EdgeVelocity;
    /// <summary>表面の位置での速度のうち、剛体としての回り方の分だけを延ばしたもの。何にも押されていない表面が使う。</summary>
    public Vec3<T> TurnedVelocity;
    public Mat3<T> EdgeDistortion;
    public Vec3<T> Velocity;
    public Mat3<T> Distortion;
    /// <summary>質量あたりの、相当塑性ひずみと、まだ熱として数えていないエネルギー。</summary>
    public T Plastic, Released, Crack;
    /// <summary>温度によるヤング率と降伏応力の倍率 − 1。</summary>
    public T Stiff, Weak;
    /// <summary>傷みの度合い。0 は無傷、1 は引っ張りとずれを伝えない。</summary>
    public T Damage;
}

/// <summary>1つの格子が、内部の応力と表面の力から受ける変化率。</summary>
public struct GprLoad<T> where T : unmanaged, INumber<T>
{
    public Vec3<T> Force;
    public T Power;
    /// <summary>速度の勾配 × 物体が占める割合。</summary>
    public Mat3<T> Gradient;
    /// <summary>格子の下側の3つの面が、それぞれ面に垂直に動く速度。面の両側に物体が無ければ Unknown。</summary>
    public Vec3<T> Face;
    /// <summary>面の力の組が物体を回そうとする偶力のうち、この格子の分。応力は対称なので、正しくは 0 である。</summary>
    public Vec3<T> Turn;
}

/// <summary>格子の下側の面の1つにかかる力（面積あたり）と、面の速度。</summary>
public struct GprFace<T> where T : unmanaged, INumber<T>
{
    public Vec3<T> Traction, Velocity;
}

/// <summary>1つの格子で、摩擦で出た熱と、触れた相手。</summary>
public struct GprRub<T> where T : unmanaged
{
    public T Heat;
    public int Other;
}

/// <summary>
/// ニュートン極限の GPR 連続体。固体と流体を同じ方程式で表し、変形は A の時間発展から求める。
/// 空間2次精度の有限体積法と、中点法で解く。
/// </summary>
/// <remarks>
/// 真空は質量 0 の格子とする。格子を占める割合は「質量 ÷（変形していない密度 × det A）」で決まるため、割合だけの方程式は要らない。
/// 表面は格子の中の平面で表し、面にかかる力は、物体がつながっている面積の分だけ伝える（埋め込み境界法）。
/// 場は物体ごとに持ち、触れて押し合う面だけで力をやり取りする。摩擦はクーロンの法則に従う。
/// 剛体は硬さ→∞の極限の相手として扱い、形の式から求めた距離で触れているかを決める。
/// </remarks>
public sealed class GprSolver<T, TReal> : IContinuumSolver where T : unmanaged, INumber<T> where TReal : struct, IReal<T>
{
    /// <summary>
    /// 面の両側の応力の差に比例する速度を全部加える、差の大きさ（ずれ弾性率に対する割合、ひずみの差）。
    /// 交互に並ぶ応力（隣の面と逆向き）では rough で、そうでない所（衝突などの解けている勾配）では、10倍の steep で全部加える。
    /// </summary>
    private const double roughStrain = 0.1, steepStrain = 1;
    private readonly Accelerator accelerator;
    /// <summary>
    /// 1回のカーネル呼び出しで解く格子の数。CPU では呼び出しの手間が大きいため、まとめて解く。
    /// 格子ごとの計算は変わらないので、結果は同じになる。
    /// </summary>
    private readonly int blockSize;
    private const int CpuBlockSize = 256;
    private readonly GprGrid grid;
    private readonly ContinuumUnits units;
    private readonly int bodyCount;
    private readonly T step;
    private readonly MemoryBuffer1D<GprMaterial<T>, Stride1D.Dense> materials;
    private readonly GprMaterial<T>[] described;
    private static readonly T severed = TReal.From(0.999);
    private readonly MemoryBuffer1D<GprCell<T>, Stride1D.Dense> cells;
    private readonly Action<Index1D, int, GprGrid, ArrayView<GprMaterial<T>>, ArrayView<GprState<T>>, ArrayView<GprCell<T>>> divide, refresh;
    private readonly Action<Index1D, int, GprGrid, ArrayView<GprCell<T>>> orient, surface, edge;
    private readonly Action<Index1D, int, GprGrid, int, ArrayView<GprCell<T>>> oppose;
    private readonly Action<Index1D, int, GprGrid, Contacts, ArrayView<GprMaterial<T>>, ArrayView<GprCell<T>>, ArrayView<Obstacle<T>>, ArrayView<T>, ArrayView<long>, ArrayView<GprRub<T>>, ArrayView<T>, ArrayView<int>> touch;
    private readonly Action<Index1D, int, GprGrid, ArrayView<GprMaterial<T>>, ArrayView<GprCell<T>>, ArrayView<GprFace<T>>> face;
    private readonly Action<Index1D, int, GprGrid, ArrayView<PullField<T>>, ArrayView<Vec3<T>>, ArrayView<GprMaterial<T>>, ArrayView<GprCell<T>>, ArrayView<GprFace<T>>, ArrayView<GprLoad<T>>> load;
    /// <summary>格子ごと、物体ごとの、外から加える加速度（水の圧力など）。</summary>
    private readonly MemoryBuffer1D<Vec3<T>, Stride1D.Dense> shoves;
    /// <summary>格子ごと、軸ごとの、下側の面。隣り合う2つの格子が同じ面を使うので、1回だけ求めてここに置く。</summary>
    private readonly MemoryBuffer1D<GprFace<T>, Stride1D.Dense> faces;
    private readonly Action<Index1D, int, GprGrid, ArrayView<GprMaterial<T>>, ArrayView<GprCell<T>>, ArrayView<GprState<T>>, ArrayView<GprState<T>>> merge;
    private readonly Action<Index1D, int, GprGrid, int, T, ArrayView<GprCell<T>>, ArrayView<GprLoad<T>>, ArrayView<GprState<T>>, ArrayView<GprState<T>>> advect;
    private readonly MemoryBuffer1D<GprLoad<T>, Stride1D.Dense> loads, shares;
    private readonly Action<Index1D, int, GprGrid, ArrayView<GprCell<T>>, ArrayView<GprLoad<T>>, ArrayView<GprLoad<T>>> share;
    private readonly Action<Index1D, int, GprGrid, T, ArrayView<GprCell<T>>, ArrayView<GprLoad<T>>, ArrayView<GprLoad<T>>, ArrayView<GprState<T>>, ArrayView<GprState<T>>, ArrayView<GprMaterial<T>>> apply;
    private MemoryBuffer1D<GprState<T>, Stride1D.Dense> state;
    private MemoryBuffer1D<GprState<T>, Stride1D.Dense> next, stage;
    private readonly ObstacleBuffer<T, TReal> obstacles;
    /// <summary>格子ごとの、摩擦で出た熱。</summary>
    private readonly MemoryBuffer1D<GprRub<T>, Stride1D.Dense> rubs;
    private readonly MemoryBuffer1D<PullField<T>, Stride1D.Dense> pulls;
    private readonly bool rough;
    /// <summary>物体 × (物体、続けて剛体) の摩擦係数。滑る時の表の後に、静止している時の表が続く。</summary>
    private readonly MemoryBuffer1D<T, Stride1D.Dense> grips;
    /// <summary>格子ごとの、摩擦の力の限界を超えて滑っているか（1）。滑り出すまでは静止摩擦、滑っている間は滑る時の摩擦を使う。</summary>
    private readonly MemoryBuffer1D<int, Stride1D.Dense> sliding;
    private readonly T resting;

    /// <summary>触れ合いを調べる範囲と時刻。</summary>
    /// <param name="Ahead">表面の位置を求めた時からの経過時間。</param>
    /// <param name="Resting">静止しているとみなす横ずれの速さ。剛体の接触と同じ決め方。</param>
    /// <param name="Time">剛体が受けた力積と熱を数える時間。数えない時は 0。</param>
    /// <param name="Solids">剛体の総数。摩擦の表の幅を決める。</param>
    public readonly record struct Contacts(int Bodies, int Obstacles, T Ahead, T Time, int Solids, T Resting);

    /// <param name="courant">最も速い弾性波が1ステップに進む距離。格子の幅を1とする。3方向の流束を同時に足すため、1/3 より小さくする。</param>
    public GprSolver(Accelerator accelerator, ContinuumGrid domain, IReadOnlyList<ContinuumBody> bodies, double courant = 0.33, Vector3D gravity = default, IObstacles? obstacles = null)
        : this(accelerator, domain, [.. bodies.Select(b => b.Material)], ContinuumUnits.For(domain, bodies),
            [.. bodies.SelectMany(b => Fill(b, domain, ContinuumUnits.For(domain, bodies)))], courant, [.. bodies.Select(b => b.Contact)], gravity,
            new(accelerator, ContinuumUnits.For(domain, bodies), obstacles, Vector3D.Zero, new Vector3D(domain.X, domain.Y, domain.Z) * domain.CellSize))
    {
    }

    /// <summary>途中の状態から始める。単位を他のソルバとそろえれば、状態を格子の単位でそのまま移せる。</summary>
    /// <param name="initial">物体ごと、格子ごとの状態。</param>
    /// <param name="contacts">物体ごとの接触の性質。</param>
    /// <param name="gravity">一様な重力加速度 [m/s²]。</param>
    /// <param name="obstacles">触れる相手の剛体。このソルバが破棄する。</param>
    public GprSolver(Accelerator accelerator, ContinuumGrid domain, IReadOnlyList<ElasticMaterial> kinds, ContinuumUnits units, GprState<T>[] initial, double courant,
        IReadOnlyList<ContactRule> contacts, Vector3D gravity, ObstacleBuffer<T, TReal> obstacles)
    {
        if (initial.Length != domain.X * domain.Y * domain.Z * kinds.Count)
            throw new ArgumentException("状態の数が、格子と物体の数に合わない");
        this.accelerator = accelerator;
        blockSize = accelerator.AcceleratorType == AcceleratorType.CPU ? CpuBlockSize : 1;
        grid = new() { X = domain.X, Y = domain.Y, Z = domain.Z, EdgeX = domain.EdgeX, EdgeY = domain.EdgeY, EdgeZ = domain.EdgeZ };
        this.units = units;
        this.obstacles = obstacles;
        pulls = accelerator.Allocate1D(kinds.Select(_ => PullField<T>.From<TReal>(units, gravity)).ToArray());
        rough = contacts.Count(c => c.Friction > 0) > 1;
        // 物体ごとに、他の物体、続けて剛体との摩擦係数を並べる。
        var others = contacts.Concat(obstacles.Contacts).ToArray();
        grips = accelerator.Allocate1D(contacts.SelectMany(a => others.Select(b => TReal.From(a.FrictionWith(b))))
            .Concat(contacts.SelectMany(a => others.Select(b => TReal.From(a.StaticWith(b))))).ToArray());
        bodyCount = kinds.Count;
        TimeStep = courant * units.Time;
        step = TReal.From(courant);
        materials = accelerator.Allocate1D(described = kinds.Select(k => Fractured(new GprMaterial<T>
        {
            Density = TReal.From(k.Density / units.Density),
            Bulk = TReal.From((k.Lambda + k.Shear * 2 / 3) / units.Stress),
            ShearSpeed2 = TReal.From(Math.Pow(k.ShearSpeed / units.Speed, 2)),
            LongitudinalSpeed = TReal.From(k.LongitudinalSpeed / units.Speed),
            ShearSpeed = TReal.From(k.ShearSpeed / units.Speed),
            Yield = TReal.From((k.Plasticity?.Yield ?? 0) / units.Stress),
            Hardening = TReal.From((k.Plasticity?.Hardening ?? 0) / units.Stress),
            Limit = TReal.From((k.Plasticity?.Limit ?? 0) / units.Stress),
        }, k, units)).ToArray());
        Yields = kinds.Any(k => k.Plasticity is not null || k.Fracture is not null);

        state = accelerator.Allocate1D(initial);
        next = accelerator.AllocateZeroed<GprState<T>>(initial.Length);
        stage = accelerator.AllocateZeroed<GprState<T>>(initial.Length);
        cells = accelerator.AllocateZeroed<GprCell<T>>(initial.Length);
        rubs = accelerator.AllocateZeroed<GprRub<T>>(initial.Length);
        rubs.MemSetToZero();
        resting = TReal.From(0.004 * Math.Sqrt(domain.CellSize * gravity.Length) / units.Speed);
        sliding = accelerator.AllocateZeroed<int>(initial.Length);
        sliding.MemSetToZero();
        divide = accelerator.LoadKernel<int, GprGrid, ArrayView<GprMaterial<T>>, ArrayView<GprState<T>>, ArrayView<GprCell<T>>>(DivideBlock);
        refresh = accelerator.LoadKernel<int, GprGrid, ArrayView<GprMaterial<T>>, ArrayView<GprState<T>>, ArrayView<GprCell<T>>>(RefreshBlock);
        orient = accelerator.LoadKernel<int, GprGrid, ArrayView<GprCell<T>>>(OrientBlock);
        surface = accelerator.LoadKernel<int, GprGrid, ArrayView<GprCell<T>>>(SurfaceBlock);
        oppose = accelerator.LoadKernel<int, GprGrid, int, ArrayView<GprCell<T>>>(OpposeBlock);
        touch = accelerator.LoadKernel<int, GprGrid, Contacts, ArrayView<GprMaterial<T>>, ArrayView<GprCell<T>>, ArrayView<Obstacle<T>>, ArrayView<T>, ArrayView<long>, ArrayView<GprRub<T>>, ArrayView<T>, ArrayView<int>>(TouchBlock);
        edge = accelerator.LoadKernel<int, GprGrid, ArrayView<GprCell<T>>>(EdgeBlock);
        face = accelerator.LoadKernel<int, GprGrid, ArrayView<GprMaterial<T>>, ArrayView<GprCell<T>>, ArrayView<GprFace<T>>>(FaceBlock);
        load = accelerator.LoadKernel<int, GprGrid, ArrayView<PullField<T>>, ArrayView<Vec3<T>>, ArrayView<GprMaterial<T>>, ArrayView<GprCell<T>>, ArrayView<GprFace<T>>, ArrayView<GprLoad<T>>>(LoadBlock);
        shoves = accelerator.AllocateZeroed<Vec3<T>>(initial.Length);
        shoves.MemSetToZero();
        faces = accelerator.AllocateZeroed<GprFace<T>>(initial.Length * 3L);
        merge = accelerator.LoadKernel<int, GprGrid, ArrayView<GprMaterial<T>>, ArrayView<GprCell<T>>, ArrayView<GprState<T>>, ArrayView<GprState<T>>>(MergeBlock);
        advect = accelerator.LoadKernel<int, GprGrid, int, T, ArrayView<GprCell<T>>, ArrayView<GprLoad<T>>, ArrayView<GprState<T>>, ArrayView<GprState<T>>>(AdvectBlock);
        loads = accelerator.AllocateZeroed<GprLoad<T>>(initial.Length);
        shares = accelerator.AllocateZeroed<GprLoad<T>>(initial.Length);
        share = accelerator.LoadKernel<int, GprGrid, ArrayView<GprCell<T>>, ArrayView<GprLoad<T>>, ArrayView<GprLoad<T>>>(ShareBlock);
        apply = accelerator.LoadKernel<int, GprGrid, T, ArrayView<GprCell<T>>, ArrayView<GprLoad<T>>, ArrayView<GprLoad<T>>, ArrayView<GprState<T>>, ArrayView<GprState<T>>, ArrayView<GprMaterial<T>>>(ApplyBlock);
    }

    /// <summary>
    /// ひびが集まる帯の幅（格子の数）。面の速度を両側の平均とするこの解き方では、速さの跳びが両側の2格子と、
    /// その外の格子の一部に広がる。棒を割る試験（FractureTests）で、切れる帯の幅は格子の細かさによらず約 2.5 格子だった。
    /// </summary>
    public const double CrackWidth = 2.5;

    /// <summary>物体 member の点の状態が、完全に切れているか。</summary>
    public bool Severed(int member, in GprState<T> q) => q.Mass > T.Zero && ElasticLaw.Damage(q.Crack / q.Mass, q.Plastic / q.Mass, described[member]) >= severed;

    /// <summary>
    /// 割れる性質を、格子の単位（格子の幅が 1）で表す。ひびは格子1つの幅に集まるので、応力とひずみの曲線の下の面積を
    /// 破壊エネルギー ÷ 帯の幅にすると、割るのに要るエネルギーが格子の細かさに依らない（crack band）。
    /// </summary>
    private static GprMaterial<T> Fractured(GprMaterial<T> material, ElasticMaterial kind, ContinuumUnits units)
    {
        if (kind.Fracture is not { } f)
            return material;
        var width = CrackWidth * units.Length;
        var strength = Strength(kind, f, width);
        var young = kind.Young / units.Stress;
        var energy = f.Energy / (units.Stress * width);
        material.Young = TReal.From(young);
        material.Onset = TReal.From(strength / kind.Young);
        material.Final = TReal.From(2 * energy / (strength / units.Stress));
        material.Ductile = TReal.From(f.Elongation);
        material.Span = TReal.From(2 * energy / ((kind.Plasticity?.Yield ?? strength) / units.Stress));
        return material;
    }

    /// <summary>
    /// ひびの帯の幅 length で使う引張強さ [Pa]。格子が粗いと、強さに達した時の弾性エネルギーだけで破壊エネルギーを超えて、
    /// 切れ方を表せない。その時は、破壊エネルギーを保って強さを下げる。
    /// </summary>
    public static double Strength(ElasticMaterial material, Fracture fracture, double length) =>
        Math.Min(fracture.Strength, Math.Sqrt(2 * fracture.Energy * material.Young / (1.25 * length)));

    /// <summary>領域の中で物体が占める格子の、初めの状態。</summary>
    public static GprState<T>[] Fill(ContinuumBody body, ContinuumGrid domain, ContinuumUnits units)
    {
        var result = new GprState<T>[domain.X * domain.Y * domain.Z];
        for (var i = 0; i < result.Length; i++)
        {
            var corner = new Vector3D(i % domain.X, i / domain.X % domain.Y, i / (domain.X * domain.Y));
            var (center, fill) = body.Share(corner * units.Length, units.Length);
            if (fill == 0)
                continue;
            var mass = fill * body.Material.Density / units.Density;
            var v = body.Velocity(center) * (1 / units.Speed);
            result[i] = new()
            {
                Mass = TReal.From(mass), Momentum = new(TReal.From(v.X * mass), TReal.From(v.Y * mass), TReal.From(v.Z * mass)),
                Energy = TReal.From(Vector3D.Dot(v, v) / 2 * mass),
            };
        }
        return result;
    }

    /// <summary>今の状態の写し。並びは物体ごと、格子ごと。</summary>
    public GprState<T>[] Read() => state.GetAsArray1D();
    /// <summary>状態を書き換える。並びは <see cref="Read"/> と同じ。</summary>
    public void Write(GprState<T>[] values) => state.CopyFromCPU(values);
    /// <summary>これからのステップで、格子ごと、物体ごとに加える加速度（格子の単位）。並びは <see cref="Read"/> と同じ。</summary>
    public void Shove(Vec3<T>[] values) => shoves.CopyFromCPU(values);

    public double TimeStep { get; }
    public double Time { get; private set; }
    public long Steps { get; private set; }

    /// <summary>摩擦と塑性変形で熱になったエネルギー [J]。塑性の分は、<see cref="TakeReleased"/> で数えた分。</summary>
    public double Heat => obstacles.Heat + released;

    /// <summary>降伏する物体があるか。</summary>
    public bool Yields { get; }
    private double released;

    /// <summary>
    /// 前に呼んだ後に塑性変形で失われたエネルギー [J] を、格子ごとに返す。返した分は、物体のエネルギーから熱へ移す。
    /// </summary>
    public IReadOnlyList<(int Body, Vector3D Point, double Heat)> TakeReleased()
    {
        var values = state.GetAsArray1D();
        var unit = units.Mass * units.Speed * units.Speed;
        var taken = new List<(int, Vector3D, double)>();
        for (var i = 0; i < values.Length; i++)
        {
            if (values[i].Released == T.Zero)
                continue;
            var heat = TReal.ToDouble(values[i].Released) * unit;
            released += heat;
            taken.Add((i / grid.Cells, Center(i % grid.Cells), heat));
            values[i].Energy -= values[i].Released;
            values[i].Released = T.Zero;
        }
        if (taken.Count > 0)
            state.CopyFromCPU(values);
        return taken;
    }

    /// <summary>格子ごとの、質量と相当塑性ひずみ。並びは <see cref="Read"/> と同じ。</summary>
    public IEnumerable<(double Mass, double Strain)> PlasticStrains() => state.GetAsArray1D()
        .Select(q => q.Mass > T.Zero ? (TReal.ToDouble(q.Mass) * units.Mass, TReal.ToDouble(q.Plastic) / TReal.ToDouble(q.Mass)) : default);

    /// <summary>前に呼んだ後に摩擦で出た熱 [J] を、格子ごとに返す。Other は、触れた剛体の番号か、−1−物体の番号。</summary>
    /// <remarks>1つの格子が2つの相手に触れた時は、熱の全部を、後に数えた相手との間で出たとみなす。</remarks>
    public IEnumerable<(int Body, int Other, Vector3D Point, double Heat)> TakeRubs()
    {
        var read = rubs.GetAsArray1D();
        rubs.MemSetToZero();
        var unit = units.Mass * units.Speed * units.Speed;
        for (var i = 0; i < read.Length; i++)
            if (read[i].Heat != T.Zero)
                yield return (i / grid.Cells, read[i].Other, Center(i % grid.Cells), TReal.ToDouble(read[i].Heat) * unit);
    }

    public void Step(int count = 1) => Step(count, 1);

    /// <summary>これからのステップでの、物体ごとの重力（一様な重力と、他の物体の引力の和）を決める。</summary>
    public void Pull(PullField<T>[] fields) => pulls.CopyFromCPU(fields);

    /// <param name="fraction">1ステップの長さ。TimeStep を1とする。剛体は動かさない。</param>
    public void Step(int count, double fraction)
    {
        var step = TReal.From(fraction) * this.step;
        for (var i = 0; i < count; i++)
        {
            obstacles.Send();
            // 表面の位置を止めたまま、力による変化を中点法で求める。
            var blocks = ((int)state.Length + blockSize - 1) / blockSize;
            divide(blocks, blockSize, grid, materials.View, state.View, cells.View);
            orient(blocks, blockSize, grid, cells.View);
            surface(blocks, blockSize, grid, cells.View);
            if (bodyCount > 1)
                oppose(blocks, blockSize, grid, bodyCount, cells.View);
            Push(T.Zero, step * TReal.From(0.5), T.Zero, stage);
            refresh(blocks, blockSize, grid, materials.View, stage.View, cells.View);
            Push(step * TReal.From(0.5), step, step, stage);
            if (obstacles.Count > 0 || rough)
                obstacles.React();
            merge(blocks, blockSize, grid, materials.View, cells.View, stage.View, next.View);

            // 物体を1方向ずつ動かす。順番をステップごとに逆にして、順番による偏りを打ち消す。
            for (var k = 0; k < 3; k++)
            {
                divide(blocks, blockSize, grid, materials.View, next.View, cells.View);
                orient(blocks, blockSize, grid, cells.View);
                advect(blocks, blockSize, grid, Steps % 2 == 0 ? k : 2 - k, step, cells.View, loads.View, next.View, stage.View);
                (next, stage) = (stage, next);
            }
            (state, next) = (next, state);
            Steps++;
            Time += TimeStep * fraction;
        }
        accelerator.Synchronize();
    }

    /// <summary>cells の値から力を求め、state に dt の分だけ加えて to に書く。</summary>
    /// <param name="ahead">表面の位置を求めた時から、cells の値の時刻までの時間。</param>
    /// <param name="counted">剛体が受けた力積と熱を数える時間。</param>
    private void Push(T ahead, T dt, T counted, MemoryBuffer1D<GprState<T>, Stride1D.Dense> to)
    {
        var blocks = ((int)state.Length + blockSize - 1) / blockSize;
        edge(blocks, blockSize, grid, cells.View);
        if (bodyCount > 1 || obstacles.Count > 0)
            touch(blocks, blockSize, grid, new(bodyCount, obstacles.Count, ahead, counted, obstacles.Contacts.Count, resting), materials.View, cells.View, obstacles.View, obstacles.Samples, obstacles.Sums, rubs.View, grips.View, sliding.View);
        face(blocks, blockSize, grid, materials.View, cells.View, faces.View);
        load(blocks, blockSize, grid, pulls.View, shoves.View, materials.View, cells.View, faces.View, loads.View);
        share(blocks, blockSize, grid, cells.View, loads.View, shares.View);
        apply(blocks, blockSize, grid, dt, cells.View, loads.View, shares.View, state.View, to.View, materials.View);
    }

    public IEnumerable<MaterialSample> Samples()
    {
        var values = state.GetAsArray1D();
        var density = materials.GetAsArray1D().Select(m => TReal.ToDouble(m.Density)).ToArray();
        for (var i = 0; i < values.Length; i++)
            if (values[i].Mass > T.Zero)
                yield return new(i / grid.Cells, TReal.ToDouble(values[i].Mass) * units.Mass,
                    TReal.ToDouble(values[i].Mass) / (density[i / grid.Cells] * (1 + TReal.ToDouble((values[i].Distortion * (T.One / values[i].Mass)).DeterminantMinusOne()))) * Math.Pow(units.Length, 3),
                    Center(i % grid.Cells), ToVector(values[i].Momentum) * (units.Speed / TReal.ToDouble(values[i].Mass)));
    }

    public ConservedTotals[] Totals()
    {
        var result = new ConservedTotals[bodyCount];
        var values = state.GetAsArray1D();
        for (var i = 0; i < values.Length; i++)
        {
            var mass = TReal.ToDouble(values[i].Mass) * units.Mass;
            if (mass <= 0)
                continue;
            var momentum = ToVector(values[i].Momentum) * (units.Mass * units.Speed);
            var kinetic = Vector3D.Dot(momentum, momentum) / (2 * mass);
            result[i / grid.Cells] += new ConservedTotals(mass, momentum, Vector3D.Cross(Center(i % grid.Cells), momentum), kinetic,
                TReal.ToDouble(values[i].Energy) * units.Mass * units.Speed * units.Speed - kinetic);
        }
        return result;
    }

    public void Dispose()
    {
        materials.Dispose();
        pulls.Dispose();
        shoves.Dispose();
        state.Dispose();
        next.Dispose();
        stage.Dispose();
        cells.Dispose();
        rubs.Dispose();
        sliding.Dispose();
        grips.Dispose();
        loads.Dispose();
        faces.Dispose();
        shares.Dispose();
        obstacles.Dispose();
    }

    private Vector3D Center(int i) => new Vector3D(i % grid.X + 0.5, i / grid.X % grid.Y + 0.5, i / (grid.X * grid.Y) + 0.5) * units.Length;
    private static Vector3D ToVector(Vec3<T> v) => new(TReal.ToDouble(v.X), TReal.ToDouble(v.Y), TReal.ToDouble(v.Z));

    private static void DivideBlock(Index1D block, int size, GprGrid grid, ArrayView<GprMaterial<T>> materials, ArrayView<GprState<T>> states, ArrayView<GprCell<T>> cells)
    {
        var end = IntrinsicMath.Min((block + 1) * size, cells.IntLength);
        for (var i = block * size; i < end; i++)
            DivideKernel(i, grid, materials, states, cells);
    }

    private static void DivideKernel(int index, GprGrid grid, ArrayView<GprMaterial<T>> materials, ArrayView<GprState<T>> states, ArrayView<GprCell<T>> cells)
    {
        // 物の無い格子は、質量だけを読んで分かる。状態と材質の全部は読まない（ほとんどの格子は空で、GPU では読む量が速さを決める）。
        if (states[index].Mass <= T.Zero)
        {
            cells[index] = new();
            return;
        }
        cells[index] = Divide(states[index], materials[index / grid.Cells]);
    }

    private static GprCell<T> Divide(GprState<T> q, GprMaterial<T> material)
    {
        if (q.Mass <= T.Zero)
            return new();
        var inverse = T.One / q.Mass;
        var c = new GprCell<T> { Mass = q.Mass, Energy = q.Energy * inverse, Velocity = q.Momentum * inverse, Distortion = q.Distortion * inverse };
        c.Plastic = q.Plastic * inverse;
        c.Released = q.Released * inverse;
        c.Crack = q.Crack * inverse;
        c.Stiff = q.Stiff * inverse;
        c.Weak = q.Weak * inverse;
        c.Damage = ElasticLaw.Damage(c.Crack, c.Plastic, material);
        c.Fill = T.Min(T.One, c.Mass / (material.Density * (T.One + c.Distortion.DeterminantMinusOne())));
        return c;
    }

    private static void RefreshBlock(Index1D block, int size, GprGrid grid, ArrayView<GprMaterial<T>> materials, ArrayView<GprState<T>> states, ArrayView<GprCell<T>> cells)
    {
        var end = IntrinsicMath.Min((block + 1) * size, cells.IntLength);
        for (var i = block * size; i < end; i++)
            RefreshKernel(i, grid, materials, states, cells);
    }

    /// <summary>力を受けた後の値に置き換える。物体はまだ動いていないので、質量と表面の位置は変わらない。</summary>
    private static void RefreshKernel(int index, GprGrid grid, ArrayView<GprMaterial<T>> materials, ArrayView<GprState<T>> states, ArrayView<GprCell<T>> cells)
    {
        var c = Divide(states[index], materials[index / grid.Cells]);
        cells[index].Energy = c.Energy;
        cells[index].Velocity = c.Velocity;
        cells[index].Distortion = c.Distortion;
        cells[index].Damage = c.Damage;
    }

    private static void OrientBlock(Index1D block, int size, GprGrid grid, ArrayView<GprCell<T>> all)
    {
        var end = IntrinsicMath.Min((block + 1) * size, all.IntLength);
        for (var i = block * size; i < end; i++)
            OrientKernel(i, grid, all);
    }

    /// <summary>
    /// 表面の格子で、表面を平面とみなして向きと位置を求める（PLIC）。Facing と Cut だけを書くので、隣の格子の計算とは干渉しない。
    /// </summary>
    private static void OrientKernel(int index, GprGrid grid, ArrayView<GprCell<T>> all)
    {
        int body = index / grid.Cells, i = index % grid.Cells, x = i % grid.X, y = i / grid.X % grid.Y, z = i / (grid.X * grid.Y);
        var fill = all[index].Fill;
        if (fill == T.Zero || fill >= T.One)
            return;
        // 周りの27格子が占める割合の勾配から向きを求める（Youngs の方法）。
        var cells = all.SubView(body * grid.Cells, grid.Cells);
        var n = new Vec3<T>();
        for (var dz = -1; dz <= 1; dz++)
        for (var dy = -1; dy <= 1; dy++)
        for (var dx = -1; dx <= 1; dx++)
        {
            int ix = Wrap(x + dx, grid.X, grid.EdgeX), iy = Wrap(y + dy, grid.Y, grid.EdgeY), iz = Wrap(z + dz, grid.Z, grid.EdgeZ);
            if (ix < 0 || iy < 0 || iz < 0)
                continue;
            var weight = cells[grid.Index(ix, iy, iz)].Fill * TReal.From((dx == 0 ? 2 : 1) * (dy == 0 ? 2 : 1) * (dz == 0 ? 2 : 1) / 32.0);
            n += new Vec3<T>(TReal.From(-dx), TReal.From(-dy), TReal.From(-dz)) * weight;
        }
        var size = T.Abs(n.X) + T.Abs(n.Y) + T.Abs(n.Z);
        // 内部のわずかなむらを表面とみなさない。わずかしか占めない格子は、周りも薄いことがあるため、必ず向きを求める。
        if (size < (fill > TReal.From(0.5) ? TReal.From(1e-2) : TReal.From(1e-20)))
            return;
        n = Leveled(cells, grid, x, y, z, n);
        n *= T.One / (T.Abs(n.X) + T.Abs(n.Y) + T.Abs(n.Z));
        all[index].Facing = n;
        all[index].Cut = Plane.Cut<T, TReal>(T.Abs(n.X), T.Abs(n.Y), T.Abs(n.Z), fill);
    }

    /// <summary>
    /// 表面の向き n を、表面に最も垂直な軸に沿う列の「高さ」（列の中で物体が占める長さ）の傾きから求め直す。
    /// </summary>
    /// <remarks>
    /// 周りの割合の勾配だけでは、格子を細かくしても向きに1度ほどのずれが残り、斜めの衝突で摩擦のような力を生む。
    /// 高さの傾きは、格子を細かくすると2次で正しい向きに近づく。列の下が物体で埋まり上が空でなければ、高さは決まらないので n をそのまま返す。
    /// </remarks>
    private static Vec3<T> Leveled(ArrayView<GprCell<T>> cells, GprGrid grid, int x, int y, int z, Vec3<T> n)
    {
        T ax = T.Abs(n.X), ay = T.Abs(n.Y), az = T.Abs(n.Z);
        var axis = ax >= ay && ax >= az ? 0 : ay >= az ? 1 : 2;
        var up = Component(n, axis) > T.Zero ? 1 : -1;
        var half = TReal.From(0.5);
        var slope = Unit(axis) * TReal.From(up);
        for (var k = 1; k <= 2; k++)
        {
            var side = (axis + k) % 3;
            var (low, high) = (Height(cells, grid, x, y, z, axis, up, side, -1), Height(cells, grid, x, y, z, axis, up, side, 1));
            if (low < T.Zero || high < T.Zero)
                return n;
            slope += Unit(side) * ((low - high) * half);
        }
        return slope;
    }

    /// <summary>side の方向に shift だけ離れた列で、物体が占める長さ。決まらなければ −1。</summary>
    private static T Height(ArrayView<GprCell<T>> cells, GprGrid grid, int x, int y, int z, int axis, int up, int side, int shift)
    {
        const int reach = 3;
        var sum = T.Zero;
        for (var k = -reach; k <= reach; k++)
        {
            var step = k * up;
            var at = At(grid, x + (side == 0 ? shift : 0) + (axis == 0 ? step : 0), y + (side == 1 ? shift : 0) + (axis == 1 ? step : 0),
                z + (side == 2 ? shift : 0) + (axis == 2 ? step : 0));
            var fill = at < 0 ? T.Zero : cells[at].Fill;
            if (k == -reach && fill < TReal.From(0.99) || k == reach && fill > TReal.From(0.01))
                return -T.One;
            sum += fill;
        }
        return sum;
    }

    private static void SurfaceBlock(Index1D block, int size, GprGrid grid, ArrayView<GprCell<T>> all)
    {
        var end = IntrinsicMath.Min((block + 1) * size, all.IntLength);
        for (var i = block * size; i < end; i++)
            SurfaceKernel(i, grid, all);
    }

    /// <summary>格子の中の表面の面積と向き。閉じた形なので、6面のうち物体が占める面積の差がそのまま表面になる。</summary>
    private static void SurfaceKernel(int index, GprGrid grid, ArrayView<GprCell<T>> all)
    {
        int body = index / grid.Cells, i = index % grid.Cells, x = i % grid.X, y = i / grid.X % grid.Y, z = i / (grid.X * grid.Y);
        if (all[index].Fill == T.Zero)
            return;
        var cells = all.SubView(body * grid.Cells, grid.Cells);
        var c = Read(cells, grid, x, y, z, 0, 0);
        var s = new Vec3<T>();
        for (var axis = 0; axis < 3; axis++)
            s += Unit(axis) * (Aperture(Read(cells, grid, x, y, z, axis, -1), c, axis) - Aperture(c, Read(cells, grid, x, y, z, axis, 1), axis));
        all[index].Surface = s;
    }

    /// <summary>axis に垂直な面のうち、両側の格子の物体がつながっている面積。</summary>
    private static T Aperture(GprCell<T> l, GprCell<T> r, int axis) =>
        l.Fill == T.Zero || r.Fill == T.Zero ? T.Zero : T.Min(Wet(l, axis, true), Wet(r, axis, false));

    /// <summary>axis に垂直な面のうち upper の側で、物体が占める面積。</summary>
    private static T Wet(GprCell<T> c, int axis, bool upper)
    {
        if (Vec3<T>.Dot(c.Facing, c.Facing) == T.Zero)
            return T.One;
        var n = Component(c.Facing, axis);
        return Plane.Slab<T, TReal>(T.Abs(n), T.Abs(Component(c.Facing, (axis + 1) % 3)), T.Abs(Component(c.Facing, (axis + 2) % 3)), c.Cut, T.Zero, n > T.Zero == upper);
    }

    private static T Length(Vec3<T> v) => TReal.Sqrt(Vec3<T>.Dot(v, v));

    /// <summary>2つの格子の表面が向かい合う面積の重み、互いの方向、間のすき間。</summary>
    /// <remarks>表面の位置が横にずれた組は、曲がった表面では実際より近く見えるため、ずれに応じて重みを減らす。</remarks>
    /// <param name="apart">a から見た b の格子の位置。</param>
    private static (T Weight, Vec3<T> Normal, T Gap) Match(GprCell<T> a, GprCell<T> b, Vec3<T> apart)
    {
        var facing = -Vec3<T>.Dot(a.Surface, b.Surface);
        if (facing <= T.Zero)
            return (T.Zero, new(), T.Zero);
        var (normalA, levelA) = Level(a);
        var (normalB, levelB) = Level(b);
        var n = normalA - normalB;
        n *= T.One / T.Max(Length(n), TReal.From(1e-6));
        var between = apart + normalB * levelB - normalA * levelA;
        var gap = Vec3<T>.Dot(between, n);
        var near = T.Max(T.Zero, T.One - Length(between - n * gap));
        return (facing * near, n, gap);
    }

    private static void OpposeBlock(Index1D block, int size, GprGrid grid, int bodyCount, ArrayView<GprCell<T>> all)
    {
        var end = IntrinsicMath.Min((block + 1) * size, all.IntLength);
        for (var i = block * size; i < end; i++)
            OpposeKernel(i, grid, bodyCount, all);
    }

    /// <summary>周りの27格子にある、他の物体の表面の面積のうち、自分と向かい合う分の和。</summary>
    private static void OpposeKernel(int index, GprGrid grid, int bodyCount, ArrayView<GprCell<T>> all)
    {
        int body = index / grid.Cells, i = index % grid.Cells, x = i % grid.X, y = i / grid.X % grid.Y, z = i / (grid.X * grid.Y);
        var own = all[index].Surface;
        var size = Length(own);
        var sum = T.Zero;
        if (size > TReal.From(1e-4))
            for (var other = 0; other < bodyCount; other++)
                if (other != body)
                    for (var k = 0; k < 27; k++)
                    {
                        int dx = k % 3 - 1, dy = k / 3 % 3 - 1, dz = k / 9 - 1;
                        var c = Look(all.SubView(other * grid.Cells, grid.Cells), grid, x + dx, y + dy, z + dz);
                        sum += Match(all[index], c, new(TReal.From(dx), TReal.From(dy), TReal.From(dz))).Weight;
                    }
        all[index].Opposite = sum / T.Max(size, TReal.From(1e-4));
    }

    private static void TouchBlock(Index1D block, int size, GprGrid grid, Contacts range, ArrayView<GprMaterial<T>> materials, ArrayView<GprCell<T>> all, ArrayView<Obstacle<T>> obstacles, ArrayView<T> samples, ArrayView<long> sums, ArrayView<GprRub<T>> rubs, ArrayView<T> grips, ArrayView<int> sliding)
    {
        var end = IntrinsicMath.Min((block + 1) * size, all.IntLength);
        for (var i = block * size; i < end; i++)
            TouchKernel(i, grid, range, materials, all, obstacles, samples, sums, rubs, grips, sliding);
    }

    /// <summary>
    /// 他の物体から受ける力。向かい合う表面の組ごとに、2つの物体のリーマン問題を解き、押し合う時だけ働かせる。
    /// </summary>
    /// <remarks>
    /// 組の力は2つの物体から見て同じ大きさで逆向きになるので、運動量と全エネルギーが保たれる。
    /// 表面の間のすき間は、格子の中の表面の位置から求める。すき間は、押し合う力を弱め、重なりは強める。
    /// </remarks>
    private static void TouchKernel(int index, GprGrid grid, Contacts range, ArrayView<GprMaterial<T>> materials, ArrayView<GprCell<T>> all, ArrayView<Obstacle<T>> obstacles, ArrayView<T> samples, ArrayView<long> sums, ArrayView<GprRub<T>> rubs, ArrayView<T> grips, ArrayView<int> sliding)
    {
        int body = index / grid.Cells, i = index % grid.Cells, x = i % grid.X, y = i / grid.X % grid.Y, z = i / (grid.X * grid.Y);
        var own = all[index];
        var (push, power) = (new Vec3<T>(), T.Zero);
        Vec3<T> drags = new(), couple = new();
        // この格子が前のステップで滑っていたか。限界を超える相手がいれば、次のステップも滑っているとする。
        var (was, broke) = (sliding[index] != 0, false);
        var m1 = materials[body].Softened<TReal>(own.Stiff, own.Weak);
        var (z1, w1) = (m1.Density * m1.LongitudinalSpeed, m1.Density * m1.ShearSpeed);
        if (range.Obstacles > 0 && Vec3<T>.Dot(own.Surface, own.Surface) > TReal.From(1e-8))
        {
            // 剛体は、硬さ→∞の極限の相手とみなす。リーマン問題の相手側の速度は、剛体の表面の速度そのものになる。
            var stress1 = ElasticLaw.Stress<T, TReal>(own.EdgeDistortion, m1, own.Damage);
            var half = TReal.From(0.5);
            var spot = Spot(own);
            var middle = new Vec3<T>(TReal.From(x) + half, TReal.From(y) + half, TReal.From(z) + half);
            for (var o = 0; o < range.Obstacles; o++)
            {
                var solid = obstacles[o];
                var (rough, way) = ObstacleDistance<T, TReal>.Look(solid, middle + spot, samples);
                if (rough >= TReal.From(3))
                    continue;
                var axis = T.Abs(way.X) >= T.Abs(way.Y) && T.Abs(way.X) >= T.Abs(way.Z) ? 0 : T.Abs(way.Y) >= T.Abs(way.Z) ? 1 : 2;
                var lever = Leveled(all.SubView(body * grid.Cells, grid.Cells), grid, x, y, z, spot, axis, Component(way, axis) < T.Zero ? 1 : -1);
                var at = middle + lever;
                var (distance, facing) = ObstacleDistance<T, TReal>.Look(solid, at, samples);
                var n = facing * -T.One;
                var area = Vec3<T>.Dot(own.Surface, n);
                if (area <= T.Zero || distance >= TReal.From(3))
                    continue;
                var there = solid.VelocityAt(at);
                var slip = there - own.EdgeVelocity;
                var approach = Vec3<T>.Dot(slip, n);
                var gap = distance + approach * range.Ahead;
                var pull = stress1 * n;
                var s1 = Vec3<T>.Dot(n, pull);
                // すき間の項は、同じ物体どうしが鏡のように向かい合う時と同じ強さにする。
                var stress = s1 + z1 * approach + Overlap(gap) * TReal.From(2) * z1 * m1.LongitudinalSpeed;
                if (stress >= T.Zero)
                    continue;
                var along = pull - n * s1;
                var stick = along + (slip - n * approach) * w1;
                var rigid = (long)body * (materials.IntLength + range.Solids) + materials.IntLength + solid.Id;
                var (drag, slid) = Coulomb(stick, stress, grips, rigid, was && Length(slip - n * approach) > range.Resting);
                broke |= slid;
                var force = (n * stress + drag) * area;
                var tangent = own.EdgeVelocity + (drag - along) * (T.One / w1);
                push += force;
                drags += drag * area;
                couple += Vec3<T>.Cross(lever, force);
                power += (stress * Vec3<T>.Dot(there, n) + Vec3<T>.Dot(drag, tangent)) * area;
                if (range.Time > T.Zero)
                {
                    ObstacleBuffer<T, TReal>.Add(sums, o, at - solid.Center, force * -range.Time);
                    var warm = Vec3<T>.Dot(drag, there - tangent) * area * range.Time;
                    ObstacleBuffer<T, TReal>.AddHeat(sums, range.Obstacles, warm);
                    rubs[index] = new() { Heat = rubs[index].Heat + warm, Other = solid.Id };
                }
            }
        }
        if (range.Bodies > 1 && own.Opposite > TReal.From(1e-4))
        {
            var stress1 = ElasticLaw.Stress<T, TReal>(own.EdgeDistortion, m1, own.Damage);
            for (var other = 0; other < range.Bodies; other++)
            {
                if (other == body)
                    continue;
                var cold = materials[other];
                var pair = (long)body * (materials.IntLength + range.Solids) + other;
                for (var k = 0; k < 27; k++)
                {
                    int dx = k % 3 - 1, dy = k / 3 % 3 - 1, dz = k / 9 - 1;
                    var c = Look(all.SubView(other * grid.Cells, grid.Cells), grid, x + dx, y + dy, z + dz);
                    var (facing, n, distance) = Match(own, c, new(TReal.From(dx), TReal.From(dy), TReal.From(dz)));
                    if (facing <= T.Zero || c.Opposite <= TReal.From(1e-4))
                        continue;
                    var half = TReal.From(0.5);
                    var m2 = cold.Softened<TReal>(c.Stiff, c.Weak);
                    var (z2, w2) = (m2.Density * m2.LongitudinalSpeed, m2.Density * m2.ShearSpeed);
                    var approach = Vec3<T>.Dot(c.EdgeVelocity - own.EdgeVelocity, n);
                    var gap = distance + approach * range.Ahead;
                    var area = facing * half * (T.One / own.Opposite + T.One / c.Opposite);
                    var (s1, s2) = (Vec3<T>.Dot(n, stress1 * n), Vec3<T>.Dot(n, ElasticLaw.Stress<T, TReal>(c.EdgeDistortion, m2, c.Damage) * n));
                    var stress = (z2 * s1 + z1 * s2 + z1 * z2 * approach) / (z1 + z2) + gap * T.Min(z1 * m1.LongitudinalSpeed, z2 * m2.LongitudinalSpeed);
                    if (stress >= T.Zero)
                        continue;
                    var speed = (z1 * Vec3<T>.Dot(own.EdgeVelocity, n) + z2 * Vec3<T>.Dot(c.EdgeVelocity, n) + s2 - s1) / (z1 + z2);
                    push += n * (stress * area);
                    power += stress * area * speed;
                    if (grips[pair] == T.Zero && grips[grips.Length / 2 + pair] == T.Zero)
                        continue;
                    // 摩擦: 滑らない時に要る力を求め、押す力 × 摩擦係数で抑える。
                    var (pull1, pull2) = (stress1 * n - n * s1, ElasticLaw.Stress<T, TReal>(c.EdgeDistortion, m2, c.Damage) * n - n * s2);
                    var slip = c.EdgeVelocity - own.EdgeVelocity;
                    slip -= n * Vec3<T>.Dot(slip, n);
                    var stick = (pull1 * w2 + pull2 * w1 + slip * (w1 * w2)) * (T.One / (w1 + w2));
                    var (drag, slid) = Coulomb(stick, stress, grips, pair, was && Length(slip) > range.Resting);
                    broke |= slid;
                    // 表面に沿う速度。
                    var tangent = own.EdgeVelocity - n * Vec3<T>.Dot(own.EdgeVelocity, n) + (drag - pull1) * (T.One / w1);
                    push += drag * area;
                    drags += drag * area;
                    power += Vec3<T>.Dot(drag, tangent) * area;
                    var (outward, level) = Level(own);
                    couple += Vec3<T>.Cross(outward * level, drag) * area;
                    if (slid && range.Time > T.Zero)
                    {
                        var opposite = c.EdgeVelocity - n * Vec3<T>.Dot(c.EdgeVelocity, n) - (drag - pull2) * (T.One / w2);
                        // 組の両側から数えるので、半分ずつ加える。
                        var warm = Vec3<T>.Dot(drag, opposite - tangent) * area * half * range.Time;
                        ObstacleBuffer<T, TReal>.AddHeat(sums, range.Obstacles, warm);
                        rubs[index] = new() { Heat = rubs[index].Heat + warm, Other = -1 - other };
                    }
                }
            }
        }
        if (range.Time > T.Zero)
            sliding[index] = broke ? 1 : 0;
        all[index].Push = push;
        all[index].Power = power;
        all[index].Drag = drags;
        all[index].Couple = couple;
    }

    /// <summary>剛体までのすき間から、押す力を求めるのに使う値を決める。わずかな食い込みは、ゆっくり戻す。</summary>
    /// <remarks>
    /// 物体の角が格子を横切るたびに、質量が格子の数%ずれ、平らな底にわずかなでこぼこができる。これを食い込みとしてすぐに押し戻すと、
    /// 重さの何十倍もの力になり、滑る箱が持ち上がって余計な熱が出る。近づく速さと内部の応力が作る力は変えないので、衝突の強さには響かない。
    /// </remarks>
    private static T Overlap(T gap)
    {
        var (slight, slow) = (TReal.From(-0.05), TReal.From(0.03));
        if (gap >= T.Zero)
            return gap;
        return gap > slight ? gap * slow : gap - slight * (T.One - slow);
    }

    /// <summary>静止している点は静止摩擦の力の限界まで耐え、超えたら滑る時の摩擦の力になる。</summary>
    /// <remarks>
    /// 滑っている点は、横ずれが無くなるか、止めるのに要る力が滑る時の摩擦の限界に収まれば、静止に戻る。
    /// </remarks>
    private static (Vec3<T> Drag, bool Sliding) Coulomb(Vec3<T> stick, T stress, ArrayView<T> grips, long pair, bool sliding)
    {
        var (drag, broke) = Rub(stick, stress, sliding ? grips[pair] : grips[grips.Length / 2 + pair]);
        return broke ? Rub(stick, stress, grips[pair]) : (drag, false);
    }

    /// <summary>滑らない時に要る力 stick を、押す力（stress は負）× 摩擦係数で抑える。</summary>
    private static (Vec3<T> Drag, bool Sliding) Rub(Vec3<T> stick, T stress, T friction)
    {
        var (need, most) = (Length(stick), -stress * friction);
        return need > most ? (stick * (most / need), true) : (stick, false);
    }

    /// <summary>表面の外向きの単位法線と、格子の中心から表面までの距離。</summary>
    private static (Vec3<T> Normal, T Distance) Level(GprCell<T> c)
    {
        var half = TReal.From(0.5);
        var length = Length(c.Facing);
        if (length > T.Zero)
            return (c.Facing * (T.One / length), (c.Cut - half) / length);
        var n = c.Surface * (T.One / Length(c.Surface));
        return (n, (T.Abs(n.X) + T.Abs(n.Y) + T.Abs(n.Z)) * half);
    }

    /// <summary>格子の中にある表面の1点の、格子の中心からの位置。</summary>
    /// <remarks>
    /// 表面の平面のうち中心に最も近い点は、格子の角だけを切る平面では格子の外に出る。その点で相手までの距離を測ると、
    /// 触れていない所を食い込んでいるとみなすので、平面と格子の両方に入るまで寄せる。
    /// </remarks>
    private static Vec3<T> Spot(GprCell<T> c)
    {
        var (n, level) = Level(c);
        var half = TReal.From(0.5);
        var p = n * level;
        for (var i = 0; i < 4; i++)
        {
            p = new(T.Max(-half, T.Min(half, p.X)), T.Max(-half, T.Min(half, p.Y)), T.Max(-half, T.Min(half, p.Z)));
            if (i < 3)
                p += n * (level - Vec3<T>.Dot(n, p));
        }
        return p;
    }

    /// <summary>表面の点 p を、相手に向く軸 axis に沿う列の高さに合わせる。</summary>
    /// <remarks>
    /// 1つの格子の表面は1枚の平面で表すので、物体の角がある格子では、平らな底の高さが格子の数%ずれる。
    /// 硬さに比べて重力はずっと弱く、わずかなずれでも重さの何十倍もの力になって、滑る箱が持ち上がる。
    /// 列の中で物体が占める長さを、列を横に占める割合（列の中で最も大きい割合）で割ると、角でも平らな底の高さが正しく求まる。
    /// </remarks>
    /// <param name="outward">物体から相手へ向かう向き。1 か −1。</param>
    private static Vec3<T> Leveled(ArrayView<GprCell<T>> cells, GprGrid grid, int x, int y, int z, Vec3<T> p, int axis, int outward)
    {
        T sum = T.Zero, most = T.Zero;
        for (var k = -1; k <= 2; k++)
        {
            var at = Neighbor(grid, x, y, z, axis, -k * outward);
            var fill = at < 0 ? T.Zero : cells[at].Fill;
            sum += fill;
            most = T.Max(most, fill);
            // 奥まで物体が続いていなければ、高さは決まらない。
            if (k == 2 && fill < most * TReal.From(0.9))
                return p;
        }
        var height = (sum / most - TReal.From(2.5)) * TReal.From(outward);
        return p + Unit(axis) * (height - Component(p, axis));
    }

    /// <summary>表面の速度。表面にかかる力（真空なら 0、接触していれば相手の力）と、内部の応力の差から決まる。</summary>
    /// <remarks>
    /// 何にも押されていない表面は、力を受け取るのと同じ格子の速度と応力に、剛体としての回り方の分だけを足して使う。
    /// 内側の隣との差を丸ごと延ばすと、速度の勾配を作る計算と力を配る計算が対にならず、表面からエネルギーが湧いて、
    /// 大きく揺れる物や回る物が壊れた。回り方の分は変形を含まないので湧かず、回転が遅れない。
    /// 押されている表面は、接触の力を決める計算と同じ、延ばした値を使う。そろえないと、静止摩擦で止まるはずの物が滑る。
    /// </remarks>
    private static Vec3<T> SurfaceVelocity(GprCell<T> c, GprMaterial<T> material)
    {
        var area = Length(c.Surface);
        if (area < TReal.From(1e-3))
            return c.Velocity;
        var n = c.Surface * (T.One / area);
        // 押し合う力は表面に垂直な分だけ、摩擦は沿う分が表面を動かす。
        var free = c.Push.X == T.Zero && c.Push.Y == T.Zero && c.Push.Z == T.Zero;
        var distortion = free ? c.Distortion : c.EdgeDistortion;
        var pull = n * (Vec3<T>.Dot(c.Push - c.Drag, n) / area) + c.Drag * (T.One / area) - ElasticLaw.Stress<T, TReal>(distortion, material, c.Damage) * n;
        var along = Vec3<T>.Dot(pull, n);
        return (free ? c.TurnedVelocity : c.EdgeVelocity) + (n * (along / material.LongitudinalSpeed) + (pull - n * along) * (T.One / material.ShearSpeed)) * (T.One / material.Density);
    }

    private static void MergeBlock(Index1D block, int size, GprGrid grid, ArrayView<GprMaterial<T>> materials, ArrayView<GprCell<T>> all, ArrayView<GprState<T>> from, ArrayView<GprState<T>> to)
    {
        var end = IntrinsicMath.Min((block + 1) * size, all.IntLength);
        for (var i = block * size; i < end; i++)
            MergeKernel(i, grid, materials, all, from, to);
    }

    /// <summary>
    /// 物体がごくわずかしか占めない格子の運動量、エネルギー、変形を、表面の内側の隣と交換して、速度と変形をそろえる。
    /// </summary>
    /// <remarks>質量がごく小さい格子では、丸め誤差だけで速度が大きくずれるため。交換なので、和は変わらない。</remarks>
    private static void MergeKernel(int index, GprGrid grid, ArrayView<GprMaterial<T>> materials, ArrayView<GprCell<T>> all, ArrayView<GprState<T>> from, ArrayView<GprState<T>> to)
    {
        int body = index / grid.Cells, i = index % grid.Cells, x = i % grid.X, y = i / grid.X % grid.Y, z = i / (grid.X * grid.Y);
        var q = from[index];
        if (q.Mass > T.Zero)
        {
            var material = materials[body];
            var c = Divide(q, material);
            var states = from.SubView(body * grid.Cells, grid.Cells);
            var cells = all.SubView(body * grid.Cells, grid.Cells);
            for (var axis = 0; axis < 3; axis++)
            for (var side = -1; side <= 1; side += 2)
            {
                var at = Neighbor(grid, x, y, z, axis, side);
                if (at < 0 || at == i || states[at].Mass == T.Zero)
                    continue;
                var share = T.Max(Share(cells[i], axis, side), Share(cells[at], axis, -side));
                if (share == T.Zero)
                    continue;
                var d = Divide(states[at], material);
                var mass = share * c.Mass * d.Mass / (c.Mass + d.Mass);
                // 運動量は、隣と結ぶ向きの成分だけを交換する。横向きも交換すると、回転する物体の隣どうしの正しい速度の差まで消えて、回転の勢いが失われる。
                var push = Unit(axis) * (Component(d.Velocity - c.Velocity, axis) * mass);
                q.Momentum += push;
                q.Energy += Vec3<T>.Dot(push, d.Velocity + c.Velocity) * TReal.From(0.5) + (Internal(d) - Internal(c)) * mass;
                q.Distortion += (d.Distortion + c.Distortion * -T.One) * mass;
                q.Plastic += (d.Plastic - c.Plastic) * mass;
                q.Crack += (d.Crack - c.Crack) * mass;
                q.Stiff += (d.Stiff - c.Stiff) * mass;
                q.Weak += (d.Weak - c.Weak) * mass;
            }
        }
        to[index] = q;
    }

    /// <summary>質量あたりの全エネルギーから、運動エネルギーを除いた値。</summary>
    private static T Internal(GprCell<T> c) => c.Energy - Vec3<T>.Dot(c.Velocity, c.Velocity) * TReal.From(0.5);

    /// <summary>薄い格子が、axis の方向の side の側の隣とまとまる割合。</summary>
    private static T Share(GprCell<T> c, int axis, int side)
    {
        var thin = T.One - c.Fill * TReal.From(10);
        var length2 = Vec3<T>.Dot(c.Facing, c.Facing);
        if (thin <= T.Zero || length2 == T.Zero)
            return T.Zero;
        var n = Component(c.Facing, axis);
        return n * TReal.From(side) < T.Zero ? thin * n * n / length2 : T.Zero;
    }

    private static void EdgeBlock(Index1D block, int size, GprGrid grid, ArrayView<GprCell<T>> all)
    {
        var end = IntrinsicMath.Min((block + 1) * size, all.IntLength);
        for (var i = block * size; i < end; i++)
            EdgeKernel(i, grid, all);
    }

    /// <summary>表面の格子で、内側の隣との差を延ばして、表面の位置での速度と変形を求める。</summary>
    private static void EdgeKernel(int index, GprGrid grid, ArrayView<GprCell<T>> all)
    {
        int body = index / grid.Cells, i = index % grid.Cells, x = i % grid.X, y = i / grid.X % grid.Y, z = i / (grid.X * grid.Y);
        if (all[index].Mass == T.Zero)
            return;
        var cells = all.SubView(body * grid.Cells, grid.Cells);
        var c = Read(cells, grid, x, y, z, 0, 0);
        var (velocity, distortion) = (c.Velocity, c.Distortion);
        Vec3<T> g0 = default, g1 = default, g2 = default, d = default;
        var area = Length(c.Surface);
        if (area > TReal.From(1e-3))
        {
            var n = c.Surface * (T.One / area);
            // 物体の重心から表面までの距離。
            var distance = (T.Abs(n.X) + T.Abs(n.Y) + T.Abs(n.Z)) * c.Fill * TReal.From(0.5);
            for (var axis = 0; axis < 3; axis++)
            {
                var along = Component(n, axis);
                var inner = Read(cells, grid, x, y, z, axis, along > T.Zero ? -1 : 1);
                if (IsSliver(inner))
                    continue;
                // 値は物体の重心での値とみなすので、重心どうしの間隔で割る。
                var apart = T.One + (along > T.Zero ? Offset(c, axis) - Offset(inner, axis) : Offset(inner, axis) - Offset(c, axis));
                var reach = T.Abs(along) * distance / T.Max(apart, TReal.From(0.5));
                velocity += (c.Velocity - inner.Velocity) * reach;
                var slope = (c.Velocity - inner.Velocity) * ((along > T.Zero ? T.One : -T.One) / T.Max(apart, TReal.From(0.5)));
                var step = (along > T.Zero ? T.One : -T.One) * T.Abs(along) * distance;
                if (axis == 0) { g0 = slope; d.X = step; } else if (axis == 1) { g1 = slope; d.Y = step; } else { g2 = slope; d.Z = step; }
                distortion += (c.Distortion + inner.Distortion * -T.One) * reach;
            }
        }
        // 速度の勾配 G のうち回転の分だけを延ばす: (G - G^T) d / 2。
        var forward = g0 * d.X + g1 * d.Y + g2 * d.Z;
        var back = new Vec3<T>(Vec3<T>.Dot(g0, d), Vec3<T>.Dot(g1, d), Vec3<T>.Dot(g2, d));
        all[index].TurnedVelocity = c.Velocity + (forward - back) * TReal.From(0.5);
        all[index].EdgeVelocity = velocity;
        all[index].EdgeDistortion = distortion;
    }

    /// <summary>axis に垂直な面のうち upper の側から厚さ thickness の中にある質量の密度。格子の平均の密度を1とする。</summary>
    private static T Passing(GprCell<T> c, int axis, bool upper, T thickness)
    {
        var limit = T.One / T.Max(thickness, TReal.From(1e-6));
        if (Vec3<T>.Dot(c.Facing, c.Facing) == T.Zero)
            return c.Fill < TReal.From(0.5) ? limit : T.One;
        var n = Component(c.Facing, axis);
        var part = Plane.Slab<T, TReal>(T.Abs(n), T.Abs(Component(c.Facing, (axis + 1) % 3)), T.Abs(Component(c.Facing, (axis + 2) % 3)), c.Cut, thickness, n > T.Zero == upper);
        return T.Min(part / c.Fill, limit);
    }

    /// <summary>端の扱いに従って移した位置。領域の外で物体が無ければ −1。</summary>
    private static int Wrap(int at, int size, Edge edge)
    {
        if (edge == Edge.Mirror && at < 0) at = -1 - at;
        else if (edge == Edge.Periodic) at = (at + size) % size;
        return at < 0 || at >= size ? -1 : at;
    }

    /// <summary>axis の方向に offset だけ離れた格子の番号。端の扱いに従い、領域の外で物体が無ければ −1。</summary>
    private static int Neighbor(GprGrid grid, int x, int y, int z, int axis, int offset)
    {
        int at = (axis == 0 ? x : axis == 1 ? y : z) + offset, size = axis == 0 ? grid.X : axis == 1 ? grid.Y : grid.Z;
        var edge = axis == 0 ? grid.EdgeX : axis == 1 ? grid.EdgeY : grid.EdgeZ;
        at = Wrap(at, size, edge);
        if (at < 0)
            return -1;
        return axis == 0 ? grid.Index(at, y, z) : axis == 1 ? grid.Index(x, at, z) : grid.Index(x, y, at);
    }

    private static T Unknown => TReal.From(1e6);

    private static void FaceBlock(Index1D block, int size, GprGrid grid, ArrayView<GprMaterial<T>> materials, ArrayView<GprCell<T>> all, ArrayView<GprFace<T>> faces)
    {
        var end = IntrinsicMath.Min((block + 1) * size, all.IntLength);
        for (var i = block * size; i < end; i++)
            FaceKernel(i, grid, materials, all, faces);
    }

    /// <summary>格子の下側の3つの面の力と速度を求める。両側に物体が無い面は書かず、読む側も使わない。</summary>
    private static void FaceKernel(int index, GprGrid grid, ArrayView<GprMaterial<T>> materials, ArrayView<GprCell<T>> all, ArrayView<GprFace<T>> faces)
    {
        int body = index / grid.Cells, i = index % grid.Cells, x = i % grid.X, y = i / grid.X % grid.Y, z = i / (grid.X * grid.Y);
        var cells = all.SubView(body * grid.Cells, grid.Cells);
        var own = cells[i].Mass;
        for (var axis = 0; axis < 3; axis++)
        {
            if (own == T.Zero && MassAt(cells, grid, x, y, z, axis, -1) == T.Zero)
                continue;
            faces[index * 3 + axis] = Between(cells, grid, x, y, z, axis, 0, materials[body]);
        }
    }

    /// <summary>axis の方向に offset だけ離れた格子の、下側の面。</summary>
    private static GprFace<T> Between(ArrayView<GprCell<T>> cells, GprGrid grid, int x, int y, int z, int axis, int offset, GprMaterial<T> material)
    {
        var half = TReal.From(0.5);
        var b = Read(cells, grid, x, y, z, axis, offset - 1);
        var c = Read(cells, grid, x, y, z, axis, offset);
        var (l, r) = (b, c);
        var (before, after) = (default(GprCell<T>), default(GprCell<T>));
        // 片側が真空の面は、面の位置の値を使わない（Face）ので、分布も求めない。
        if (b.Mass > T.Zero && c.Mass > T.Zero)
        {
            (before, after) = (Read(cells, grid, x, y, z, axis, offset - 2), Read(cells, grid, x, y, z, axis, offset + 1));
            l = Extrapolate(before, b, c, half, axis);
            r = Extrapolate(b, c, after, -half, axis);
        }
        var (traction, velocity) = Face(b, c, l, r, axis, material, before, after);
        return new() { Traction = traction, Velocity = velocity };
    }

    private static void LoadBlock(Index1D block, int size, GprGrid grid, ArrayView<PullField<T>> pulls, ArrayView<Vec3<T>> shoves, ArrayView<GprMaterial<T>> materials, ArrayView<GprCell<T>> all, ArrayView<GprFace<T>> faces, ArrayView<GprLoad<T>> loads)
    {
        var end = IntrinsicMath.Min((block + 1) * size, all.IntLength);
        for (var i = block * size; i < end; i++)
            LoadKernel(i, grid, pulls, shoves, materials, all, faces, loads);
    }

    /// <summary>内部の応力、表面の力、重力から、力と速度の勾配を求める。</summary>
    private static void LoadKernel(int index, GprGrid grid, ArrayView<PullField<T>> pulls, ArrayView<Vec3<T>> shoves, ArrayView<GprMaterial<T>> materials, ArrayView<GprCell<T>> all, ArrayView<GprFace<T>> faces, ArrayView<GprLoad<T>> loads)
    {
        int body = index / grid.Cells, i = index % grid.Cells, x = i % grid.X, y = i / grid.X % grid.Y, z = i / (grid.X * grid.Y);
        var material = materials[body];
        var cells = all.SubView(body * grid.Cells, grid.Cells);
        var center = Read(cells, grid, x, y, z, 0, 0);
        var half = TReal.From(0.5);
        var load = new GprLoad<T>();
        T faceX = Unknown, faceY = Unknown, faceZ = Unknown;
        for (var axis = 0; axis < 3; axis++)
        {
            if (center.Mass == T.Zero && MassAt(cells, grid, x, y, z, axis, -1) == T.Zero)
                continue;
            var below = faces[index * 3 + axis];
            var (tBelow, vBelow) = (below.Traction, below.Velocity);
            if (axis == 0) faceX = vBelow.X;
            else if (axis == 1) faceY = vBelow.Y;
            else faceZ = vBelow.Z;
            if (center.Mass == T.Zero)
                continue;
            // 上側の面は、上の格子の下側の面である。領域の端では上の格子が無いので、ここで求める。
            var at = Neighbor(grid, x, y, z, axis, 1);
            var above = at < 0 ? Between(cells, grid, x, y, z, axis, 1, material) : faces[(body * grid.Cells + at) * 3 + axis];
            var (tAbove, vAbove) = (above.Traction, above.Velocity);
            var b = Read(cells, grid, x, y, z, axis, -1);
            var d = Read(cells, grid, x, y, z, axis, 1);
            var (lower, upper) = (Aperture(b, center, axis), Aperture(center, d, axis));
            load.Force += tAbove * upper - tBelow * lower;
            load.Turn += Vec3<T>.Cross(Unit(axis), tAbove * upper + tBelow * lower) * -half;
            load.Power += Vec3<T>.Dot(tAbove, vAbove) * upper - Vec3<T>.Dot(tBelow, vBelow) * lower;
            load.Gradient += Mat3<T>.Outer(vAbove * upper - vBelow * lower, Unit(axis));
        }
        // 表面にかかる力は、接触の力だけである。真空に面した表面では 0 になる。
        var gravity = pulls[body].At(new(TReal.From(x) + half, TReal.From(y) + half, TReal.From(z) + half)) + shoves[index];
        load.Force += center.Push + gravity * center.Mass;
        load.Power += center.Power + Vec3<T>.Dot(gravity, center.Velocity) * center.Mass;
        load.Turn -= center.Couple;
        // 物体が占める領域の境界で速度を積分して、速度の勾配 ∇v を求める。
        if (center.Mass > T.Zero)
            load.Gradient += Mat3<T>.Outer(SurfaceVelocity(center, material.Softened<TReal>(center.Stiff, center.Weak)), center.Surface);
        load.Face = new(faceX, faceY, faceZ);
        loads[index] = load;
    }

    private static void AdvectBlock(Index1D block, int size, GprGrid grid, int axis, T dt, ArrayView<GprCell<T>> all, ArrayView<GprLoad<T>> loads, ArrayView<GprState<T>> from, ArrayView<GprState<T>> to)
    {
        var end = IntrinsicMath.Min((block + 1) * size, all.IntLength);
        for (var i = block * size; i < end; i++)
            AdvectKernel(i, grid, axis, dt, all, loads, from, to);
    }

    /// <summary>物体を axis の方向に1ステップ動かす。</summary>
    private static void AdvectKernel(int index, GprGrid grid, int axis, T dt, ArrayView<GprCell<T>> all, ArrayView<GprLoad<T>> loads, ArrayView<GprState<T>> from, ArrayView<GprState<T>> to)
    {
        int body = index / grid.Cells, i = index % grid.Cells, x = i % grid.X, y = i / grid.X % grid.Y, z = i / (grid.X * grid.Y);
        var cells = all.SubView(body * grid.Cells, grid.Cells);
        var q = from[index];
        // 空の格子では、隣を写し取らずに質量だけを見る。
        if (cells[i].Mass > T.Zero || MassAt(cells, grid, x, y, z, axis, -1) > T.Zero || MassAt(cells, grid, x, y, z, axis, 1) > T.Zero)
        {
            var center = Read(cells, grid, x, y, z, 0, 0);
            var b = Read(cells, grid, x, y, z, axis, -1);
            var d = Read(cells, grid, x, y, z, axis, 1);
            var faces = loads.SubView(body * grid.Cells, grid.Cells);
            var at = Neighbor(grid, x, y, z, axis, 1);
            var above = at < 0 ? Unknown : Component(faces[at].Face, axis);
            q += Moved(Read(cells, grid, x, y, z, axis, -2), b, center, d, Component(loads[index].Face, axis), axis, dt);
            q += Moved(b, center, d, Read(cells, grid, x, y, z, axis, 2), above, axis, dt) * -T.One;
        }
        // 物体が抜けた後に残る、丸め程度の質量は捨てる。
        to[index] = q.Mass > TReal.From(1e-6) ? q : new GprState<T>();
    }

    /// <summary>b と c の間の面を、1ステップで上向きに通る量。</summary>
    private static GprState<T> Moved(GprCell<T> a, GprCell<T> b, GprCell<T> c, GprCell<T> d, T speed, int axis, T dt)
    {
        if (speed == Unknown)
        {
            // 力を求めた時には両側が空だった面。同じステップの前の移動で来た物体の速度で動かす。
            var mass = b.Mass + c.Mass;
            if (mass == T.Zero)
                return new();
            speed = (Component(b.Velocity, axis) * b.Mass + Component(c.Velocity, axis) * c.Mass) / mass;
        }
        var thickness = T.Abs(speed) * dt;
        var shift = (T.One - thickness) * TReal.From(0.5);
        var up = speed >= T.Zero;
        var q = up ? Extrapolate(a, b, c, shift, axis) : Extrapolate(b, c, d, -shift, axis);
        if (q.Mass == T.Zero)
            return new();
        var (from, behind, ahead) = up ? (b, a, c) : (c, d, b);
        var full = TReal.From(0.99);
        // 表面では、通り抜ける厚さの中に物体が占める分だけを移す。内部では、質量の分布の傾きを使う。
        var density = behind.Fill < full || from.Fill < full || ahead.Fill < full
            ? from.Mass * Passing(from, axis, up, thickness)
            : from.Mass + Smooth(from.Mass - behind.Mass, ahead.Mass - from.Mass) * shift;
        var moved = density * speed * dt;
        return new() { Mass = moved, Momentum = q.Velocity * moved, Energy = q.Energy * moved, Distortion = q.Distortion * moved, Plastic = q.Plastic * moved, Released = q.Released * moved, Crack = q.Crack * moved, Stiff = q.Stiff * moved, Weak = q.Weak * moved };
    }

    private static void ShareBlock(Index1D block, int size, GprGrid grid, ArrayView<GprCell<T>> all, ArrayView<GprLoad<T>> loads, ArrayView<GprLoad<T>> shares)
    {
        var end = IntrinsicMath.Min((block + 1) * size, all.IntLength);
        for (var i = block * size; i < end; i++)
            ShareKernel(i, grid, all, loads, shares);
    }

    /// <summary>
    /// 物体がわずかしか占めない格子の力の余りを、周りの格子へ配る分を求める（流束の再配分）。面の力の組が生む偶力も、ここで打ち消す。
    /// </summary>
    /// <remarks>
    /// 薄い層は軽く、力をそのまま受けると1ステップで速度が大きく変わって計算が壊れる。そこで周りの27格子の平均の加速度に寄せ、余った力を周りへ配る。
    /// 周りの格子が1つの剛体として受けるように「平行移動 ＋ 回転」の加速度で配るので、運動量、角運動量、全エネルギーの和が変わらない。
    /// 質量に比例させるだけでは、力の働く位置がずれて、回転の勢いが失われる。
    /// Force は加速度、Turn は角加速度、Power は質量あたりの内部エネルギーの増え方、Gradient は周りの平均の勾配を表す。
    /// </remarks>
    private static void ShareKernel(int index, GprGrid grid, ArrayView<GprCell<T>> all, ArrayView<GprLoad<T>> loads, ArrayView<GprLoad<T>> shares)
    {
        int body = index / grid.Cells, i = index % grid.Cells, x = i % grid.X, y = i / grid.X % grid.Y, z = i / (grid.X * grid.Y);
        shares[index] = new();
        var c = all[index];
        if (c.Mass == T.Zero)
            return;
        var keep = Hold(c);
        var (cells, own) = (all.SubView(body * grid.Cells, grid.Cells), loads.SubView(body * grid.Cells, grid.Cells));
        var sum = new GprLoad<T>();
        var (mass, fill) = (T.Zero, T.Zero);
        Vec3<T> moment = new(), momentum = new(), spin = new();
        T xx = T.Zero, yy = T.Zero, zz = T.Zero, xy = T.Zero, yz = T.Zero, zx = T.Zero;
        for (var k = 0; k < 27; k++)
        {
            int px = x + k % 3 - 1, py = y + k / 3 % 3 - 1, pz = z + k / 9 - 1;
            var at = At(grid, px, py, pz);
            if (at < 0 || cells[at].Mass == T.Zero)
                continue;
            var (m, r) = (cells[at].Mass, Around(k));
            var p = Flip(cells[at].Velocity, Sides(grid, px, py, pz)) * m;
            mass += m;
            moment += r * m;
            momentum += p;
            spin += Vec3<T>.Cross(r, p);
            xx += m * r.X * r.X; yy += m * r.Y * r.Y; zz += m * r.Z * r.Z;
            xy += m * r.X * r.Y; yz += m * r.Y * r.Z; zx += m * r.Z * r.X;
            if (keep >= T.One)
                continue;
            var d = Reflect(own[at], grid, px, py, pz);
            sum.Force += d.Force;
            sum.Power += d.Power;
            sum.Gradient += d.Gradient;
            fill += cells[at].Fill;
        }
        var load = loads[index];
        var (force, power) = (new Vec3<T>(), T.Zero);
        if (keep < T.One)
        {
            force = (load.Force - sum.Force * (c.Mass / mass)) * (T.One - keep);
            power = (load.Power - sum.Power * (c.Mass / mass)) * (T.One - keep);
            shares[index].Gradient = sum.Gradient * (T.One / fill);
        }
        // 重心のまわりの慣性モーメントで、偶力を角加速度に直す。
        var mean = moment * (T.One / mass);
        xx -= mean.X * moment.X; yy -= mean.Y * moment.Y; zz -= mean.Z * moment.Z;
        xy -= mean.X * moment.Y; yz -= mean.Y * moment.Z; zx -= mean.Z * moment.X;
        var turn = Solve(yy + zz, zz + xx, xx + yy, -xy, -yz, -zx, load.Turn * -T.One - Vec3<T>.Cross(mean, force));
        var push = force * (T.One / mass) - Vec3<T>.Cross(turn, mean);
        shares[index].Force = push;
        shares[index].Turn = turn;
        shares[index].Power = (power - Vec3<T>.Dot(push, momentum) - Vec3<T>.Dot(turn, spin)) * (T.One / mass);
    }

    /// <summary>27格子のうち k 番目の、中央から見た位置。</summary>
    private static Vec3<T> Around(int k) => new(TReal.From(k % 3 - 1), TReal.From(k / 3 % 3 - 1), TReal.From(k / 9 - 1));

    /// <summary>対称な行列の連立1次方程式を解く。物体が1点や1直線に集まっていて回せない時は 0。</summary>
    private static Vec3<T> Solve(T xx, T yy, T zz, T xy, T yz, T zx, Vec3<T> b)
    {
        T cx = yy * zz - yz * yz, cy = yz * zx - xy * zz, cz = xy * yz - yy * zx;
        var determinant = xx * cx + xy * cy + zx * cz;
        var size = xx + yy + zz;
        if (determinant <= size * size * size * TReal.From(1e-4))
            return new();
        var scale = T.One / determinant;
        return new((cx * b.X + cy * b.Y + cz * b.Z) * scale,
            (cy * b.X + (xx * zz - zx * zx) * b.Y + (xy * zx - xx * yz) * b.Z) * scale,
            (cz * b.X + (xy * zx - xx * yz) * b.Y + (xx * yy - xy * xy) * b.Z) * scale);
    }

    /// <summary>力を自分で受け止める割合。格子の半分以上を占めていれば 1。</summary>
    private static T Hold(GprCell<T> c) => T.Min(T.One, c.Fill * TReal.From(2));

    private static void ApplyBlock(Index1D block, int size, GprGrid grid, T dt, ArrayView<GprCell<T>> all, ArrayView<GprLoad<T>> loads, ArrayView<GprLoad<T>> shares, ArrayView<GprState<T>> from, ArrayView<GprState<T>> to, ArrayView<GprMaterial<T>> materials)
    {
        var end = IntrinsicMath.Min((block + 1) * size, all.IntLength);
        for (var i = block * size; i < end; i++)
            ApplyKernel(i, grid, dt, all, loads, shares, from, to, materials);
    }

    /// <summary>from に力と変形を加えて to に書く。</summary>
    private static void ApplyKernel(int index, GprGrid grid, T dt, ArrayView<GprCell<T>> all, ArrayView<GprLoad<T>> loads, ArrayView<GprLoad<T>> shares, ArrayView<GprState<T>> from, ArrayView<GprState<T>> to, ArrayView<GprMaterial<T>> materials)
    {
        int body = index / grid.Cells, i = index % grid.Cells, x = i % grid.X, y = i / grid.X % grid.Y, z = i / (grid.X * grid.Y);
        var (c, q) = (all[index], from[index]);
        if (c.Mass > T.Zero)
        {
            var (cells, given) = (all.SubView(body * grid.Cells, grid.Cells), shares.SubView(body * grid.Cells, grid.Cells));
            var (load, own) = (loads[index], shares[index]);
            var (force, power) = (load.Force, load.Power);
            var mass = T.Zero;
            Vec3<T> moment = new(), momentum = new(), spin = new();
            for (var k = 0; k < 27; k++)
            {
                int px = x + k % 3 - 1, py = y + k / 3 % 3 - 1, pz = z + k / 9 - 1;
                var at = At(grid, px, py, pz);
                if (at < 0 || cells[at].Mass == T.Zero)
                    continue;
                var d = Reflect(given[at], grid, px, py, pz);
                var r = Around(k);
                // 配る側から見ると、この格子は −r の位置にある。
                var push = (d.Force - Vec3<T>.Cross(d.Turn, r)) * c.Mass;
                force += push;
                power += Vec3<T>.Dot(push, c.Velocity) + d.Power * c.Mass;
                var p = Flip(cells[at].Velocity, Sides(grid, px, py, pz)) * cells[at].Mass;
                mass += cells[at].Mass;
                moment += r * cells[at].Mass;
                momentum += p;
                spin += Vec3<T>.Cross(r, p);
            }
            // 配った合計を、自分の分から引く。
            force -= own.Force * mass + Vec3<T>.Cross(own.Turn, moment);
            power -= own.Power * mass + Vec3<T>.Dot(own.Force, momentum) + Vec3<T>.Dot(own.Turn, spin);
            q.Momentum += force * dt;
            q.Energy += power * dt;
            // DA/Dt = −A ∇v。
            var keep = Hold(c);
            var gradient = load.Gradient * (keep / c.Fill) + own.Gradient * (T.One - keep);
            q.Distortion += (gradient + c.Distortion * gradient) * (-dt * c.Mass);
            var relaxed = ElasticLaw.Relax<T, TReal>(Unrotated(q.Distortion * (T.One / c.Mass)), q.Plastic * (T.One / c.Mass), q.Crack * (T.One / c.Mass), materials[body].Softened<TReal>(c.Stiff, c.Weak));
            q.Crack += relaxed.Cracked * c.Mass;
            q.Distortion = relaxed.Distortion * c.Mass;
            q.Plastic += relaxed.Flow * c.Mass;
            q.Released += relaxed.Released * c.Mass;
        }
        to[index] = q;
    }

    /// <summary>A から回転を除き、対称な行列に近づける。a と戻り値は A − I。</summary>
    /// <remarks>
    /// 等方的な物体の応力は AᵀA だけで決まり、A の左から回転を掛けても変わらない。回転を残すと、向きの違う隣の格子と
    /// 値を平均した時に、実際には無いひずみが生じる。回転行列を厳密に作るので、ひずみは変わらない。
    /// </remarks>
    private static Mat3<T> Unrotated(Mat3<T> a)
    {
        var quarter = TReal.From(-0.25);
        // 反対称な部分が表す回転の、半分の逆回転。
        T x = (a.M21 - a.M12) * quarter, y = (a.M02 - a.M20) * quarter, z = (a.M10 - a.M01) * quarter;
        var skew = new Mat3<T> { M01 = -z, M02 = y, M10 = z, M12 = -x, M20 = -y, M21 = x };
        var turn = (skew + skew * skew) * (TReal.From(2) / (T.One + x * x + y * y + z * z));
        return a + turn + turn * a;
    }

    private static int At(GprGrid grid, int x, int y, int z)
    {
        int ix = Wrap(x, grid.X, grid.EdgeX), iy = Wrap(y, grid.Y, grid.EdgeY), iz = Wrap(z, grid.Z, grid.EdgeZ);
        return ix < 0 || iy < 0 || iz < 0 ? -1 : grid.Index(ix, iy, iz);
    }

    /// <summary>領域の外の位置 (x, y, z) にある時は、鏡に映した値。</summary>
    private static GprLoad<T> Reflect(GprLoad<T> q, GprGrid grid, int x, int y, int z)
    {
        var s = Sides(grid, x, y, z);
        // 回転の向きは、鏡に映すと、鏡に垂直な軸のまわりだけが変わらない。
        return new() { Force = Flip(q.Force, s), Power = q.Power, Gradient = Flip(q.Gradient, s), Turn = Flip(q.Turn, s) * (s.X * s.Y * s.Z) };
    }

    /// <summary>位置 (x, y, z) が鏡の向こうにある軸では −1、ほかは 1。</summary>
    private static Vec3<T> Sides(GprGrid grid, int x, int y, int z)
        => new(grid.IsMirrored(0, x) ? -T.One : T.One, grid.IsMirrored(1, y) ? -T.One : T.One, grid.IsMirrored(2, z) ? -T.One : T.One);

    private static Vec3<T> Flip(Vec3<T> v, Vec3<T> s) => new(v.X * s.X, v.Y * s.Y, v.Z * s.Z);

    private static Mat3<T> Flip(Mat3<T> a, Vec3<T> s) => new()
    {
        M00 = a.M00, M01 = a.M01 * s.X * s.Y, M02 = a.M02 * s.X * s.Z,
        M10 = a.M10 * s.X * s.Y, M11 = a.M11, M12 = a.M12 * s.Y * s.Z,
        M20 = a.M20 * s.X * s.Z, M21 = a.M21 * s.Y * s.Z, M22 = a.M22,
    };

    private static Vec3<T> Unit(int axis) => new(axis == 0 ? T.One : T.Zero, axis == 1 ? T.One : T.Zero, axis == 2 ? T.One : T.Zero);
    private static T Component(Vec3<T> v, int axis) => axis == 0 ? v.X : axis == 1 ? v.Y : v.Z;

    /// <summary>Read で得る格子の質量だけを読む。鏡に映しても質量は変わらない。</summary>
    private static T MassAt(ArrayView<GprCell<T>> cells, GprGrid grid, int x, int y, int z, int axis, int offset)
    {
        var at = Neighbor(grid, x, y, z, axis, offset);
        return at < 0 ? T.Zero : cells[at].Mass;
    }

    /// <summary>axis の方向に offset だけ離れた格子。領域の外は、端の扱いに従って内側の格子から作る。</summary>
    private static GprCell<T> Read(ArrayView<GprCell<T>> cells, GprGrid grid, int x, int y, int z, int axis, int offset)
    {
        var at = Neighbor(grid, x, y, z, axis, offset);
        if (at < 0)
            return new();
        var c = cells[at];
        return grid.IsMirrored(axis, (axis == 0 ? x : axis == 1 ? y : z) + offset) ? Reflect(c, axis) : c;
    }

    /// <summary>位置 (x, y, z) の格子。領域の外は Read と同じく扱う。</summary>
    private static GprCell<T> Look(ArrayView<GprCell<T>> cells, GprGrid grid, int x, int y, int z)
    {
        var at = At(grid, x, y, z);
        if (at < 0)
            return new();
        var c = cells[at];
        if (grid.IsMirrored(0, x)) c = Reflect(c, 0);
        if (grid.IsMirrored(1, y)) c = Reflect(c, 1);
        if (grid.IsMirrored(2, z)) c = Reflect(c, 2);
        return c;
    }

    /// <summary>axis に垂直な鏡に映した格子。</summary>
    private static GprCell<T> Reflect(GprCell<T> c, int axis)
    {
        // 面に垂直な速度と、A の「垂直と平行が1つずつ」の成分は、鏡に映すと符号が変わる。
        var n = Unit(axis);
        var s = new Vec3<T>(T.One - n.X - n.X, T.One - n.Y - n.Y, T.One - n.Z - n.Z);
        c.Velocity = Flip(c.Velocity, s);
        c.Facing = Flip(c.Facing, s);
        c.Surface = Flip(c.Surface, s);
        c.Push = Flip(c.Push, s);
        c.Drag = Flip(c.Drag, s);
        c.Distortion = Flip(c.Distortion, s);
        c.EdgeVelocity = Flip(c.EdgeVelocity, s);
        c.EdgeDistortion = Flip(c.EdgeDistortion, s);
        c.TurnedVelocity = Flip(c.TurnedVelocity, s);
        return c;
    }

    /// <summary>物体の重心の、格子の中心からのずれ。表面の格子では内側へ寄る。</summary>
    private static T Offset(GprCell<T> c, int axis)
    {
        var length2 = Vec3<T>.Dot(c.Facing, c.Facing);
        return length2 == T.Zero ? T.Zero : Component(c.Facing, axis) * (c.Fill - T.One) * TReal.From(0.5) / length2;
    }

    /// <summary>物体が無いか、わずかしか無く、傾きを決めるのに使えない格子か。</summary>
    private static bool IsSliver(GprCell<T> c) => c.Fill < TReal.From(0.2);

    /// <summary>格子 c の中の分布を隣の a、b から決め、中心から shift だけ離れた位置での、質量以外の値を求める。</summary>
    private static GprCell<T> Extrapolate(GprCell<T> a, GprCell<T> c, GprCell<T> b, T shift, int axis)
    {
        var (noLeft, noRight) = (IsSliver(a), IsSliver(b));
        if (c.Mass == T.Zero || noLeft && noRight)
            return c;
        // 値は物体の重心での値とみなし、重心どうしの間隔で傾きを決める。
        var at = Offset(c, axis);
        var (dl, dr) = (Difference(a, c, T.One + at - Offset(a, axis)), Difference(c, b, T.One + Offset(b, axis) - at));
        // 片側に物体がほとんど無ければ、物体のある側の傾きをそのまま延ばす。
        if (noLeft) dl = dr;
        if (noRight) dr = dl;
        shift -= at;
        c.Energy += Smooth(dl.Energy, dr.Energy) * shift;
        c.Plastic += Smooth(dl.Plastic, dr.Plastic) * shift;
        c.Velocity += Smooth(dl.Velocity, dr.Velocity) * shift;
        var (l, r) = (dl.Distortion, dr.Distortion);
        c.Distortion += new Mat3<T>
        {
            M00 = Smooth(l.M00, r.M00), M01 = Smooth(l.M01, r.M01), M02 = Smooth(l.M02, r.M02),
            M10 = Smooth(l.M10, r.M10), M11 = Smooth(l.M11, r.M11), M12 = Smooth(l.M12, r.M12),
            M20 = Smooth(l.M20, r.M20), M21 = Smooth(l.M21, r.M21), M22 = Smooth(l.M22, r.M22),
        } * shift;
        return c;
    }

    /// <summary>l から r への差を、間隔 apart で割った傾き。</summary>
    private static (T Energy, Vec3<T> Velocity, Mat3<T> Distortion, T Plastic) Difference(GprCell<T> l, GprCell<T> r, T apart)
    {
        var inverse = T.One / T.Max(apart, TReal.From(0.5));
        return ((r.Energy - l.Energy) * inverse, (r.Velocity - l.Velocity) * inverse, (r.Distortion + l.Distortion * -T.One) * inverse, (r.Plastic - l.Plastic) * inverse);
    }

    private static Vec3<T> Smooth(Vec3<T> l, Vec3<T> r) => new(Smooth(l.X, r.X), Smooth(l.Y, r.Y), Smooth(l.Z, r.Z));

    /// <summary>
    /// 両隣との差から決める傾き。差が大きく違う所（衝撃波）では小さい方に寄せて振動を防ぎ、
    /// なめらかな所では平均になって2次精度を保つ。
    /// </summary>
    private static T Smooth(T l, T r)
    {
        var small = TReal.From(1e-3);
        var (l2, r2) = (l * l, r * r);
        return ((r2 + small) * l + (l2 + small) * r) / (l2 + r2 + small + small);
    }

    /// <summary>
    /// 面の両側の格子の応力の差が、隣の面の差と逆向きになる度合い。0 なら同じ向き（解けている勾配）、1 なら交互に並ぶ。
    /// </summary>
    /// <param name="before">lower のさらに下の格子。物体が無ければ数えない。</param>
    /// <param name="after">upper のさらに上の格子。</param>
    private static T Alternation(GprCell<T> before, GprCell<T> lower, GprCell<T> upper, GprCell<T> after, Vec3<T> normal, GprMaterial<T> material)
    {
        var below = ElasticLaw.Stress<T, TReal>(lower.Distortion, material, lower.Damage) * normal;
        var above = ElasticLaw.Stress<T, TReal>(upper.Distortion, material, upper.Damage) * normal;
        var here = above - below;
        var size = Vec3<T>.Dot(here, here) + TReal.From(1e-30);
        var against = T.Zero;
        if (before.Mass > T.Zero)
            against += T.Max(T.Zero, -Vec3<T>.Dot(here, below - ElasticLaw.Stress<T, TReal>(before.Distortion, material, before.Damage) * normal) / size);
        if (after.Mass > T.Zero)
            against += T.Max(T.Zero, -Vec3<T>.Dot(here, ElasticLaw.Stress<T, TReal>(after.Distortion, material, after.Damage) * normal - above) / size);
        return T.Min(T.One, against * TReal.From(0.5));
    }

    /// <summary>
    /// 面にかかる力（面積あたり）と、面の速度。弾性波のリーマン問題を線形化して解く。
    /// </summary>
    /// <param name="lower">面の下側の格子の平均の値。</param>
    /// <param name="upper">面の上側の格子の平均の値。</param>
    /// <param name="l">面の位置での、下側の値。</param>
    /// <param name="r">面の位置での、上側の値。</param>
    private static (Vec3<T> Traction, Vec3<T> Velocity) Face(GprCell<T> lower, GprCell<T> upper, GprCell<T> l, GprCell<T> r, int axis, GprMaterial<T> material, GprCell<T> before, GprCell<T> after)
    {
        if (lower.Mass == T.Zero && upper.Mass == T.Zero)
            return (new(), new());
        // 面の硬さは、物のある側の格子の倍率（両側にあれば平均）。
        var share = lower.Mass > T.Zero && upper.Mass > T.Zero ? TReal.From(0.5) : T.One;
        material = material.Softened<TReal>(
            ((lower.Mass > T.Zero ? lower.Stiff : T.Zero) + (upper.Mass > T.Zero ? upper.Stiff : T.Zero)) * share,
            ((lower.Mass > T.Zero ? lower.Weak : T.Zero) + (upper.Mass > T.Zero ? upper.Weak : T.Zero)) * share);
        Vec3<T> velocity, traction = new();
        if (lower.Mass == T.Zero || upper.Mass == T.Zero)
            // 片側が真空なら力はかからず、表面が進む分だけ質量が移る。
            velocity = SurfaceVelocity(lower.Mass == T.Zero ? upper : lower, material);
        else
        {
            var normal = Unit(axis);
            var (tl, tr) = (ElasticLaw.Stress<T, TReal>(l.Distortion, material, l.Damage) * normal, ElasticLaw.Stress<T, TReal>(r.Distortion, material, r.Damage) * normal);
            var jump = r.Velocity - l.Velocity;
            var speeds = new Vec3<T>(material.ShearSpeed, material.ShearSpeed, material.ShearSpeed) + normal * (material.LongitudinalSpeed - material.ShearSpeed);
            var (half, density) = (TReal.From(0.5), material.Density);
            // 傷んだ面は、ずれと、離れる向きの速さの差を伝えない。押し合う向きは伝える。応力の差から足す速度も、傷んだ分だけ減らす。
            var damage = T.Max(lower.Damage, upper.Damage);
            // リーマン問題の解の速度には、応力の差に比例する分もある。これを省くと、隣どうしで交互に変わる応力が力にも
            // 速度にも現れず、減らないまま積み上がって、大きく揺れる物や回る物が壊れる。なめらかな所では両側の値がそろうので、
            // この項は格子を細かくすると消える。
            // 全部加えると、ぶつかって跳ね返る時の勢いまで熱になるため、差が小さい所では差に比例して弱める
            // （足す速度は、応力の差の2乗に比例する）。
            var step = tr - tl;
            var part = T.Min(T.One, Length(step) / (density * material.ShearSpeed2 * TReal.From(roughStrain) + TReal.From(1e-30)));
            // 解けている勾配にも全部加えると、ぶつかった勢いが熱になる（反発係数が下がる）。交互の成分が無ければ弱める。
            // 交互の成分だけに限ると、大きく揺れる球や回る球が壊れるので、大きな差には交互でなくても加える。
            var steep = T.Min(T.One, Length(step) / (density * material.ShearSpeed2 * TReal.From(steepStrain) + TReal.From(1e-30)));
            // 弱めても速度がほとんど変わらない面（ほとんどの面）では、隣の応力を求めない。
            if (part - steep > TReal.From(1e-3))
                part = T.Max(part * Alternation(before, lower, upper, after, normal, material), steep);
            velocity = (l.Velocity + r.Velocity) * half + new Vec3<T>(step.X / speeds.X, step.Y / speeds.Y, step.Z / speeds.Z) * (half / density) * (part * (T.One - damage));
            if (damage > T.Zero)
            {
                var across = Vec3<T>.Dot(jump, normal);
                var kept = across < T.Zero ? normal * across : new();
                jump = (jump - kept) * (T.One - damage) + kept;
            }
            traction = (tl + tr + new Vec3<T>(jump.X * speeds.X, jump.Y * speeds.Y, jump.Z * speeds.Z) * density) * half;
        }

        return (traction, velocity);
    }
}
