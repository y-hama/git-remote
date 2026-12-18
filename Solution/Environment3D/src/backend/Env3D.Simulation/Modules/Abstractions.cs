using Env3D.Compute;
using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;

namespace Env3D.Simulation.Modules;

/// <summary>モジュールの計算状態 (SoA)。設計 01 §3.2。</summary>
public interface IModuleState : IDisposable
{
    ModuleId Module { get; }
    /// <summary>公開用の複製 (ダブルバッファ)。destination は同じモジュールが作った状態。</summary>
    void CopyTo(IModuleState destination);
    /// <summary>空の複製先を作る (公開用バッファの確保)。</summary>
    IModuleState CreateEmptyLike();
    void WriteSnapshot(ISnapshotWriter writer);
    void ReadSnapshot(ISnapshotReader reader);
    /// <summary>この状態に含まれるエンティティ (添字順)。</summary>
    IReadOnlyList<EntityId> Entities { get; }
}

/// <summary>スナップショットの書き込み先 (実装は S01-T08)。</summary>
public interface ISnapshotWriter
{
    void Write(string key, ReadOnlySpan<double> values);
    void Write(string key, ReadOnlySpan<long> values);
}

public interface ISnapshotReader
{
    double[] ReadDoubles(string key);
    long[] ReadLongs(string key);
}

/// <summary>描画プリミティブの提供 (中身は S02 で定義)。</summary>
public interface IRenderContributor { }

/// <summary>モジュール固有の操作の処理 (例: 物体を引っ張る)。</summary>
public interface ICommandHandler
{
    string CommandType { get; }
    /// <summary>操作履歴の中身からコマンドを作る (精密再計算で使う)。</summary>
    Control.ISimCommand Create(System.Text.Json.JsonElement payload);
}

/// <summary>監視量の種類 (設計 01 §7.1)。</summary>
public enum InvariantKind
{
    /// <summary>保存量 (例: エネルギー)。基準値からの相対変化を見る。</summary>
    Conserved,
    /// <summary>収支 (散逸・流入出を含めて保存)。Evaluate は「現在値 + 累積散逸」を返す。</summary>
    Balance,
    /// <summary>0 であるべき量 (例: 拘束違反、∇·B)。大きさ / Scale を見る。</summary>
    Constraint,
}

/// <summary>監視量。設計 01 §7.1。</summary>
public interface IInvariant
{
    string Key { get; }
    string DisplayName { get; }
    InvariantKind Kind { get; }
    /// <summary>相対誤差の分母に使う代表値。</summary>
    double Scale(IModuleState s);
    /// <summary>決定的な集計で計算する。</summary>
    double Evaluate(IModuleState s);
    /// <summary>今の状態で評価の対象か (例: 運動量は外力がないときだけ)。対象外の間は誤差を 0 とし、表示で「対象外」とする。</summary>
    bool IsApplicable(IModuleState s) => true;
}

/// <summary>近似の適用範囲の判定結果。</summary>
public sealed record ValidityResult(bool InRange, string? Reason = null, IReadOnlyList<EntityId>? Entities = null)
{
    public static readonly ValidityResult Ok = new(true);
    public static ValidityResult Out(string reason, params EntityId[] entities) => new(false, reason, entities);
}

/// <summary>
/// 近似の宣言 (設計 01 §7.2)。Check が null なら常に範囲内とみなす (判定は文書のみ)。
/// InUse が false を返すシーンでは使っていないので一覧に載せない (null なら常に載せる)。
/// </summary>
public sealed record ApproximationDescriptor(
    string Key, string DisplayName, string Description, string ValidityText,
    Func<IModuleState?, ValidityResult>? Check = null, Func<IModuleState?, bool>? InUse = null);

/// <summary>精密再計算の細かさ (設計 06 §6.3)。TimeFactor: 時間刻みを 1/TimeFactor に、SpaceFactor: 空間の分割を SpaceFactor 倍に。</summary>
public sealed record Refinement(int TimeFactor, int SpaceFactor = 1)
{
    public static readonly int[] AllowedTimeFactors = [2, 4, 8];
    public bool IsValid => AllowedTimeFactors.Contains(TimeFactor) && SpaceFactor is 1 or 2;
}

/// <summary>物理モジュールの差し込み口。設計 01 §4。</summary>
public interface IPhysicsModule
{
    ModuleId Id { get; }
    string DisplayName { get; }
    IReadOnlyList<IComponentSchema> Components { get; }
    IReadOnlyList<ModuleId> DependsOn { get; }
    IModuleState Compile(SceneDocument scene, ModuleContext ctx);
    IModuleStepper CreateStepper(ModuleContext ctx);
    IReadOnlyList<IInvariant> Invariants(IModuleState s);
    IReadOnlyList<ApproximationDescriptor> Approximations { get; }
    IRenderContributor? Render { get; }
    IReadOnlyList<ICommandHandler> CommandHandlers { get; }
}

public interface IModuleStepper
{
    /// <summary>安定条件から決まる最大刻み。制限がなければ double.PositiveInfinity。</summary>
    double MaxStableDt(IModuleState s);
    /// <summary>
    /// ステップの初めに、すべてのモジュールの Step より前に呼ばれる (S13-T08)。ほかのモジュールが読む連成の量 (電荷の位置など) を
    /// ここで写しておく。ステップ中はどのモジュールもこの写しを読むので、連成の結果がモジュールの実行順に依らない。
    /// </summary>
    void PrepareCoupling(IModuleState s, StepContext ctx) { }
    void Step(IModuleState s, StepContext ctx);
}

public interface IAdaptiveQuality { }

/// <summary>
/// 精密再計算に対応するモジュール (設計 01 §4, 06 §6.3)。シーン設定の基本刻みは呼び出し側が 1/TimeFactor にする。
/// モジュールは自分の刻みの制限 (安定条件)・分解能を同じ割合で細かくした版を返す。
/// </summary>
public interface IRefinable
{
    /// <summary>細かくした設定で動くモジュール (同じ Id)。</summary>
    IPhysicsModule Refined(Refinement r);
    /// <summary>シーンのうちこのモジュールが持つ分解能 (メッシュの分割など) を細かくする。</summary>
    void RefineScene(SceneDocument scene, Refinement r);
}

/// <summary>モジュールのコンパイル・ステップに渡す共通情報。</summary>
public sealed class ModuleContext(SceneDocument scene, ComputeDevice? device)
{
    public SceneDocument Scene { get; } = scene;
    public ComputeDevice? Device { get; } = device;
}

/// <summary>
/// 物体の姿勢を公開する状態 (物理モジュールが動かす物体の位置を描画に渡す。設計 01 §3.3)。
/// 姿勢はエンティティの原点の位置と回転 (シーンの Transform と同じ意味。拡大は含まない)。
/// </summary>
public interface IPoseState
{
    void ReadPoses(Action<EntityId, Vec3d, Quatd> sink);
}

/// <summary>物体の位置 (重心)・速度・角速度 (世界系) を公開する状態 (CSV 出力、設計 06 §6.1)。変形体は頂点の重心と、その速度、角速度 0。</summary>
public interface IKinematicsState
{
    void ReadKinematics(Action<EntityId, Vec3d, Vec3d, Vec3d> sink);
}

/// <summary>
/// 変形した表面を公開する状態 (変形体の描画。設計 05 §4)。頂点は世界座標、三角形は外向き。
/// </summary>
public interface ISurfaceState
{
    void ReadSurfaces(Action<EntityId, Vec3d[], int[]> sink);
}

/// <summary>
/// 環境 (組み込みの環境モジュール、設計 01 §4) の状態。一様重力の持ち主 (S13-T07)。
/// 各モジュールはシーン設定ではなく StepContext.Environment から重力を読む (S11 で重力場に差し替えられるように)。
/// </summary>
public interface IEnvironmentState
{
    /// <summary>一様重力の加速度 (m/s²)。</summary>
    Vec3d Gravity { get; }
}

/// <summary>
/// 外部の電場・磁場を公開する状態 (設計 07 §3)。電磁気学のモジュールが持ち、電荷を持つ剛体を積分するモジュールが読む。
/// </summary>
public interface IElectromagneticFieldSource
{
    bool HasField { get; }
    void Field(Vec3d x, double t, out Vec3d e, out Vec3d b);
}

/// <summary>
/// 電荷を公開する状態 (07 §3、S13-T08)。電荷を持つ剛体と、場を作る荷電粒子が公開し、ほかのモジュールがクーロン力の源として読む。
/// ステップ中に読むのは Coupling (ステップの初めの写し) だけ。ReadCharges は今の位置 (監視・表示用)。
/// </summary>
public interface IChargeSource
{
    /// <summary>電荷を持つものがあるか (シーンで決まる)。</summary>
    bool HasCharges { get; }
    /// <summary>ステップの初めの電荷の写し (PrepareCoupling で更新する)。</summary>
    ChargeSnapshot Coupling { get; }
    /// <summary>今の位置の電荷。位置は電荷の位置 (剛体は重心)。</summary>
    void ReadCharges(Action<EntityId, Vec3d, double> sink);
}

/// <summary>
/// 流体と力をやり取りする剛体 (S09-T03)。物体モジュールの状態が公開し、PrepareCoupling でステップの初めの重心・向き・速度・角速度を写す。
/// 流体は写しを必要な時刻へ外挿して境界粒子を動かし、受けた力とトルクを ForceAccumulator (受け渡し型、1 ステップ遅れ) に書く。
/// </summary>
public interface IRigidCouplingSource
{
    RigidSnapshot RigidCoupling { get; }
}

/// <summary>液体と力・熱をやり取りする変形体を持つ側 (物体モジュール、S09-T10)。</summary>
public interface ISoftCouplingSource
{
    SoftSnapshot SoftCoupling { get; }
}

/// <summary>
/// ステップの初めの変形体の写し (S09-T10)。頂点の位置・速度・温度は物体の通し番号 (Bodies の範囲) で、
/// 基準形状 (初めの配置の世界座標) と四面体 (頂点の通し番号 4 つずつ) は作ったときのまま変わらない (参照で持つ)。
/// </summary>
public sealed class SoftSnapshot
{
    public double Time { get; private set; }
    public EntityId[] Ids { get; private set; } = [];
    public int[] NodeStart { get; private set; } = [];
    public int[] NodeCount { get; private set; } = [];
    public int[] TetStart { get; private set; } = [];
    public int[] TetCount { get; private set; } = [];
    public Vec3d[] Rest { get; private set; } = [];
    public int[] Tets { get; private set; } = [];
    public Vec3d[] X { get; private set; } = [];
    public Vec3d[] V { get; private set; } = [];
    public double[] T { get; private set; } = [];
    public int Count => Ids.Length;

    /// <summary>物体の並びと基準形状を決める (形が変わらない間は 1 度だけ)。</summary>
    public void Define(EntityId[] ids, int[] nodeStart, int[] nodeCount, int[] tetStart, int[] tetCount, Vec3d[] rest, int[] tets)
    {
        Ids = ids; NodeStart = nodeStart; NodeCount = nodeCount; TetStart = tetStart; TetCount = tetCount; Rest = rest; Tets = tets;
    }

    /// <summary>ステップの初めの頂点の位置・速度・温度を写す (temperature が空なら 0)。</summary>
    public void Capture(double time, ReadOnlySpan<Vec3d> x, ReadOnlySpan<Vec3d> v, ReadOnlySpan<double> temperature)
    {
        Time = time;
        if (X.Length != x.Length) { X = new Vec3d[x.Length]; V = new Vec3d[x.Length]; T = new double[x.Length]; }
        x.CopyTo(X); v.CopyTo(V);
        if (temperature.Length == x.Length) temperature.CopyTo(T); else Array.Clear(T);
    }

    public int IndexOf(EntityId id) => Array.IndexOf(Ids, id);
}

/// <summary>剛体と力をやり取りする側 (流体、S09-T03)。全体のエネルギー収支 (system.energyBalance) を見るかの判定に使う。</summary>
public interface IRigidCouplingSink
{
    int CoupledBodies { get; }
}

/// <summary>
/// ステップの初めの剛体の写し (S09-T03)。X は重心、Q は形状の向き (エンティティの姿勢の回転)、Com はエンティティの原点から見た重心 (形状の局所座標)。
/// 形状の局所の点 p の世界の位置は X + Q (p − Com)。
/// </summary>
public sealed class RigidSnapshot
{
    public double Time { get; private set; }
    public int Count { get; private set; }
    public EntityId[] Ids { get; private set; } = [];
    public Vec3d[] X { get; private set; } = [];
    public Quatd[] Q { get; private set; } = [];
    public Vec3d[] Com { get; private set; } = [];
    public Vec3d[] V { get; private set; } = [];
    public Vec3d[] W { get; private set; } = [];
    /// <summary>温度 (K、S09-T05: 液体との熱のやり取り)。</summary>
    public double[] T { get; private set; } = [];
    /// <summary>質量 (kg、S09-T07: 気体の重力源)。</summary>
    public double[] Mass { get; private set; } = [];

    public void Begin(double time) { Time = time; Count = 0; }

    public void Add(EntityId id, Vec3d x, Quatd q, Vec3d com, Vec3d v, Vec3d w, double temperature = 0, double mass = 0)
    {
        if (Count == X.Length)
        {
            int n = Math.Max(4, 2 * X.Length);
            var a = Ids; var b = X; var c = Q; var d = Com; var e = V; var f = W; var g = T; var h = Mass;
            Array.Resize(ref a, n); Array.Resize(ref b, n); Array.Resize(ref c, n); Array.Resize(ref d, n); Array.Resize(ref e, n); Array.Resize(ref f, n); Array.Resize(ref g, n); Array.Resize(ref h, n);
            Ids = a; X = b; Q = c; Com = d; V = e; W = f; T = g; Mass = h;
        }
        Ids[Count] = id; X[Count] = x; Q[Count] = q; Com[Count] = com; V[Count] = v; W[Count] = w; T[Count] = temperature; Mass[Count] = mass; Count++;
    }

    public int IndexOf(EntityId id) => Array.IndexOf(Ids, id, 0, Count);

    /// <summary>時刻 t の重心と向き (重心は速度で、向きは角速度で 1 次に外挿)。</summary>
    public (Vec3d X, Quatd Q) PoseAt(int i, double t)
    {
        double dt = t - Time;
        var w = W[i];
        double a = w.Length * dt;
        if (a == 0) return (X[i] + dt * V[i], Q[i]);
        var axis = w / w.Length;
        double s = Math.Sin(0.5 * a);
        var r = new Quatd(axis.X * s, axis.Y * s, axis.Z * s, Math.Cos(0.5 * a));
        return (X[i] + dt * V[i], (r * Q[i]).Normalized());
    }
}

/// <summary>
/// ステップの初めの電荷の位置・速度・電荷量 (S13-T08)。読む側は、必要な時刻の位置を速度で 1 次に外挿する
/// (x(t) ≈ x0 + (t − t0) v0。中点や終わりの力の誤差が刻みの 2 乗になり、全体として 2 次の精度)。
/// </summary>
public sealed class ChargeSnapshot
{
    public double Time { get; private set; }
    public int Count { get; private set; }
    public Vec3d[] X { get; private set; } = [];
    public Vec3d[] V { get; private set; } = [];
    public double[] Q { get; private set; } = [];

    public void Begin(double time) { Time = time; Count = 0; }

    public void Add(Vec3d x, Vec3d v, double q)
    {
        if (Count == X.Length)
        {
            int n = Math.Max(4, 2 * X.Length);
            var x2 = X; var v2 = V; var q2 = Q;
            Array.Resize(ref x2, n); Array.Resize(ref v2, n); Array.Resize(ref q2, n);
            X = x2; V = v2; Q = q2;
        }
        X[Count] = x; V[Count] = v; Q[Count] = q; Count++;
    }

    /// <summary>時刻 t の位置 (ステップの初めの位置から速度で外挿)。</summary>
    public Vec3d PositionAt(int i, double t) => X[i] + (t - Time) * V[i];

    /// <summary>
    /// 時刻 t に点 x に作る電場 k Σ q (x − xj)/|x − xj|³ (直接総和、番号順に足す: 決定的)。
    /// 同じ位置 (r = 0) の電荷は除く。
    /// </summary>
    public Vec3d FieldAt(Vec3d x, double t, double k)
    {
        var e = Vec3d.Zero;
        for (int j = 0; j < Count; j++)
        {
            var r = x - PositionAt(j, t); double r2 = r.LengthSquared;
            if (r2 > 0) e += r * (k * Q[j] / (r2 * Math.Sqrt(r2)));
        }
        return e;
    }
}

/// <summary>
/// 全体のエネルギーの収支 (S13-T08) に加わるモジュールの状態。Energy はモジュールが持つ力学的エネルギー (散逸した分を含む)、
/// ExternalInput は系の外 (外部の場・重力・熱浴・引っ張りなど) から受けた仕事の累計。ほかのモジュールとの連成で受けた仕事は含めない
/// (連成は全体の収支の中でやり取りされる)。
/// </summary>
public interface IEnergyAccount
{
    bool HasEnergy { get; }
    double Energy { get; }
    double ExternalInput { get; }
}

/// <summary>
/// 熱の環境 (設計 08 §3、S08-T02): 熱浴と容器の壁。統計力学のモジュールの状態が公開し、粒子を持つモジュールが自分のステップの中で呼ぶ
/// (問い合わせ型。電磁場の IElectromagneticFieldSource と同じ形)。粒子の番号 index は、その粒子群の中の番号 (乱数の決定に使う)。
/// どちらも、粒子に与えたエネルギー (J) を返す (粒子を持つモジュールは外からの仕事として数える)。
/// </summary>
public interface IThermalEnvironment
{
    bool HasBath { get; }
    bool HasWalls { get; }
    /// <summary>ランジュバン熱浴の摩擦と揺らぎを h だけ与える (オルンシュタイン・ウーレンベック過程の厳密な解)。</summary>
    double ApplyBath(EntityId set, long step, double h, Vec3d[] x, Vec3d[] v, int start, int count, Func<int, double> mass);
    /// <summary>容器の壁の外に出た粒子を跳ね返す (鏡面、または壁の温度の分布で出し直す拡散反射)。</summary>
    double ApplyWalls(EntityId set, long step, Vec3d[] x, Vec3d[] v, int start, int count, Func<int, double> mass);
    /// <summary>物体の表面と熱をやり取りする熱浴があるか (S08-T03)。</summary>
    bool HasConvection { get; }
    /// <summary>点 x の物体の表面の熱伝達係数 h (W/(m²·K)) と周りの温度 (K)。熱浴の範囲の外なら false。</summary>
    bool Convection(Vec3d x, out double h, out double temperature);
    /// <summary>放射の環境 (物体のない方向) の温度 (K、S08-T04)。指定がなければ 0 K。</summary>
    double RadiationEnvironmentTemperature => 0;
}

/// <summary>決まった数の組から作る乱数 (設計 01 §6.4。並列でも順に依らず同じ値)。</summary>
public static class CounterRandom
{
    private static ulong Mix(ulong z)
    {
        z += 0x9E3779B97F4A7C15UL;
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9UL;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBUL;
        return z ^ (z >> 31);
    }

    /// <summary>(a, b, c, d) から決まる (0, 1) の一様乱数。</summary>
    public static double Uniform(ulong a, ulong b, ulong c, ulong d)
    {
        ulong z = Mix(Mix(Mix(Mix(a) ^ b) ^ c) ^ d);
        return ((z >> 11) + 0.5) * (1.0 / 9007199254740992.0);
    }

    /// <summary>(a, b, c, d) から決まる標準正規乱数 (ボックス・ミュラー法)。</summary>
    public static double Gaussian(ulong a, ulong b, ulong c, ulong d)
    {
        double u1 = Uniform(a, b, c, 2 * d), u2 = Uniform(a, b, c, 2 * d + 1);
        return Math.Sqrt(-2 * Math.Log(u1)) * Math.Cos(2 * Math.PI * u2);
    }
}

/// <summary>多数の質点 (粒子群) を公開する状態 (描画で小さな球として描く)。位置は世界座標、半径は見た目だけのもの。</summary>
public interface IParticleState
{
    void ReadParticles(Action<EntityId, Vec3d[], double> sink);
}

/// <summary>粒子ごとの物理量を出す状態 (粒子群の色分け表示。値は ReadParticles と同じ粒子の順)。量の一覧は IQuantityState の Quantities。</summary>
public interface IParticleQuantityState
{
    void ReadParticleQuantity(string key, Action<EntityId, double[]> perParticle);
}

/// <summary>色分け表示できる物理量 (設計 04 §2 の表示モード、05 §4)。Unit は SI の記号。</summary>
public sealed record QuantityInfo(string Key, string DisplayName, string Unit);

/// <summary>物理量の色分け表示に値を出す状態。</summary>
public interface IQuantityState
{
    IReadOnlyList<QuantityInfo> Quantities { get; }
    /// <summary>
    /// 値を読む。物体全体で 1 つの値 (剛体など) は perBody、表面の頂点ごとの値は perSurfaceVertex
    /// (ISurfaceState.ReadSurfaces と同じ頂点の順) に渡す。その量を持たない物体は呼ばない。
    /// </summary>
    void ReadQuantity(string key, Action<EntityId, double> perBody, Action<EntityId, double[]> perSurfaceVertex);
}
