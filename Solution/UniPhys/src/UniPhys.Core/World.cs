using System.Collections.Immutable;

namespace UniPhys.Core;

/// <summary>1つの物体、または「一体」グループの、今の状態。SI 単位。</summary>
public sealed record BodyReport(Vector3D Velocity, Vector3D AngularVelocity, double Mass, double KineticEnergy, double ElasticEnergy)
{
    /// <summary>平均と最高の温度 [K]。温度を計算しない物体では null。</summary>
    public (double Mean, double Highest)? Temperature { get; init; }
    /// <summary>固定した物（地面など）から受けた力積の、初めからの積み上げ: 面に垂直、摩擦 [N·s]、垂直な力積で重み付けした滑りの速さ。数えない計算では null。</summary>
    public (double Normal, double Friction, double Slip)? Ground { get; init; }
    /// <summary>融けた割合。融けない物体では null。</summary>
    public double? Melted { get; init; }
    /// <summary>重心の位置（ワールド座標 [m]）。求めない物体（流体など）では null。</summary>
    public Vector3D? Center { get; init; }
    /// <summary>温度のむらによる、最も大きい動き [m]（全体の移動と回転を除く）と、最も大きい相当応力 [Pa]。求めない物体では null。</summary>
    public (double Move, double Stress)? Strain { get; init; }
    /// <summary>閉じ込めた気体の圧力 [Pa] と体積 [m³]。気体でなければ null。</summary>
    public (double Pressure, double Volume)? Gas { get; init; }
    /// <summary>コイルの電流 [A] と、磁場の変化で生まれた電圧 [V]。コイルでない物体では null。</summary>
    public (double Current, double Voltage)? Circuit { get; init; }
    /// <summary>関節の今の状態。関節でなければ null。</summary>
    public JointReport? Joint { get; init; }
    /// <summary>荷電粒子がいる所の磁場の強さ [T]。荷電粒子でない物体では null。</summary>
    public double? Magnetic { get; init; }
    /// <summary>全部のアンテナが送り出している電力 [W] の、直前の1周期の平均。アンテナでない物体では null。</summary>
    public double? Radiated { get; init; }
    /// <summary>過去の動き。新しい順。今の速さのまま来たのなら空。光が届くまでの遅れを描くのに使う。</summary>
    public ImmutableArray<Passage> Past { get; init; } = [];
}

/// <summary>関節の今の状態。</summary>
/// <param name="Value">時刻0から動いた角度 [rad]。スライドでは距離 [m]。玉の関節では、軸の傾き。</param>
/// <param name="Force">関節が物体を引き止めている力 [N]。</param>
/// <param name="Torque">関節が物体の向きを保っている、力のモーメント [N·m]。</param>
public sealed record JointReport(double Value, double Force, double Torque)
{
    /// <summary>モーターが出しているトルク [N·m]。スライドでは力 [N]。</summary>
    public double Effort { get; init; }
    /// <summary>回る速さ [rad/s]。スライドでは動く速さ [m/s]。</summary>
    public double Speed { get; init; }
}

/// <summary>再生中の操作の量。関節のモーターが従う。</summary>
/// <param name="Drive">前を正とする、−1 から 1。</param>
/// <param name="Steer">左を正とする、−1 から 1。</param>
/// <param name="Brake">0 から 1。</param>
/// <param name="Target">操作するグループ（最も外側のもの）。ほかのグループの関節には、操作を 0 として伝える。null はすべて。グループに入っていない関節は、いつも従う。</param>
public readonly record struct Controls(double Drive, double Steer, double Brake, Guid? Target = null)
{
    /// <summary>上下。上を正とする、−1 から 1。関節のモーターは従わない（飛ぶ体への指示に使う）。</summary>
    public double Lift { get; init; }

    public Controls Clamped() => new(Math.Clamp(Drive, -1, 1), Math.Clamp(Steer, -1, 1), Math.Clamp(Brake, 0, 1), Target) { Lift = Math.Clamp(Lift, -1, 1) };

    /// <summary>top（<see cref="Scene.TopGroup"/>）の関節に伝える操作。</summary>
    public Controls For(Guid? top) => top is null || Target is null || top == Target ? this : default;

    /// <summary>操作に従う関節があるか。</summary>
    public static bool Fits(Scene scene) => Driven(scene).Any();

    /// <summary>画面の操作のボタンを出すか。操作に従う関節を持つグループを選んでいる時に出す。</summary>
    public static bool Shown(Scene scene, Guid? selection)
    {
        var chosen = selection is { } id && scene.Nodes.ContainsKey(id) ? scene.TopGroup(id) : null;
        return Driven(scene).Any(n => scene.TopGroup(n.Id) is not { } top || top == chosen);
    }

    private static IEnumerable<SceneObject> Driven(Scene scene) => scene.Nodes.Values.OfType<SceneObject>().Where(n =>
        n.Trait(TraitKeys.Joint) is { } j && j.Text("kind") != "ball" && (j.Text("control") != "none" || j.Text("kind") == "hinge" && j.Real("brake") > 0));
}

/// <summary>過去のある間の、まっすぐな動き。</summary>
/// <param name="Pose">その動きを今まで延ばした時の、今の姿勢（ワールド座標）。</param>
/// <param name="Velocity">その間の速度 [m/s]。</param>
/// <param name="Since">何秒前までの動きか。</param>
/// <param name="Until">何秒前からの動きか。それより前がなければ無限大。</param>
public readonly record struct Passage(Pose Pose, Vector3D Velocity, double Since, double Until)
{
    /// <summary>time 秒後に見た時の、同じ動き。</summary>
    public Passage After(double time) => new(new(Pose.Position + Velocity * time, Pose.Rotation), Velocity, Since == 0 ? 0 : Since + time, Until + time);
}

/// <summary>系全体の量と、保存則の破れ。</summary>
/// <param name="MassError">質量の変化 ÷ 時刻0の値。</param>
/// <param name="MomentumError">運動量の変化 ÷ 各物体の運動量の大きさの和の、今までの最大。</param>
/// <param name="AngularMomentumError">角運動量の変化 ÷ 各物体の角運動量の大きさの和の、今までの最大。</param>
/// <param name="EnergyError">全エネルギーの変化 ÷ やり取りされたエネルギーの大きさ。</param>
/// <param name="Cells">弾性体を解いている格子の数。</param>
/// <param name="Particles">弾性体を表す粒子の数。粒子を使わない解き方では 0。</param>
/// <param name="PotentialEnergy">重力と磁石の位置エネルギーと、コイルの電流が持つ磁場のエネルギー。アンテナのあるシーンでは、電波の場のエネルギー。一様な重力の分は、原点の高さを 0 とする。ミクロでは、粒子どうしの力の位置エネルギー。</param>
/// <param name="Heat">摩擦と弾まない衝突で失われた運動エネルギーと、コイルの抵抗で熱になったエネルギー。</param>
public sealed record WorldReport(double KineticEnergy, double ElasticEnergy, double MassError, double MomentumError, double AngularMomentumError, double EnergyError, long Cells, long Particles = 0,
    double PotentialEnergy = 0, double Heat = 0)
{
    /// <summary>粒子の、全体の流れを除いた運動から求めた温度か、温度を計算する物体の、熱容量の重みを付けた平均の温度 [K]。どちらも無ければ null。</summary>
    public double? Temperature { get; init; }
    /// <summary>温度を計算する物体の、最も熱い所の温度 [K]。</summary>
    public double? HighestTemperature { get; init; }
    /// <summary>粒子が容器の壁を押す圧力 [Pa]。容器が無ければ null。</summary>
    public double? Pressure { get; init; }
    public double TotalEnergy => KineticEnergy + ElasticEnergy + PotentialEnergy + Heat;
    /// <summary>系の外との出入り。</summary>
    public WorldExchange Exchange { get; init; }
}

/// <summary>時刻0から今までの、系の外との出入り。ずれは、系の量の変化からこれを引いた残り。</summary>
/// <param name="Mass">条件や「時間」の特性で現れた物の質量から、消えた物の質量を引いた値 [kg]。</param>
/// <param name="Momentum">現れた物と消えた物の、運動量の差 [kg m/s]。</param>
/// <param name="Energy">現れた物と消えた物の、エネルギーの差 [J]。</param>
/// <param name="ReceivedMomentum">重力、固定した物、条件で置き直し続ける物から受けた運動量。測れない時は非数。</param>
/// <param name="ReceivedAngular">同じく、原点のまわりの角運動量 [kg m²/s]。</param>
/// <param name="ReceivedEnergy">条件で置き直し続ける物とモーターから受けたエネルギー [J]。重力の分は位置エネルギーに含むので、数えない。</param>
public readonly record struct WorldExchange(double Mass, Vector3D Momentum, double Energy, Vector3D ReceivedMomentum, Vector3D ReceivedAngular, double ReceivedEnergy);

/// <summary>使っている近似1つ。</summary>
/// <param name="Target">対象。</param>
/// <param name="Limit">採っている極限や、省いた効果。</param>
/// <param name="Basis">そう扱ってよい根拠。</param>
/// <param name="Value">根拠になる値。値で判断しないものは null。</param>
/// <param name="Bound">Value がこれより小さければ、省いた効果は無視できる。</param>
public sealed record Approximation(LocalizedText Target, LocalizedText Limit, LocalizedText Basis, double? Value = null, double? Bound = null)
{
    /// <summary>Value が Bound 以上になった時に、画面で勧めること。</summary>
    public LocalizedText? Advice { get; init; }
}

/// <summary>ある時刻の、動いた物体の姿勢（ワールド座標）と状態の写し。</summary>
public sealed record WorldView(ImmutableDictionary<Guid, Pose> Poses, ImmutableDictionary<Guid, BodyReport> Bodies, WorldReport Total)
{
    /// <summary>変形しうる物体の、今の表面。元の形のままの物体は入れない。</summary>
    public ImmutableDictionary<Guid, Surface> Surfaces { get; init; } = ImmutableDictionary<Guid, Surface>.Empty;
    public ImmutableArray<Approximation> Approximations { get; init; } = [];
    /// <summary>条件や「時間」の特性で、今は無い物。後で現れることがある。これらは Bodies に入れない。</summary>
    public ImmutableArray<Guid> Absent { get; init; } = [];
    /// <summary>元の形を描かない物。ほかの物の表面に含まれた水や、すべて場面の外へ出た水。</summary>
    public ImmutableArray<Guid> Unshaped { get; init; } = [];
    /// <summary>温度の分布。温度を計算する物体が無ければ null。</summary>
    public HeatMap? Heat { get; init; }
    /// <summary>次の状態までの時間 [s]。過去の動きを持つ時だけ使う。</summary>
    public double Interval { get; init; }

    /// <summary>続く2つの状態 a と b の間を fraction（0〜1）で分けた時の、見た目。位置、向き、表面だけを補い、物理量は a のものとする。</summary>
    public static WorldView Between(WorldView a, WorldView b, double fraction)
    {
        var poses = a.Poses.ToDictionary(p => p.Key, p =>
        {
            var (from, to) = (p.Value, b.Poses[p.Key]);
            var (q, r) = (from.Rotation, to.Rotation);
            // 同じ向きを表す2つの四元数のうち、近い方へ回す。
            var s = q.X * r.X + q.Y * r.Y + q.Z * r.Z + q.W * r.W < 0 ? -fraction : fraction;
            var t = 1 - fraction;
            return new Pose(from.Position + (to.Position - from.Position) * fraction, new QuaternionD(q.X * t + r.X * s, q.Y * t + r.Y * s, q.Z * t + r.Z * s, q.W * t + r.W * s).Normalized());
        });
        // 片方にしか表面が無いのは変形が始まる前なので、元の形で描けばよい。
        var surfaces = a.Surfaces.Where(s => b.Surfaces.ContainsKey(s.Key)).ToImmutableDictionary(s => s.Key, s =>
        {
            // 水面は、形が変わるたびに点の並びも変わる。間を補えないので、近い方の時刻の形を使う。
            if (!ReferenceEquals(s.Value.Layout, b.Surfaces[s.Key].Layout))
                return fraction < 0.5 ? s.Value : b.Surfaces[s.Key];
            var to = b.Surfaces[s.Key].Vertices;
            return s.Value with { Vertices = [.. s.Value.Vertices.Select((v, i) => v + (to[i] - v) * fraction)] };
        });
        var bodies = a.Bodies.Values.All(r => r.Past.IsEmpty) ? a.Bodies : a.Bodies.ToImmutableDictionary(r => r.Key, r => r.Value with { Past = [.. r.Value.Past.Select(p => p.After(a.Interval * fraction))] });
        // 重心は位置なので、姿勢と同じように間を補う。
        bodies = bodies.ToImmutableDictionary(r => r.Key, r => r.Value.Center is { } from && b.Bodies.GetValueOrDefault(r.Key)?.Center is { } to ? r.Value with { Center = from + (to - from) * fraction } : r.Value);
        return a with { Poses = poses.ToImmutableDictionary(), Surfaces = surfaces, Bodies = bodies };
    }

    /// <summary>時刻0のシーンの物体を、今の位置に置いたもの。</summary>
    public Scene Place(Scene scene)
    {
        foreach (var id in Unshaped)
            if (scene.Nodes.TryGetValue(id, out var node) && node is SceneObject merged)
                scene = scene.Set(merged with { Traits = [.. merged.Traits.Where(t => t.Key != TraitKeys.Shape)] });
        foreach (var (id, pose) in Poses)
            if (scene.Nodes.TryGetValue(id, out var node))
                scene = scene.Set(node with { Pose = node.Parent is { } parent ? scene.WorldPose(parent).Inverse() * pose : pose, Motion = Bodies.GetValueOrDefault(id)?.Velocity ?? Vector3D.Zero, Past = Bodies.GetValueOrDefault(id)?.Past ?? [] });
        return scene;
    }
}

/// <summary>シーンから作った、時間とともに変わる物理の状態。シミュレーションスレッドだけから使う。</summary>
public interface IWorld : IDisposable
{
    /// <summary>1ステップの長さ [s]。途中で変わらない。</summary>
    double TimeStep { get; }
    /// <summary>これ以上正しく計算できない理由。計算を続けられる間は null。</summary>
    LocalizedText? Halt { get; }
    void Step();
    /// <summary>今の状態の写し。何度呼んでも、その後の計算の結果は変わらない。</summary>
    WorldView Look();
    /// <summary>計算の途中で、関節のモーターなど、実行中に変えられる項目を変えた後のシーンに合わせる。</summary>
    void Adapt(Scene scene)
    {
    }
    /// <summary>細かさ（<see cref="Detail"/>）で変わる格子。格子を使わなければ空。格子の数は、1ステップ以上進めた後の値。</summary>
    IReadOnlyList<GridUse> Grids => [];
    /// <summary>速さの原因を調べるための追加の測定。結果を表の1行ずつで返す。今の状態は変えないが、作業用の値は書き換わる。</summary>
    IReadOnlyList<string> Examine() => [];
    /// <summary>次のステップから、操作に従う。</summary>
    void Operate(Controls controls)
    {
    }
}

/// <summary>シーンを物理で動かせない理由を伝える。</summary>
public sealed class WorldException(ValidationError error) : Exception(error.Message.En)
{
    public ValidationError Error { get; } = error;
}
