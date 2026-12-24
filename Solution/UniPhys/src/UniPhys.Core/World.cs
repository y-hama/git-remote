using System.Collections.Immutable;

namespace UniPhys.Core;

/// <summary>1つの物体、または「一体」グループの、今の状態。SI 単位。</summary>
public sealed record BodyReport(Vector3D Velocity, Vector3D AngularVelocity, double Mass, double KineticEnergy, double ElasticEnergy)
{
    /// <summary>平均と最高の温度 [K]。温度を計算しない物体では null。</summary>
    public (double Mean, double Highest)? Temperature { get; init; }
    /// <summary>融けた割合。融けない物体では null。</summary>
    public double? Melted { get; init; }
    /// <summary>温度のむらによる、最も大きい動き [m]（全体の移動と回転を除く）と、最も大きい相当応力 [Pa]。求めない物体では null。</summary>
    public (double Move, double Stress)? Strain { get; init; }
    /// <summary>重力で回り合う天体の、軌道と時計。天体のシーンでなければ null。</summary>
    public OrbitReport? Orbit { get; init; }
    /// <summary>星の集まりの今の姿。星の集まりでなければ null。</summary>
    public StarsReport? Stars { get; init; }
    /// <summary>膨張する宇宙の今の姿。宇宙でなければ null。</summary>
    public UniverseReport? Universe { get; init; }
    /// <summary>合体するブラックホールの今の姿。ほかの物では null。</summary>
    public MergerReport? Merger { get; init; }
    /// <summary>中性子星の今の姿。ほかの物では null。</summary>
    public NeutronStarReport? NeutronStar { get; init; }
    public StarPairReport? StarPair { get; init; }
    /// <summary>気体の星の今の姿。ほかの物では null。</summary>
    public GasStarReport? GasStar { get; init; }
    /// <summary>噴流の先端までの距離 [m] と、最も速い所のローレンツ因子。</summary>
    public (double Reach, double Gamma)? Jet { get; init; }
    /// <summary>磁場を持つ気体の、最も速い流れ [m/s]、最も高い温度 [K]、最も強い磁場 [T]。ほかの物では null。</summary>
    public (double Speed, double Temperature, double Field)? Plasma { get; init; }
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
    /// <summary>物体と一緒に動く時計の時刻 [s] と、その遅れ方（ローレンツ因子 γ）。光速に近い物体と、ブラックホールのシーンだけに入る。</summary>
    public (double Time, double Gamma)? Clock { get; init; }
    /// <summary>ブラックホールのまわりの物体の、中心からの半径 r [m]、変わらないエネルギー ÷ 静止エネルギー、回転軸のまわりの角運動量 ÷ 質量 [m²/s]。ほかのシーンでは null。</summary>
    public (double Radius, double Energy, double Turn)? Geodesic { get; init; }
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
    public Controls Clamped() => new(Math.Clamp(Drive, -1, 1), Math.Clamp(Steer, -1, 1), Math.Clamp(Brake, 0, 1), Target);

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

/// <summary>重力で回り合う天体の、今の軌道と時計。</summary>
/// <param name="Delay">天体とともに動く時計の、遠くで止まっている時計に対する遅れ [s]。</param>
/// <param name="Distance">最も強く引く相手との距離 [m]。</param>
/// <param name="Eccentricity">その相手のまわりの軌道の離心率。</param>
/// <param name="Turned">相手に最も近づく点の向きが、始めから回った角 [rad]。</param>
/// <param name="Tilt">自転の軸が、始めから傾いた角 [rad]。</param>
/// <param name="Waves">シーン全体が重力波として送り出している電力 [W]。</param>
public sealed record OrbitReport(double Delay, double Distance, double Eccentricity, double Turned, double Tilt, double Waves);

/// <summary>膨張する宇宙の今の姿。</summary>
/// <param name="Age">宇宙の始まりからの時間 [s]。</param>
/// <param name="Scale">大きさの倍率。現在の宇宙を1とする。</param>
/// <param name="Rate">膨張の速さ [1/s]。</param>
/// <param name="Edge">球の端が遠ざかる速さ [m/s]。</param>
/// <param name="Difference">点の広がりから測った倍率と、Friedmann 方程式の倍率の差の割合。</param>
public sealed record UniverseReport(double Age, double Scale, double Rate, double Edge, double Difference);

/// <summary>合体する2つのブラックホールの今の姿。質量は、地平面の面積と自転から求めた値 [kg]。</summary>
/// <param name="Distance">2つの中心の、計算の座標での距離 [m]。合体した後は 0。</param>
/// <param name="First">1つめの質量。合体した後は null。Second も同じ。</param>
/// <param name="Whole">合体した後の質量と、自転の速さ（1 が限界）。合体する前は null。</param>
/// <param name="Lost">重力波になって失われた質量 [kg]。始めの全質量との差。</param>
public sealed record MergerReport(double Distance, double? First, double? Second, double? Whole, double? Turn, double? Lost);

/// <summary>中性子星の今の姿。</summary>
/// <param name="Radius">表面積から求めた半径 [m]。ブラックホールになった後は、地平面の値。</param>
/// <param name="Density">中心の、粒子の質量の密度 [kg/m³]。ブラックホールになった後は null。</param>
/// <param name="Clock">中心の時計の進み。遠くの時計を 1 とする。ブラックホールになった後は null。</param>
/// <param name="Hole">ブラックホールになった後の質量 [kg]。それまでは null。</param>
public sealed record NeutronStarReport(double Radius, double? Density, double? Clock, double? Hole);

/// <summary>「ぶつかる中性子星」の状態。</summary>
/// <param name="Distance">2つの星の、最も濃い所の間の、座標の上の距離。1つになった後は 0。</param>
/// <param name="Density">最も濃い所の密度。ブラックホールができた後は、その外での値。</param>
/// <param name="Clock">最も遅い時計の進み。</param>
/// <param name="Hole">できたブラックホールの質量。</param>
/// <param name="Turn">その自転（限界を 1）。</param>
/// <param name="Rest">ブラックホールの外に残っている気体の質量。</param>
public sealed record StarPairReport(double Distance, double Density, double Clock, double? Hole, double? Turn, double Rest);

/// <summary>気体の星の、今の行き先ごとの質量 [kg]。どれにも入らない分は、離れて遠くへ飛んでいく。</summary>
/// <param name="Whole">自分の重力でまとまっている分。</param>
/// <param name="Caught">星から離れ、ブラックホールの重力に捕まっている分。</param>
/// <param name="Swallowed">ブラックホールに落ちた分。</param>
/// <param name="Density">最も濃い所の密度 [kg/m³]。</param>
/// <param name="Heat">最も熱い所の温度 [K]。水素とヘリウムの、完全に電離した気体とみなす。</param>
public sealed record GasStarReport(double Whole, double Caught, double Swallowed, double Density, double Heat);

/// <summary>星の集まりの、今の広がりと動き。暗黒物質は含まない。</summary>
/// <param name="HalfRadius">重心から測った、半分の星が入る半径 [m]。</param>
/// <param name="Spread">重心から見た星の速さの、2乗の平均の平方根 [m/s]。</param>
/// <param name="PointMass">1つの点が表す質量 [kg]。</param>
public sealed record StarsReport(double HalfRadius, double Spread, double PointMass);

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
}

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
        return a with { Poses = poses.ToImmutableDictionary(), Surfaces = surfaces, Bodies = bodies };
    }

    /// <summary>時刻0のシーンの物体を、今の位置に置いたもの。</summary>
    public Scene Place(Scene scene)
    {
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
