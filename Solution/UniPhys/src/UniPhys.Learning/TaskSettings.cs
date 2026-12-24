using UniPhys.Core;
using UniPhys.Physics.Continuum;

namespace UniPhys.Learning;

/// <summary>観測の項目。物の向きは、時刻0からの回転で表す。だから時刻0の物の座標軸は、ワールドの軸と同じ。</summary>
public enum Observed
{
    /// <summary>Of の物から見た、下の向き（3つ）。傾きが分かる。</summary>
    Down,
    /// <summary>Of の物の角速度 [rad/s]。その物から見た向き（3つ）。</summary>
    Turning,
    /// <summary>Of の物の速度 [m/s]。その物から見た向き（3つ）。本物の体では、直接は測れない。</summary>
    Moving,
    /// <summary>Of の物の、時刻0からの高さの変化 [m]。</summary>
    Height,
    /// <summary>Of の物から見た、To の物の位置 [m]（3つ）。</summary>
    Where,
    /// <summary>Of の関節の、時刻0からの角度 [rad] か距離 [m]。</summary>
    Joint,
    /// <summary>Of の関節の角度の、cos と sin（2つ）。何周もする関節に使う。</summary>
    JointCircle,
    /// <summary>Of の関節の速さ [rad/s]、[m/s]。</summary>
    JointRate,
    /// <summary>Of の物が、ほかの物に触れていれば 1。</summary>
    Touch,
    /// <summary>前に選んだ行動のすべて。</summary>
    Actions,
    /// <summary>指示。前後と左右の速さ [m/s] と、回る速さ [rad/s]（3つ）。</summary>
    Command,
}

/// <summary>報酬の項目。値に Weight を掛け、1秒あたりの報酬とする。避けたいことには、負の Weight を付ける。</summary>
public enum Rewarded
{
    /// <summary>いつも 1。倒れずにいるほど、多くもらえる。</summary>
    Alive,
    /// <summary>Of の物の水平の速度が、指示に近いほど 1。Scale [m/s] ずれると 1/e。</summary>
    FollowSpeed,
    /// <summary>Of の物の回る速さが、指示に近いほど 1。Scale [rad/s] ずれると 1/e。</summary>
    FollowTurn,
    /// <summary>Of の物の、上下の速さの2乗。</summary>
    Bobbing,
    /// <summary>Of の物の、前後と左右に揺れる角速度の2乗。</summary>
    Rocking,
    /// <summary>Of の物の傾き。水平で 0、横倒しで 1（傾きの sin の2乗）。</summary>
    Tilt,
    /// <summary>Of の関節の角度と Aim との差の cos。合えば 1、反対向きで −1。</summary>
    JointAim,
    /// <summary>Of の関節の速さの2乗。</summary>
    JointRate,
    /// <summary>Of の関節の、時刻0からの変化の2乗。</summary>
    JointShift,
    /// <summary>行動に使うすべての関節の、トルクの2乗の合計。</summary>
    Effort,
    /// <summary>行動の、前の回からの変化の2乗の合計。</summary>
    ActionChange,
    /// <summary>Of の物が、ほかの物に触れていれば 1。</summary>
    Touch,
    /// <summary>Of の物が、Scale 秒より長く離れてから触れた時に、その差の秒数。動く指示がある時だけ。足を上げて歩かせる。</summary>
    AirTime,
    /// <summary>Of と To の物の重心が近いほど 1。Scale [m] 離れると 1/e。</summary>
    Near,
}

/// <summary>終わる条件。</summary>
public enum Ending
{
    /// <summary>Of の物が、Limit [rad] より傾いた。</summary>
    Tilt,
    /// <summary>Of の物が、ほかの物に触れた。</summary>
    Touch,
    /// <summary>Of の物が、時刻0より Limit [m] 以上低くなった。</summary>
    Below,
}

/// <param name="Scale">値に掛ける数。</param>
/// <param name="Noise">値に加える、偏りの無い誤差の幅（掛ける前の単位）。本物のセンサーの誤差を表す。</param>
public sealed record ObservedItem(Observed Kind, Guid Of = default, Guid To = default, double Scale = 1, double Noise = 0);

public sealed record RewardedItem(Rewarded Kind, double Weight, Guid Of = default, Guid To = default, double Scale = 1, double Aim = 0);

public sealed record EndingItem(Ending Kind, Guid Of, double Limit = 0);

/// <summary>関節1つの動かし方。</summary>
/// <param name="Reach">行動の 1 が表す大きさ。角度では、時刻0の角度からのずれ [rad]、トルクでは [N·m]。</param>
/// <param name="Most">出してよいトルク [N·m] か力 [N] の上限。</param>
/// <param name="Fastest">角度を追う速さの上限 [rad/s]、[m/s]。</param>
/// <param name="Softness">行動で、出してよいトルクも選ばせる。1つの関節が、2つの行動を使う。</param>
public sealed record MovedJoint(Guid Joint, JointControl Control, double Reach, double Most, double Fastest = 20, bool Softness = false);

/// <summary>世界ごと、回ごとのばらつき。どれも、−値〜値 から選ぶ。</summary>
/// <param name="Joint">始まりの、行動に使う関節の角度 [rad]。</param>
/// <param name="Lift">始まりに持ち上げる高さの最大 [m]。0〜値 から選ぶ。</param>
/// <param name="Speed">始まりの速さ [m/s]。</param>
/// <param name="Push">動いている途中に、急に加える速さ [m/s]。</param>
/// <param name="PushTime">急に押す間隔 [s]。</param>
public sealed record Variation(double Joint = 0, double Lift = 0, double Speed = 0, double Push = 0, double PushTime = 5);

/// <summary>指示の範囲。Forward は前（時刻0の x）、Side は左（y）の速さ [m/s]、Turn は左回りの速さ [rad/s]。</summary>
/// <param name="Still">止まる指示を出す割合。</param>
/// <param name="Time">指示を変える間隔 [s]。</param>
public sealed record CommandRange((double Low, double High) Forward, (double Low, double High) Side, (double Low, double High) Turn, double Still = 0.1, double Time = 5);

/// <summary>学ばせる課題。シーンと一緒に使う。</summary>
/// <param name="Body">ばらつきの動きを加える、体の中心の物。</param>
/// <param name="Teacher">学習の時だけ、評価する側に、Observations に加えて渡す観測。</param>
/// <param name="Time">1回の試しの長さ [s]。</param>
/// <param name="Every">方策を呼ぶ間隔。物理のステップの数。</param>
public sealed record TaskSettings(Guid Body, IReadOnlyList<MovedJoint> Joints, IReadOnlyList<ObservedItem> Observations, IReadOnlyList<ObservedItem> Teacher,
    IReadOnlyList<RewardedItem> Rewards, IReadOnlyList<EndingItem> Endings, Variation Variation, CommandRange? Command = null, double Time = 20, int Every = 5);
