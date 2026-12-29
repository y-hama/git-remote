using System.ComponentModel;
using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;
using UniPhys.Physics;
using UniPhys.Physics.Continuum;

namespace UniPhys.Learning;

// 学習設定の画面で書くコードから使う型。Unit、Observation、Pixels、Features はカーネルの中で、ActionSpace、TrialStart、Setup は CPU で使う。

/// <summary>
/// ユニットの中の物の、今の様子。位置と速度はワールド座標。
/// Reward と Done では、Velocity は判断の区切りの間の平均（進んだ距離 ÷ 時間）。Observe と Act では今の瞬間の値。
/// </summary>
public struct BodyState
{
    public Vec3<float> Position, Velocity, Angular;
    /// <summary>時刻0からの回転。</summary>
    public Quat<float> Turn;
    /// <summary>時刻0の位置。</summary>
    public Vec3<float> Start;
    /// <summary>ほかの物に押されている力の合計 [N]。</summary>
    public float Force;
    public readonly bool Touches => Force > 1;
    /// <summary>今あるか。「条件で現れる・消える」で消えている間は false で、位置は意味を持たない。</summary>
    public readonly bool Present => Position.Z > -5000;
    /// <summary>この物から見た、下の向き。傾いていなければ (0, 0, −1)。</summary>
    public readonly Vec3<float> Down => Turn.Conjugate().Rotate(new(0, 0, -1));
    /// <summary>この物の上の向き。傾いていなければ Z が 1。</summary>
    public readonly Vec3<float> Up => Turn.Rotate(new(0, 0, 1));
    /// <summary>この物の前（X）の向き。</summary>
    public readonly Vec3<float> Forward => Turn.Rotate(new(1, 0, 0));
    /// <summary>ワールドの向きを、この物から見た向きにする。</summary>
    public readonly Vec3<float> Local(Vec3<float> world) => Turn.Conjugate().Rotate(world);
}

public struct JointState
{
    /// <summary>時刻0からの角度 [rad] か距離 [m]。</summary>
    public float Angle;
    public float Rate, Torque;
}

/// <summary>ユニットの大きさ。</summary>
public struct UnitLayout
{
    public int Bodies, Joints, State, Actions, Cameras, Features, Steps, Commands;
    public float Time;
}

/// <summary>1つのユニット。物、関節、カメラは、画面で書いた名前で指す（番号に置き換えてコンパイルする）。</summary>
public struct Unit
{
    [EditorBrowsable(EditorBrowsableState.Never)]
    public ArrayView<float> States, First, Actions, Before, Seen;
    [EditorBrowsable(EditorBrowsableState.Never)]
    public ArrayView<int> Ages;
    [EditorBrowsable(EditorBrowsableState.Never)]
    public UnitLayout Layout;
    [EditorBrowsable(EditorBrowsableState.Never)]
    public int World;
    /// <summary>世界ごと、指示ごとに3つの数。</summary>
    [EditorBrowsable(EditorBrowsableState.Never)]
    public ArrayView<float> Given;
    [EditorBrowsable(EditorBrowsableState.Never)]
    public ArrayView<int> CommandKeys;

    /// <summary>名前の指示の値。Commands の commands.Value で決めた物。</summary>
    public readonly float Command(string name) => 0;
    /// <summary>名前の向きの指示。水平で長さ 1。</summary>
    public readonly Vec3<float> Direction(string name) => default;
    /// <summary>名前の場所の指示（ワールド座標）。</summary>
    public readonly Vec3<float> Point(string name) => default;

    private readonly int Slot(int key)
    {
        var slot = 0;
        for (var i = 1; i < Layout.Commands; i++)
            if (CommandKeys[i] == key)
                slot = i;
        return (World * Layout.Commands + slot) * 3;
    }

    [EditorBrowsable(EditorBrowsableState.Never)]
    public readonly float Command(int key) => Given[Slot(key)];

    [EditorBrowsable(EditorBrowsableState.Never)]
    public readonly Vec3<float> Direction(int key)
    {
        var angle = Given[Slot(key)];
        return new(XMath.Cos(angle), XMath.Sin(angle), 0);
    }

    [EditorBrowsable(EditorBrowsableState.Never)]
    public readonly Vec3<float> Point(int key)
    {
        var at = Slot(key);
        return new(Given[at], Given[at + 1], Given[at + 2]);
    }

    /// <summary>名前の物の、今の様子。名前はコンパイルの時に番号に置き換える。</summary>
    public readonly BodyState Body(string name) => default;
    /// <summary>名前の関節の、今の角度、速さ、トルク。</summary>
    public readonly JointState Joint(string name) => default;
    /// <summary>名前のカメラの画像から、Image で取り出した feature 番目の値。</summary>
    public readonly float Camera(string name, int feature) => 0;

    [EditorBrowsable(EditorBrowsableState.Never)]
    public readonly BodyState Body(int body)
    {
        int at = World * Layout.State + body * StateLayout.Body, start = body * StateLayout.Body;
        return new()
        {
            Position = new(States[at], States[at + 1], States[at + 2]),
            Turn = new(States[at + StateLayout.Turn], States[at + StateLayout.Turn + 1], States[at + StateLayout.Turn + 2], States[at + StateLayout.Turn + 3]),
            Velocity = new(States[at + StateLayout.Velocity], States[at + StateLayout.Velocity + 1], States[at + StateLayout.Velocity + 2]),
            Angular = new(States[at + StateLayout.Angular], States[at + StateLayout.Angular + 1], States[at + StateLayout.Angular + 2]),
            Force = States[at + StateLayout.Touch],
            Start = new(First[start], First[start + 1], First[start + 2]),
        };
    }

    [EditorBrowsable(EditorBrowsableState.Never)]
    public readonly JointState Joint(int joint)
    {
        int own = Layout.Bodies * StateLayout.Body + joint * StateLayout.Joint, at = World * Layout.State + own;
        return new() { Angle = States[at] - First[own], Rate = States[at + StateLayout.Rate], Torque = States[at + StateLayout.Effort] };
    }

    /// <summary>カメラの画像から、Image で取り出した値。</summary>
    [EditorBrowsable(EditorBrowsableState.Never)]
    public readonly float Camera(int camera, int feature) => Seen[(World * Layout.Cameras + camera) * Layout.Features + feature];
    /// <summary>前に選んだ行動。</summary>
    public readonly float Action(int action) => Actions[World * Layout.Actions + action];
    /// <summary>行動の、前の回からの変化。</summary>
    public readonly float ActionChange(int action) => Actions[World * Layout.Actions + action] - Before[World * Layout.Actions + action];
    public readonly int ActionCount => Layout.Actions;
    /// <summary>行動の大きさの2乗の合計。大きな力を使うことを、報酬で減らす時に使う。</summary>
    public readonly float ActionEffort
    {
        get
        {
            float sum = 0;
            for (var i = 0; i < Layout.Actions; i++)
                sum += Action(i) * Action(i);
            return sum;
        }
    }
    /// <summary>行動の変化の2乗の合計。急な動きを、報酬で減らす時に使う。</summary>
    public readonly float ActionJerk
    {
        get
        {
            float sum = 0;
            for (var i = 0; i < Layout.Actions; i++)
                sum += ActionChange(i) * ActionChange(i);
            return sum;
        }
    }
    /// <summary>試しが始まってからの時間 [s]。</summary>
    public readonly float Time => Ages[World * 2] * Layout.Time;
}

/// <summary>方策に見せる値を集める。</summary>
public struct Observation
{
    public const int Most = 256;
    [EditorBrowsable(EditorBrowsableState.Never)]
    public ArrayView<float> To;
    [EditorBrowsable(EditorBrowsableState.Never)]
    public int Start, Count;
    private int group;

    public void Add(float value)
    {
        // 値の後ろ半分に、どのまとまりの値かを書く。引き継ぐ時に、同じ意味の値を対応づける。
        if (Count < Most)
        {
            To[Start + Count] = value;
            To[(int)(To.Length / 2) + Start + Count] = group;
        }
        Count++;
    }

    /// <summary>
    /// 後に続く値に、まとまりの名前を付ける。学習結果を別の学習へ引き継ぐ時は、同じ名前のまとまりの値どうしを順に対応づける。
    /// 名前を付けていれば、まとまりを足しても、並べ替えても、外しても引き継げる。
    /// </summary>
    public void Group(string name) { }

    [EditorBrowsable(EditorBrowsableState.Never)]
    public void Group(int key) => group = key;

    public void Add(float a, float b) { Add(a); Add(b); }
    public void Add(float a, float b, float c) { Add(a); Add(b); Add(c); }
    public void Add(Vec3<float> v) => Add(v.X, v.Y, v.Z);
    /// <summary>前に選んだ行動を、すべて加える。</summary>
    public void AddLastActions(Unit unit)
    {
        var own = group;
        group = LastActions;
        for (var i = 0; i < unit.ActionCount; i++)
            Add(unit.Action(i));
        group = own;
    }

    /// <summary>前の行動のまとまり。引き継ぐ時は、関節の名前で対応づける。</summary>
    internal const int LastActions = -1;
}

/// <summary>画像から取り出した値を集める。</summary>
public struct Features
{
    public const int Most = 16;
    [EditorBrowsable(EditorBrowsableState.Never)]
    public ArrayView<float> To;
    [EditorBrowsable(EditorBrowsableState.Never)]
    public int Start, Count;

    public void Add(float value)
    {
        if (Count < Most)
            To[Start + Count] = value;
        Count++;
    }
}

/// <summary>色の塊。X は右が正、Y は上が正で、画像の端が ±1。Size は画像に占める割合。見つからなければすべて 0。</summary>
public struct Blob
{
    public float X, Y, Size, Depth;
    /// <summary>その色が画像にあったか。</summary>
    public readonly bool Found => Size > 0;
}

/// <summary>カメラ1台の画像。x は左から、y は上から数える。</summary>
public struct Pixels
{
    [EditorBrowsable(EditorBrowsableState.Never)]
    public ArrayView<uint> Color;
    [EditorBrowsable(EditorBrowsableState.Never)]
    public ArrayView<float> Depths;
    [EditorBrowsable(EditorBrowsableState.Never)]
    public int Start;
    public int Width, Height;
    /// <summary>何番目のカメラか。</summary>
    public int Camera;

    public readonly float R(int x, int y) => (Color[Start + y * Width + x] & 255) / 255f;
    public readonly float G(int x, int y) => ((Color[Start + y * Width + x] >> 8) & 255) / 255f;
    public readonly float B(int x, int y) => ((Color[Start + y * Width + x] >> 16) & 255) / 255f;
    /// <summary>奥行き [m]。何も無い所は 0。</summary>
    public readonly float Depth(int x, int y) => Depths[Start + y * Width + x];

    /// <summary>色が近い画素の重心。明るさの違いを除くため、色の割合で比べる。</summary>
    public readonly Blob Find(float r, float g, float b, float tolerance = 0.12f)
    {
        float sumX = 0, sumY = 0, depth = 0, total = r + g + b + 1e-6f;
        var count = 0;
        for (var y = 0; y < Height; y++)
            for (var x = 0; x < Width; x++)
            {
                float cr = R(x, y), cg = G(x, y), cb = B(x, y), sum = cr + cg + cb;
                if (sum < 0.05f || XMath.Abs(cr / sum - r / total) + XMath.Abs(cg / sum - g / total) + XMath.Abs(cb / sum - b / total) > tolerance)
                    continue;
                sumX += x + 0.5f;
                sumY += y + 0.5f;
                depth += Depth(x, y);
                count++;
            }
        if (count == 0)
            return default;
        return new() { X = 2 * sumX / count / Width - 1, Y = 1 - 2 * sumY / count / Height, Size = (float)count / (Width * Height), Depth = depth / count };
    }
}

/// <summary>方策が動かす関節を決める。関節は、名前で指す。</summary>
public sealed class ActionSpace
{
    private readonly Setup setup;
    [EditorBrowsable(EditorBrowsableState.Never)]
    public ActionSpace(Setup setup) => this.setup = setup;
    /// <summary>角度で動かす。行動の ±1 が、時刻0の角度から ±range [rad] に当たる。出してよいトルクは maxTorque [N·m] まで。</summary>
    public void Angle(string joint, float range, float maxTorque) => setup.Angle(joint, range, maxTorque);
    /// <summary>トルクで動かす。行動の ±1 が ±maxTorque [N·m] に当たる。</summary>
    public void Torque(string joint, float maxTorque) => setup.Torque(joint, maxTorque);
    /// <summary>
    /// 物に力を出させる。関節の無い物も動かせる。行動の ±1 が、向き (x, y, z) の ±maxForce [N] に当たる。
    /// minForce を決めると、行動の -1 が minForce、+1 が maxForce（プロペラのように引けない物は 0）。
    /// 向きは物と一緒に回る（X が前）。world にすると世界に固定する。重心から (atX, atY, atZ) [m] の点を押すと、回す力も加わる。
    /// </summary>
    public void Push(string body, float maxForce, float x = 1, float y = 0, float z = 0, bool world = false, float atX = 0, float atY = 0, float atZ = 0, float? minForce = null) =>
        setup.Push(body, maxForce, new(x, y, z), world, new(atX, atY, atZ), minForce ?? -maxForce);
    /// <summary>
    /// 物に回る羽根（プロペラ）を付ける。行動の -1〜+1 が、止まった空気の中で出る推力 0〜maxThrust [N] に当たる。
    /// 軸は (x, y, z)（初めは上）、位置は重心から (atX, atY, atZ) [m]。turn は回る向き（+1 か -1）で、反動で体が逆に回る。
    /// 推力と反動は、軸の向きの流れ、地面（高さ ground）の近さ、空気の密度で変わる。
    /// 直径と係数の初めの値は、8 インチのプロペラ（APC 8×3.8）の測定値。
    /// </summary>
    public void Rotor(string body, float maxThrust, float atX = 0, float atY = 0, float atZ = 0, int turn = 1, float x = 0, float y = 0, float z = 1,
        float diameter = 0.2032f, float ct = 0.10f, float cp = 0.043f, float zeroAdvance = 0.67f, float ground = 0) =>
        setup.Rotor(body, maxThrust, new(x, y, z), new(atX, atY, atZ), new(diameter, ct, cp, zeroAdvance, turn, ground));
    /// <summary>物を回す力を出させる。行動の ±1 が、軸 (x, y, z) まわりの ±maxTorque [N·m] に当たる。軸は物と一緒に回る。world にすると世界に固定する。</summary>
    public void Spin(string body, float maxTorque, float x = 0, float y = 0, float z = 1, bool world = false) => setup.Spin(body, maxTorque, new(x, y, z), world);
}

/// <summary>試しを始めるたびの、始まりのばらつきを決める。物は、名前で指す。</summary>
public sealed class TrialStart
{
    private readonly Setup setup;
    [EditorBrowsable(EditorBrowsableState.Never)]
    public TrialStart(Setup setup) => this.setup = setup;
    /// <summary>body とつながった物の、動かす関節の角度を ±jointAngle [rad]、高さを 0〜height [m]、速さを ±speed [m/s]、向き（鉛直な軸のまわり）を ±heading [rad] ばらつかせる。</summary>
    public void Randomize(string body, float jointAngle = 0, float height = 0, float speed = 0, float heading = 0) => setup.Vary(body, jointAngle, height, speed, heading);
    /// <summary>bodies を同じだけ、前後（X）に ±x [m]、左右（Y）に ±y [m] ずらす。bodies は、動かす関節の無い物に限る。</summary>
    public void Shift(float x, float y, params string[] bodies) => setup.Scatter(x, y, bodies);
}

/// <summary>動かす関節と、やり直しのばらつきをまとめて決める（以前の書き方。今は Actions と Reset に分けて書く）。</summary>
public sealed class Setup
{
    /// <summary>行動の番号の順。</summary>
    internal readonly List<Move> Moves = [];

    /// <summary>行動1つ。Thrust が null なら Target は関節、そうでなければ力を出す物。</summary>
    internal sealed record Move(string Target, bool Torque, float Reach, float Most, Thrust? Thrust = null);
    /// <summary>物に出させる力。Spin なら回す力で、Direction は回す軸。At は、力を加える点の重心からのずれ。</summary>
    internal sealed record Thrust(bool Spin, Vec3<float> Direction, Vec3<float> At, bool World, float Least, Blades? Blades = null);
    /// <summary>回る羽根の性質（<see cref="ActionSpace.Rotor"/>）。</summary>
    internal sealed record Blades(float Diameter, float Ct, float Cp, float Advance, int Turn, float Ground);

    /// <summary>動かす関節の名前。</summary>
    internal IEnumerable<string> Joints => Moves.Where(m => m.Thrust is null).Select(m => m.Target);
    /// <summary>力を出す物の名前。</summary>
    internal IEnumerable<string> Pushed => Moves.Where(m => m.Thrust is not null).Select(m => m.Target);
    internal (string Body, float Joint, float Lift, float Speed, float Turn)? Variation;

    internal readonly List<(string[] Bodies, float X, float Y)> Scatters = [];
    internal readonly List<CommandSpec> Commands = [];
    internal float ChangeSeconds;

    /// <summary>
    /// やり直すたびに、bodies を同じだけ、前後（X）に ±x [m]、左右（Y）に ±y [m] ずらす。壁と、その陰の明かりのように、
    /// 並びを保って置き場所を変える時は、1回の呼び出しに並べる。bodies は、動かす関節の無い物に限る。
    /// </summary>
    public void Scatter(float x, float y, params string[] bodies) => Scatters.Add((bodies, x, y));

    /// <summary>角度で動かす。行動の ±1 が、時刻0の角度から ±reach [rad] に当たる。出してよいトルクは most [N·m] まで。</summary>
    public void Angle(string joint, float reach, float most) => Moves.Add(new(joint, false, reach, most));
    /// <summary>トルクで動かす。行動の ±1 が ±most [N·m] に当たる。</summary>
    public void Torque(string joint, float most) => Moves.Add(new(joint, true, most, most));
    /// <inheritdoc cref="ActionSpace.Push"/>
    internal void Push(string body, float most, Vec3<float> direction, bool world, Vec3<float> at, float least) => Moves.Add(new(body, true, most, most, new(false, direction, at, world, least)));
    /// <inheritdoc cref="ActionSpace.Spin"/>
    internal void Rotor(string body, float most, Vec3<float> direction, Vec3<float> at, Blades blades) =>
        Moves.Add(new(body, true, most, most, new(false, direction, at, false, 0, blades)));
    internal void Spin(string body, float most, Vec3<float> axis, bool world) => Moves.Add(new(body, true, most, most, new(true, axis, default, world, -most)));
    /// <summary>やり直すたびに、body とつながった物の、動かす関節の角度を ±joint [rad]、高さを 0〜lift [m]、速さを ±speed [m/s]、向き（鉛直な軸のまわり）を ±turn [rad] ばらつかせる。</summary>
    public void Vary(string body, float joint = 0, float lift = 0, float speed = 0, float turn = 0) => Variation = (body, joint, lift, speed, turn);
}

/// <summary>書いたコードをカーネルにしたもの。コンパイルしたアセンブリの中で作る。</summary>
public interface IUserKernels
{
    void Load(Launcher launcher);
    void Setup(Setup setup);
    /// <summary>世界ごと、カメラごとに Image を呼び、取り出した数を counts に書く。</summary>
    void Image(int count, ImageViews v);
    void Observe(int worlds, Unit unit, ArrayView<float> to, ArrayView<int> counts);
    void Judge(int worlds, Unit unit, JudgeViews v);
}

public struct ImageViews
{
    [EditorBrowsable(EditorBrowsableState.Never)]
    public ArrayView<uint> Color;
    public ArrayView<float> Depths, To;
    public ArrayView<int> Counts;
    public int Width, Height, Cameras;
}

public struct JudgeViews
{
    public ArrayView<float> Rewards;
    public ArrayView<int> Ends;
    /// <summary>1回の試しの判断の数。</summary>
    public int LastSteps;
}
