using System.Numerics;
using ILGPU;
using ILGPU.Runtime;

namespace UniPhys.Physics.Continuum;

/// <summary>関節1つへの行動。</summary>
public struct JointGoal
{
    /// <summary>目標の角度 [rad]（スライドでは距離 [m]）。トルクだけを与える関節では使わない。</summary>
    public float Angle;
    /// <summary>出してよいトルク [N·m] の上限。トルクだけを与える関節では、加えるトルク。スライドでは力 [N]。</summary>
    public float Torque;
}

/// <summary>重心に働く力 [N] と、重心のまわりのモーメント [N·m]。</summary>
public readonly record struct PushForce(UniPhys.Core.Vector3D Force, UniPhys.Core.Vector3D Moment);

/// <summary>
/// 回る羽根（プロペラ、スクリュー）。行動の値が決めるのは、止まった流体の中で出る推力で、回る速さはそこから決まる。
/// 実際の推力と反動は、軸の向きの流れ（前進率 J = V / nD）と地面の近さで変わる。
/// </summary>
/// <param name="Diameter">直径 [m]。</param>
/// <param name="Thrust">静止の推力係数 CT（T = CT ρ n² D⁴、n は毎秒の回転数）。</param>
/// <param name="Power">静止の動力係数 CP（P = CP ρ n³ D⁵）。</param>
/// <param name="Advance">推力が 0 になる前進率。</param>
/// <param name="Turn">回る向き。+1 は軸まわりに反時計、反動は逆向き。</param>
/// <param name="Ground">下にある床の高さ [m]。</param>
/// <param name="At">重心から羽根の中心まで（始まりの向きで）。</param>
public sealed record RotorSpec(double Diameter, double Thrust, double Power, double Advance, int Turn, double Ground, UniPhys.Core.Vector3D At)
{
    /// <summary>推力係数が、静止の値から下がり始める前進率。</summary>
    public const double Flat = 0.11;
}

/// <summary>行動の値1つが出す力。行動の値（−1〜1）に掛けた分と、行動が 0 でも出る分を足して、物体に加える。</summary>
public struct PushRule
{
    /// <summary>物体の計算での番号と、行動の番号。</summary>
    public int Body, Action;
    /// <summary>0 でなければ、力の向きは世界に固定する。0 なら、物体と一緒に回る。</summary>
    public int World;
    /// <summary>行動が 1 の時の、重心に働く力 [N] と、重心のまわりのモーメント [N·m]。</summary>
    public float Fx, Fy, Fz, Mx, My, Mz;
    /// <summary>行動が 0 の時の力 [N] とモーメント [N·m]。</summary>
    public float Cx, Cy, Cz, Tx, Ty, Tz;
    /// <summary>0 でなければ回る羽根で、上の力は静止の推力。値は <see cref="RotorSpec"/>。</summary>
    public int Rotor;
    public float Diameter, Thrust, Power, Advance, Ground, Ax, Ay, Az;
    public int Spin;
}

/// <summary>行動の受け方。</summary>
public enum JointControl
{
    /// <summary>目標の角度を、出してよいトルクの範囲で追う。</summary>
    Angle,
    /// <summary>トルクを加えるだけ。</summary>
    Torque,
}

/// <summary>世界1つの状態を書く時の並び。物ごとの値、関節ごとの値、計算が止まったかの順。</summary>
public static class StateLayout
{
    /// <summary>物1つ: 重心の位置3つ、時刻0からの回転（四元数 x, y, z, w）、速度3つ、角速度3つ、ほかの物に押されている力の合計 [N]。</summary>
    public const int Body = 14, Turn = 3, Velocity = 7, Angular = 10, Touch = 13;
    /// <summary>関節1つ: 角度か距離、その速さ、モーターのトルクか力。玉の関節の速さは 0。</summary>
    public const int Joint = 3, Rate = 1, Effort = 2;

    public static int Size(int bodies, int joints) => bodies * Body + joints * Joint + 1;
}

/// <summary>物のつながり全体の、動きの変え方。Joints の後に、関節ごとの角度 [rad] か距離 [m] の変化が続く。</summary>
public static class ChangeLayout
{
    /// <summary>Turn は、body の重心を通る鉛直な軸のまわりの、全体の向きの変化 [rad]（左回りが正）。</summary>
    public const int Lift = 0, Velocity = 1, Angular = 4, Turn = 7, Shift = 8, Joints = 10;
}

/// <summary>学習などのために、RigidBatch の状態を、デバイスのメモリの中だけで読み書きするカーネル。</summary>
internal static class BatchExchange<T, TReal> where T : unmanaged, INumber<T> where TReal : struct, IReal<T>
{
    /// <summary>1つの姿勢を表す数。位置3つと、四元数 x, y, z, w。</summary>
    public const int PoseSize = 7;

    /// <summary>項目 i が置かれている番号。</summary>
    private static long Index(in BatchData<T> d, int world, int i, int size) => d.Mixed != 0 ? (long)i * d.Worlds + world : (long)world * size + i;

    /// <summary>姿勢を、[世界][物] の順に書く。</summary>
    /// <param name="slots">書く順に並べた、物の計算での番号。</param>
    public static void Poses(Index1D index, BatchData<T> d, ArrayView<int> slots, ArrayView<float> to)
    {
        int world = index / slots.IntLength, k = index % slots.IntLength;
        var at = d.At.MotionAt + slots[k] * BatchSize.Motion;
        var from = index * PoseSize;
        for (var i = 0; i < 3; i++)
            // 位置の端数も足してから、FP32 にする。
            to[from + i] = TReal.ToFloat(d.State[Index(d, world, at + i, d.At.StateSize)] + d.State[Index(d, world, at + 3 + i, d.At.StateSize)]);
        for (var i = 0; i < 4; i++)
            to[from + 3 + i] = TReal.ToFloat(d.State[Index(d, world, at + 6 + i, d.At.StateSize)]);
    }

    /// <summary>印の付いた世界を、時刻0に戻す。</summary>
    public static void Restore(Index1D world, BatchData<T> d, ArrayView<int> marked, ArrayView<T> first, ArrayView<int> firstWhole, ArrayView<T> firstOrders)
    {
        if (marked[world] == 0)
            return;
        for (var i = 0; i < d.At.StateSize; i++)
            d.State[Index(d, world, i, d.At.StateSize)] = first[i];
        for (var i = 0; i < d.At.StateWholeSize; i++)
            d.StateWhole[Index(d, world, i, d.At.StateWholeSize)] = firstWhole[i];
        var orders = d.At.Bodies * BatchSize.Order;
        for (var i = 0; i < orders; i++)
            d.Orders[Index(d, world, i, orders)] = firstOrders[i];
    }

    /// <summary>印の付いた世界の状態の、places の場所に値を書く。values は [世界][場所] の順。</summary>
    public static void Scale(Index1D index, BatchData<T> d, ArrayView<int> places, ArrayView<int> marked, ArrayView<float> values)
    {
        var count = places.IntLength;
        int world = index / count, k = index % count;
        if (marked[world] != 0)
            d.State[Index(d, world, places[k], d.At.StateSize)] = TReal.FromFloat(values[index]);
    }

    /// <summary>行動を、関節のモーターへの指示にする。goals は [世界][関節] の順。</summary>
    /// <param name="slots">関節ごとの、計算での番号と、受け方（JointControl）。</param>
    /// <param name="limits">関節ごとの、角度を追う速さと、トルクの上限。</param>
    public static void Command(Index1D index, BatchData<T> d, ArrayView<int> slots, ArrayView<float> limits, ArrayView<JointGoal> goals)
    {
        var count = slots.IntLength / 2;
        int world = index / count, k = index % count;
        var at = slots[k * 2] * BatchSize.Order;
        var size = d.At.Bodies * BatchSize.Order;
        var goal = goals[index];
        float fastest = limits[k * 2], most = limits[k * 2 + 1];
        var push = slots[k * 2 + 1] == (int)JointControl.Torque;
        var torque = goal.Torque < -most ? -most : goal.Torque > most ? most : goal.Torque;
        var strength = torque < 0 ? push ? -torque : 0 : torque;
        d.Orders[Index(d, world, at, size)] = TReal.From(push ? BatchStep<T, TReal, KernelMemory>.Pushing : BatchStep<T, TReal, KernelMemory>.Placing);
        d.Orders[Index(d, world, at + 1, size)] = TReal.FromFloat(push ? torque : goal.Angle);
        d.Orders[Index(d, world, at + 2, size)] = TReal.FromFloat(push ? 0 : fastest);
        d.Orders[Index(d, world, at + 7, size)] = TReal.FromFloat(strength);
    }

    /// <summary>行動を、物体に加える力の指示にする。actions は [世界][行動] の順。同じ物体への力は合計する。</summary>
    public static void Push(Index1D world, BatchData<T> d, ArrayView<PushRule> rules, ArrayView<float> actions, int stride)
    {
        var size = d.At.Bodies * BatchSize.Order;
        for (var k = 0; k < rules.IntLength; k++)
            for (var i = 0; i < 6; i++)
                d.Orders[Index(d, world, rules[k].Body * BatchSize.Order + BatchSize.Push + i, size)] = T.Zero;
        var c = Cell(d, world);
        for (var k = 0; k < rules.IntLength; k++)
        {
            var rule = rules[k];
            var value = actions[world * stride + rule.Action];
            value = value > 1 ? 1f : value >= -1 ? value : value < -1 ? -1f : 0f;
            var force = new Vec3<T>(TReal.FromFloat(rule.Cx + rule.Fx * value), TReal.FromFloat(rule.Cy + rule.Fy * value), TReal.FromFloat(rule.Cz + rule.Fz * value));
            var moment = new Vec3<T>(TReal.FromFloat(rule.Tx + rule.Mx * value), TReal.FromFloat(rule.Ty + rule.My * value), TReal.FromFloat(rule.Tz + rule.Mz * value));
            // 体の向きの力は、判断の時の向きで世界の向きに直し、次の判断まで保つ。
            if (rule.World == 0)
            {
                var turn = Turn(c, rule.Body);
                (force, moment) = (turn.Rotate(force), turn.Rotate(moment));
            }
            if (rule.Rotor != 0)
                Spun(c, rule, ref force, out moment);
            var at = rule.Body * BatchSize.Order + BatchSize.Push;
            Add(d, world, at, size, force);
            Add(d, world, at + 3, size, moment);
        }
    }

    /// <summary>
    /// 回る羽根の推力と反動。force は、来る時は静止の推力、返る時は実際の推力。判断の時の速度と高さで求め、次の判断まで保つ。
    /// 軸の向きの流れによる低下は、小さなプロペラ（APC 8×3.8）の風洞の測定（UIUC のプロペラのデータ）を直線で表す。
    /// 地面の近くの増加は Cheeseman &amp; Bennett (1955) の式。媒質が無ければ、推力は出ない。
    /// </summary>
    private static void Spun(in BatchCell<T, KernelMemory> c, PushRule rule, ref Vec3<T> force, out Vec3<T> moment)
    {
        moment = Zero;
        var still = TReal.Sqrt(Vec3<T>.Dot(force, force));
        var arm = Turn(c, rule.Body).Rotate(new Vec3<T>(TReal.FromFloat(rule.Ax), TReal.FromFloat(rule.Ay), TReal.FromFloat(rule.Az)));
        var hub = Center(c, rule.Body) + arm;
        var around = c.At.Air != 0 ? Aerodynamics<T, TReal>.At(BatchStep<T, TReal, KernelMemory>.MediumOf(c), hub.Z) : default;
        if (still <= T.Zero || around.Density <= T.Zero)
        {
            force = Zero;
            return;
        }
        var axis = force * (T.One / still);
        var across = TReal.FromFloat(rule.Diameter);
        var turns = TReal.Sqrt(still / (TReal.FromFloat(rule.Thrust) * around.Density * across * across * across * across));
        var along = Vec3<T>.Dot(Velocity(c, rule.Body) + Vec3<T>.Cross(Angular(c, rule.Body), arm) - around.Flow, axis);
        var advance = along / (turns * across);
        T flat = TReal.From(RotorSpec.Flat), zero = TReal.FromFloat(rule.Advance), idle = zero * TReal.From(1.8);
        var pulled = T.Max(T.Zero, T.Min(T.One, (zero - advance) / (zero - flat)));
        var loaded = T.Max(T.Zero, T.Min(T.One, (idle - advance) / (idle - flat)));
        var height = T.Max(hub.Z - TReal.FromFloat(rule.Ground), across * TReal.From(0.5));
        var near = across / (height * TReal.From(8));
        var thrust = still * pulled / (T.One - near * near);
        force = axis * thrust;
        var reaction = TReal.FromFloat(rule.Power) / (TReal.From(2 * Math.PI) * TReal.FromFloat(rule.Thrust)) * across * still * loaded;
        moment = Vec3<T>.Cross(arm, force) - axis * (reaction * TReal.From(rule.Spin));
    }

    private static void Add(in BatchData<T> d, int world, int at, int size, Vec3<T> v)
    {
        d.Orders[Index(d, world, at, size)] += v.X;
        d.Orders[Index(d, world, at + 1, size)] += v.Y;
        d.Orders[Index(d, world, at + 2, size)] += v.Z;
    }

    private static Vec3<T> Zero => new(T.Zero, T.Zero, T.Zero);
    private static BatchCell<T, KernelMemory> Cell(in BatchData<T> d, int world) => BatchCell<T, KernelMemory>.Of(d, world);
    private static int About(in BatchCell<T, KernelMemory> c, int b, int i) => c.FI(c.At.BodyWhole + b * BatchSize.BodyWhole + i);
    private static int Motion(in BatchCell<T, KernelMemory> c, int b) => c.At.MotionAt + b * BatchSize.Motion;
    private static Quat<T> Turn(in BatchCell<T, KernelMemory> c, int b) => b < c.At.Bodies ? c.SQ(Motion(c, b) + 6) : new(T.Zero, T.Zero, T.Zero, T.One);
    private static T MassScale(in BatchCell<T, KernelMemory> c, int b) => c.S(c.At.ScaleAt + b * BatchSize.Scale);

    private static Vec3<T> Center(in BatchCell<T, KernelMemory> c, int b) => b < c.At.Bodies ? c.SV(Motion(c, b)) + c.SV(Motion(c, b) + 3) : Zero;
    private static Vec3<T> Velocity(in BatchCell<T, KernelMemory> c, int b) => b < c.At.Bodies ? c.SV(Motion(c, b) + 10) * (c.F(c.At.BodyAt + b * BatchSize.Body) / MassScale(c, b)) : Zero;
    private static Vec3<T> Angular(in BatchCell<T, KernelMemory> c, int b) => b < c.At.Bodies ? Turned(c, b, 2, c.SV(Motion(c, b) + 13)) : Zero;

    /// <summary>今の向きでの慣性（from = 8）か、その逆（from = 2）を掛ける。</summary>
    private static Vec3<T> Turned(in BatchCell<T, KernelMemory> c, int b, int from, Vec3<T> v)
    {
        var (q, at) = (Turn(c, b), c.At.BodyAt + b * BatchSize.Body + from);
        var o = q.Conjugate().Rotate(v) * (from == 2 ? T.One / MassScale(c, b) : MassScale(c, b));
        T xx = c.F(at), yy = c.F(at + 1), zz = c.F(at + 2), xy = c.F(at + 3), yz = c.F(at + 4), zx = c.F(at + 5);
        return q.Rotate(new(xx * o.X + xy * o.Y + zx * o.Z, xy * o.X + yy * o.Y + yz * o.Z, zx * o.X + yz * o.Y + zz * o.Z));
    }

    private static void Put(ArrayView<float> to, int at, Vec3<T> v)
    {
        to[at] = TReal.ToFloat(v.X);
        to[at + 1] = TReal.ToFloat(v.Y);
        to[at + 2] = TReal.ToFloat(v.Z);
    }

    /// <summary>StateLayout の並びで、世界の状態を書く。1つの処理が、物か関節を1つ受け持つ。</summary>
    /// <param name="bodies">書く物の、計算での番号。</param>
    /// <param name="joints">書く関節の、計算での番号。</param>
    public static void States(Index1D index, BatchData<T> d, ArrayView<int> bodies, ArrayView<int> joints, ArrayView<float> to)
    {
        int count = bodies.IntLength + joints.IntLength + 1, world = index / count, k = index % count;
        var c = Cell(d, world);
        var start = world * (bodies.IntLength * StateLayout.Body + joints.IntLength * StateLayout.Joint + 1);
        if (k < bodies.IntLength)
        {
            var b = bodies[k];
            var at = start + k * StateLayout.Body;
            var q = Turn(c, b);
            Put(to, at, Center(c, b));
            to[at + StateLayout.Turn] = TReal.ToFloat(q.X);
            to[at + StateLayout.Turn + 1] = TReal.ToFloat(q.Y);
            to[at + StateLayout.Turn + 2] = TReal.ToFloat(q.Z);
            to[at + StateLayout.Turn + 3] = TReal.ToFloat(q.W);
            Put(to, at + StateLayout.Velocity, Velocity(c, b));
            Put(to, at + StateLayout.Angular, Angular(c, b));
            // 1ステップは、触れる時などに細かく分かれる。最後の1つの力積と、その時間から求める。
            var push = T.Zero;
            for (var i = 0; i < c.SI(c.At.CountWhole + BatchStep<T, TReal, KernelMemory>.OldCount); i++)
            {
                int p = c.SI(c.At.OldWhole + i * 2), r = c.SI(c.At.OldWhole + i * 2 + 1);
                if (c.FI(c.At.PartWhole + p * BatchSize.PartWhole + 1) == b || c.FI(c.At.PartWhole + r * BatchSize.PartWhole + 1) == b)
                    push += c.S(c.At.OldAt + i * BatchSize.Old + 3);
            }
            to[at + StateLayout.Touch] = TReal.ToFloat(push / c.S(c.At.SumAt + BatchStep<T, TReal, KernelMemory>.SupportTime));
        }
        else if (k < count - 1)
        {
            var b = joints[k - bodies.IntLength];
            var at = start + bodies.IntLength * StateLayout.Body + (k - bodies.IntLength) * StateLayout.Joint;
            to[at] = TReal.ToFloat(c.S(c.At.DriveAt + b * BatchSize.Drive));
            to[at + StateLayout.Rate] = TReal.ToFloat(JointRate(c, b));
            to[at + StateLayout.Effort] = TReal.ToFloat(c.S(c.At.DriveAt + b * BatchSize.Drive + 2));
        }
        else
            to[start + bodies.IntLength * StateLayout.Body + joints.IntLength * StateLayout.Joint] = c.SI(c.At.CountWhole + BatchStep<T, TReal, KernelMemory>.Failure) != 0 ? 1f : 0f;
    }

    private static T JointRate(in BatchCell<T, KernelMemory> c, int b)
    {
        int kind = About(c, b, 1), first = About(c, b, 2), second = About(c, b, 3), at = c.At.JointAt + b * BatchSize.Joint;
        var axis = Turn(c, first).Rotate(c.FV(at + 6));
        if (kind == (int)JointKind.Hinge)
            return Vec3<T>.Dot(axis, Angular(c, second) - Angular(c, first));
        if (kind != (int)JointKind.Slide)
            return T.Zero;
        var arm = Turn(c, second).Rotate(c.FV(at + 3));
        var point = Center(c, second) + arm - Center(c, first);
        return Vec3<T>.Dot(axis, Velocity(c, second) + Vec3<T>.Cross(Angular(c, second), arm) - Velocity(c, first) - Vec3<T>.Cross(Angular(c, first), point));
    }

    /// <summary>印の付いた世界で、物 body とつながった物すべてを、つなぎ方を保ったまま、持ち上げ、関節を曲げ、動きを加える。</summary>
    /// <param name="slots">Joints の順の、関節の計算での番号。body とつながっていること。</param>
    /// <param name="changes">[世界] ごとに、ChangeLayout の並び。関節を曲げると、その先の物が、元の速度のまま向きに合わせて回る。</param>
    public static void Change(Index1D world, BatchData<T> d, int body, ArrayView<int> slots, ArrayView<int> marked, ArrayView<float> changes)
    {
        if (marked[world] == 0)
            return;
        var c = Cell(d, world);
        int start = About(c, body, 4), end = About(c, body, 5), own = world * (ChangeLayout.Joints + slots.IntLength);
        for (var k = 0; k < slots.IntLength; k++)
        {
            int b = slots[k], drive = c.At.DriveAt + b * BatchSize.Drive, kind = About(c, b, 1), at = c.At.JointAt + b * BatchSize.Joint;
            int first = About(c, b, 2), second = About(c, b, 3);
            var old = c.S(drive);
            var next = old + TReal.FromFloat(changes[own + ChangeLayout.Joints + k]);
            if (About(c, b, 6) != 0)
                next = T.Max(c.F(at + 19), T.Min(c.F(at + 20), next));
            c.S(drive, next);
            var axis = Turn(c, first).Rotate(c.FV(at + 6));
            var point = Center(c, second) + Turn(c, second).Rotate(c.FV(at + 3));
            // 値は、2つ目の物が1つ目の物に対して動く向きに増える。根から遠い方が1つ目なら、逆に動かす。
            var half = (next - old) * TReal.From(second == b ? 0.5 : -0.5);
            var turns = kind == (int)JointKind.Hinge;
            var q = new Quat<T>(axis.X * TReal.Sin(half), axis.Y * TReal.Sin(half), axis.Z * TReal.Sin(half), TReal.Cos(half));
            for (var i = start; i < end; i++)
            {
                var up = i;
                while (up != b && up < c.At.Bodies)
                    up = About(c, up, 0);
                if (up != b)
                    continue;
                var to = Motion(c, i);
                var center = Center(c, i);
                c.SV(to, turns ? point + q.Rotate(center - point) : center + axis * (half + half));
                c.SV(to + 3, Zero);
                if (!turns)
                    continue;
                c.SQ(to + 6, Normalized(q * c.SQ(to + 6)));
                c.SV(to + 10, q.Rotate(c.SV(to + 10)));
                c.SV(to + 13, q.Rotate(c.SV(to + 13)));
            }
        }
        var lift = TReal.FromFloat(changes[own + ChangeLayout.Lift]);
        var velocity = new Vec3<T>(TReal.FromFloat(changes[own + 1]), TReal.FromFloat(changes[own + 2]), TReal.FromFloat(changes[own + 3]));
        var angular = new Vec3<T>(TReal.FromFloat(changes[own + 4]), TReal.FromFloat(changes[own + 5]), TReal.FromFloat(changes[own + 6]));
        var middle = Center(c, body);
        var facing = TReal.FromFloat(changes[own + ChangeLayout.Turn] * 0.5f);
        if (facing != T.Zero)
        {
            var q = new Quat<T>(T.Zero, T.Zero, TReal.Sin(facing), TReal.Cos(facing));
            for (var i = start; i < end; i++)
            {
                var to = Motion(c, i);
                c.SV(to, middle + q.Rotate(Center(c, i) - middle));
                c.SV(to + 3, Zero);
                c.SQ(to + 6, Normalized(q * c.SQ(to + 6)));
                c.SV(to + 10, q.Rotate(c.SV(to + 10)));
                c.SV(to + 13, q.Rotate(c.SV(to + 13)));
            }
        }
        c.SI(c.At.CountWhole + BatchStep<T, TReal, KernelMemory>.Fresh, 1);
        if (c.At.Water != 0)
            for (var p = 0; p < c.At.Parts; p++)
                c.S(c.At.CarriedAt + p * BatchSize.Carried + 6, T.Zero);
        for (var i = start; i < end; i++)
        {
            var at = Motion(c, i);
            // 全体が1つの固い物のように動くので、関節の条件を破らない。
            c.SV(at + 10, c.SV(at + 10) + (velocity + Vec3<T>.Cross(angular, Center(c, i) - middle)) * (c.F(c.At.BodyAt + i * BatchSize.Body + 1) * MassScale(c, i)));
            c.SV(at + 13, c.SV(at + 13) + Turned(c, i, 8, angular));
            c.S(at, c.S(at) + TReal.FromFloat(changes[own + ChangeLayout.Shift]));
            c.S(at + 1, c.S(at + 1) + TReal.FromFloat(changes[own + ChangeLayout.Shift + 1]));
            c.S(at + 2, c.S(at + 2) + lift);
        }
    }

    private static Quat<T> Normalized(Quat<T> q)
    {
        var one = T.One / TReal.Sqrt(q.X * q.X + q.Y * q.Y + q.Z * q.Z + q.W * q.W);
        return new(q.X * one, q.Y * one, q.Z * one, q.W * one);
    }
}
