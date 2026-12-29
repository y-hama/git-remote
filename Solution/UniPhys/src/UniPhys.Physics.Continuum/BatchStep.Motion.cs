using System.Numerics;
using System.Runtime.CompilerServices;

namespace UniPhys.Physics.Continuum;

/// <summary>物の動きを、組の根の動きと、関節の角度や距離だけで表す。</summary>
/// <remarks>
/// 関節でつながった物の組は、根から枝分かれする木になる。動ける向き（自由度）の速さ v から、すべての物の速度が決まるので、関節がずれることは無い。
/// 運動方程式は M(q) dv/dt + C(q, v) = 力。M は、動けない向きを除いた質量の行列で、枝の形のまま分解できるので、手間は物の数に比例する。
/// 向きと速度は世界の座標で、位置は組の根の重心 O から測る。FP32 でも、原点から離れた所で桁が落ちない。
/// </remarks>
internal static partial class BatchStep<T, TReal, TMemory>
{
    // ---- 自由度 ----

    private static int Root(in BatchCell<T, TMemory> c, int b) => c.FI(c.At.BodyWhole + b * bodyWhole);
    /// <summary>物 b の自由度の、最初の番号と数。</summary>
    private static int Way(in BatchCell<T, TMemory> c, int b) => c.FI(c.At.BodyWhole + b * bodyWhole + 8);
    private static int Ways(in BatchCell<T, TMemory> c, int b) => c.FI(c.At.BodyWhole + b * bodyWhole + 9);
    /// <summary>物 b の組の自由度の、始まりと終わり。</summary>
    private static int TreeStart(in BatchCell<T, TMemory> c, int b) => c.FI(c.At.BodyWhole + b * bodyWhole + 10);
    private static int TreeEnd(in BatchCell<T, TMemory> c, int b) => c.FI(c.At.BodyWhole + b * bodyWhole + 11);
    /// <summary>根の側の、次の自由度。無ければ −1。</summary>
    private static int Next(in BatchCell<T, TMemory> c, int way) => c.FI(c.At.WayWhole + way * 2);
    /// <summary>自由度が属する組の、最初の自由度。</summary>
    private static int FirstWay(in BatchCell<T, TMemory> c, int way) => c.FI(c.At.WayWhole + way * 2 + 1);
    /// <summary>空間に対して自由に動く根か。</summary>
    private static bool Floats(in BatchCell<T, TMemory> c, int b) => Joint(c, b) < 0;
    /// <summary>関節の値が増える時に、根から遠い方の物が動く向き。</summary>
    private static T Sense(in BatchCell<T, TMemory> c, int b) => Second(c, b) == b ? T.One : -T.One;

    /// <summary>自由度の向き。角速度と、O での速度。</summary>
    private static int Axis(in BatchCell<T, TMemory> c, int way) => c.At.AxisAt + way * 6;
    /// <summary>O から見た、物の重心。</summary>
    private static Vec3<T> Offset(in BatchCell<T, TMemory> c, int b) => c.WV(c.At.OffsetAt + b * 3);
    /// <summary>質量の行列。j は i と同じ組の、i より根に近い自由度。</summary>
    private static int Mass(in BatchCell<T, TMemory> c, int i, int j) => c.At.MassAt + i * c.At.Span + j - FirstWay(c, i);
    private static int Split(in BatchCell<T, TMemory> c, int i, int j) => c.At.SplitAt + i * c.At.Span + j - FirstWay(c, i);
    private static int Locked(in BatchCell<T, TMemory> c, int way) => c.At.FlagWhole + 2 * c.At.Bodies + way;

    private static Quat<T> Spun(Vec3<T> turn)
    {
        var angle = Length(turn);
        var half = angle * N(0.5);
        // 小さい角度では、sin(x)/x を級数で求める。
        var share = angle > N(1e-2) ? TReal.Sin(half) / angle : N(0.5) * (T.One - half * half / N(6));
        return new(turn.X * share, turn.Y * share, turn.Z * share, TReal.Cos(half));
    }

    private static Quat<T> Unit(Quat<T> q) => q * (T.One / TReal.Sqrt(q.Square));

    // ---- 位置と速度 ----

    /// <summary>根の位置と関節の値から、すべての物の位置と向き、自由度の向きを求める。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Pose(in BatchCell<T, TMemory> c)
    {
        for (var b = 0; b < c.At.Bodies; b++)
        {
            var at = c.At.MotionAt + b * motion;
            var way = Way(c, b);
            if (Floats(c, b))
            {
                c.WV(c.At.OffsetAt + b * 3, Zero);
                for (var i = 0; i < 3; i++)
                {
                    c.WV(Axis(c, way + i), Zero);
                    c.WV(Axis(c, way + i) + 3, Unit(i));
                    c.WV(Axis(c, way + 3 + i), Unit(i));
                    c.WV(Axis(c, way + 3 + i) + 3, Zero);
                }
            }
            else
                PoseLinked(c, b, at, way);
            var turn = c.SQ(at + 6);
            Turned(c, c.At.BodyAt + b * body + 2, turn, c.At.TurnAt + b * 12);
            Turned(c, c.At.BodyAt + b * body + 8, turn, c.At.TurnAt + b * 12 + 6);
            var scale = MassScale(c, b);
            for (var k = 0; k < 6; k++)
            {
                c.W(c.At.TurnAt + b * 12 + k, c.W(c.At.TurnAt + b * 12 + k) / scale);
                c.W(c.At.TurnAt + b * 12 + 6 + k, c.W(c.At.TurnAt + b * 12 + 6 + k) * scale);
            }
        }
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void PoseLinked(in BatchCell<T, TMemory> c, int b, int at, int way)
    {
        int root = Root(c, b), j = JointAt(c, b), d = DriveAt(c, b), kind = Joint(c, b);
        var isSecond = Second(c, b) == b;
        var from = Turn(c, root);
        var axis = c.FV(j + 6);
        var travel = (c.S(d) - c.F(j + 18)) * Sense(c, b);
        var turn = kind == hinge ? Unit(from * Spun(axis * travel)) : kind == ball ? Unit(from * c.SQ(d + 7)) : from;
        c.SQ(at + 6, turn);
        var arm = turn.Rotate(c.FV(isSecond ? j + 3 : j));
        var along = from.Rotate(axis);
        // 空間につながる物では、つなぐ点はワールド座標そのもの。
        var point = from.Rotate(c.FV(isSecond ? j : j + 3));
        if (kind == slide)
            point += along * travel;
        Vec3<T> joint;
        if (Moves(c, root))
        {
            joint = Offset(c, root) + point;
            var offset = joint - arm;
            c.WV(c.At.OffsetAt + b * 3, offset);
            var top = c.At.MotionAt + Start(c, b) * motion;
            // 根の位置に足す時に失う端数を、別に持つ。
            var (whole, rest) = (c.SV(top), c.SV(top + 3) + offset);
            var sum = whole + rest;
            c.SV(at, sum);
            c.SV(at + 3, rest - (sum - whole));
        }
        else
        {
            joint = arm;
            c.WV(c.At.OffsetAt + b * 3, Zero);
            c.SV(at, point - arm);
            c.SV(at + 3, Zero);
        }
        if (kind == ball)
        {
            for (var i = 0; i < 3; i++)
            {
                var one = from.Rotate(Unit(i));
                c.WV(Axis(c, way + i), one);
                c.WV(Axis(c, way + i) + 3, Vec3<T>.Cross(joint, one));
            }
            var (p, q) = (Turn(c, First(c, b)).Rotate(axis), Turn(c, Second(c, b)).Rotate(c.FV(j + 15)));
            c.S(d, TReal.Atan2(Length(Vec3<T>.Cross(p, q)), Vec3<T>.Dot(p, q)));
            return;
        }
        along = along * Sense(c, b);
        c.WV(Axis(c, way), kind == hinge ? along : Zero);
        c.WV(Axis(c, way) + 3, kind == hinge ? Vec3<T>.Cross(joint, along) : along);
    }

    /// <summary>自由度の速さから、すべての物の重心の速度と角速度を求めて、SpeedAt に置く。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Carry(in BatchCell<T, TMemory> c, int rates)
    {
        for (var b = 0; b < c.At.Bodies; b++)
        {
            var (spin, flow) = (Zero, Zero);
            var root = Root(c, b);
            if (Moves(c, root))
            {
                spin = Angular(c, root);
                flow = Velocity(c, root) - Vec3<T>.Cross(spin, Offset(c, root));
            }
            for (var i = Way(c, b); i < Way(c, b) + Ways(c, b); i++)
            {
                spin += c.WV(Axis(c, i)) * c.W(rates + i);
                flow += c.WV(Axis(c, i) + 3) * c.W(rates + i);
            }
            c.WV(Speed(c, b), flow + Vec3<T>.Cross(spin, Offset(c, b)));
            c.WV(Speed(c, b) + 3, spin);
        }
        c.WV(Speed(c, c.At.Bodies), Zero);
        c.WV(Speed(c, c.At.Bodies) + 3, Zero);
    }

    private static Vec3<T> TurnBy(in BatchCell<T, TMemory> c, int b, Vec3<T> v)
    {
        var at = c.At.TurnAt + b * 12 + 6;
        return Symmetric(c.W(at), c.W(at + 1), c.W(at + 2), c.W(at + 3), c.W(at + 4), c.W(at + 5), v);
    }

    /// <summary>物 b から先の全体の、質量、質量×重心、O のまわりの慣性を求める。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Gather(in BatchCell<T, TMemory> c)
    {
        for (var b = 0; b < c.At.Bodies; b++)
        {
            var (to, turn, mass, r) = (c.At.WholeAt + b * 10, c.At.TurnAt + b * 12 + 6, MassOf(c, b), Offset(c, b));
            c.W(to, mass);
            c.WV(to + 1, r * mass);
            c.W(to + 4, c.W(turn) + mass * (r.Y * r.Y + r.Z * r.Z));
            c.W(to + 5, c.W(turn + 1) + mass * (r.Z * r.Z + r.X * r.X));
            c.W(to + 6, c.W(turn + 2) + mass * (r.X * r.X + r.Y * r.Y));
            c.W(to + 7, c.W(turn + 3) - mass * r.X * r.Y);
            c.W(to + 8, c.W(turn + 4) - mass * r.Y * r.Z);
            c.W(to + 9, c.W(turn + 5) - mass * r.Z * r.X);
        }
        for (var b = c.At.Bodies - 1; b >= 0; b--)
            if (Moves(c, Root(c, b)))
                for (var i = 0; i < 10; i++)
                    c.W(c.At.WholeAt + Root(c, b) * 10 + i, c.W(c.At.WholeAt + Root(c, b) * 10 + i) + c.W(c.At.WholeAt + b * 10 + i));
    }

    /// <summary>質量の行列。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void MakeMass(in BatchCell<T, TMemory> c)
    {
        for (var b = 0; b < c.At.Bodies; b++)
        {
            var at = c.At.WholeAt + b * 10;
            var (mass, center) = (c.W(at), c.WV(at + 1));
            for (var i = Way(c, b); i < Way(c, b) + Ways(c, b); i++)
            {
                var (w, v) = (c.WV(Axis(c, i)), c.WV(Axis(c, i) + 3));
                var push = v * mass + Vec3<T>.Cross(w, center);
                var turn = Symmetric(c.W(at + 4), c.W(at + 5), c.W(at + 6), c.W(at + 7), c.W(at + 8), c.W(at + 9), w) + Vec3<T>.Cross(center, v);
                for (var j = i; j >= 0; j = Next(c, j))
                    c.W(Mass(c, i, j), Vec3<T>.Dot(c.WV(Axis(c, j)), turn) + Vec3<T>.Dot(c.WV(Axis(c, j) + 3), push));
            }
        }
    }

    /// <summary>
    /// 帯電した物体どうしのクーロン力を、物ごとの力と重心のまわりのモーメントにして OutsideAt に置く。電荷は各物体の中心にあるとみなし
    /// （球では正確）、2つの外接球の半径の和より近い分は、一様に帯電した球の中と同じように距離に比例して弱める。
    /// </summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Charge(in BatchCell<T, TMemory> c, Vec3<T> gravity, T step)
    {
        for (var i = 0; i < c.At.Bodies * 6; i++)
            c.W(c.At.OutsideAt + i, T.Zero);
        if (c.At.Charged == 0)
            return;
        if (c.At.Pushed != 0)
            Pushes(c);
        for (var p = 0; p < c.At.Parts; p++)
        {
            var (at, a) = (PartAt(c, p), BodyOf(c, p));
            var q = c.F(at + 15);
            if (q == T.Zero || !Moves(c, a))
                continue;
            var arm = Turn(c, a).Rotate(c.FV(at));
            var force = Zero;
            for (var o = 0; o < c.At.Parts; o++)
            {
                var (to, b) = (PartAt(c, o), BodyOf(c, o));
                var other = c.F(to + 15);
                if (other == T.Zero || a == b)
                    continue;
                var away = arm - Turn(c, b).Rotate(c.FV(to)) - Between(c, a, b);
                var distance = T.Max(Length(away), c.F(at + 11) + c.F(to + 11));
                // クーロンの定数。
                force += away * (N(8.9875517923e9) * q * other / (distance * distance * distance));
            }
            var slot = c.At.OutsideAt + a * 6;
            c.WV(slot, c.WV(slot) + force);
            c.WV(slot + 3, c.WV(slot + 3) + Vec3<T>.Cross(arm, force));
        }
        if (c.At.Water != 0)
            Soak(c, gravity, step);
        if (c.At.Air != 0)
            Blow(c, gravity);
    }

    /// <summary>指示の力とモーメントを OutsideAt に足す。次に指示が変わるまで、同じ力が働き続ける。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Pushes(in BatchCell<T, TMemory> c)
    {
        for (var b = 0; b < c.At.Bodies; b++)
        {
            var slot = c.At.OutsideAt + b * 6;
            c.WV(slot, c.WV(slot) + new Vec3<T>(c.O(b, BatchSize.Push), c.O(b, BatchSize.Push + 1), c.O(b, BatchSize.Push + 2)));
            c.WV(slot + 3, c.WV(slot + 3) + new Vec3<T>(c.O(b, BatchSize.Push + 3), c.O(b, BatchSize.Push + 4), c.O(b, BatchSize.Push + 5)));
        }
    }

    /// <summary>
    /// 式の水が物体に働く力を OutsideAt に足す。表面の点ごとに、水圧（合計が浮力になる）、面に向かって進む抵抗、面に沿う摩擦を求める。
    /// <para>
    /// 付加質量は向きによって違う（<see cref="AddedMass"/>）。解く質量には最も大きい値を足してあるので、足し過ぎた分の運動量
    /// q = (浸かる割合 × その向きの値 − 足した値) × 速度 を部品ごとに求め、前の刻みからの変化を力として戻す（解く運動量 + q が本当の運動量）。
    /// 向きで値が違うために働くモーメント（−速度 × q、細い体は流れに横向きになろうとする）も入る。力は1刻み遅れるが、刻みを重ねて正しい値に近づく。
    /// </para>
    /// </summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Soak(in BatchCell<T, TMemory> c, Vec3<T> gravity, T step)
    {
        var w = c.At.WaterAt;
        var (low, high, density) = (c.FV(w), c.FV(w + 3), c.F(w + 6));
        var weight = density * Length(gravity);
        for (var p = 0; p < c.At.Parts; p++)
        {
            var (at, a) = (PartAt(c, p), BodyOf(c, p));
            if (!Moves(c, a))
                continue;
            var wet = c.At.WetAt + p * BatchSize.Wet;
            int first = TReal.ToInt(c.F(wet)), count = TReal.ToInt(c.F(wet + 1));
            var turn = Turn(c, a);
            var own = new Quat<T>(c.F(at + 3), c.F(at + 4), c.F(at + 5), c.F(at + 6));
            var middle = turn.Rotate(c.FV(at));
            var center = Center(c, a) + Fraction(c, a);
            var (velocity, angular) = (Velocity(c, a), Angular(c, a));
            var (force, moment, under) = (Zero, Zero, T.Zero);
            for (var i = first; i < first + count; i++)
            {
                var from = c.At.SampleAt + i * BatchSize.Sample;
                var arm = middle + turn.Rotate(own.Rotate(c.FV(from)));
                var point = center + arm;
                if (point.Z >= high.Z || point.Z <= low.Z || point.X < low.X || point.X > high.X || point.Y < low.Y || point.Y > high.Y)
                    continue;
                var area = turn.Rotate(own.Rotate(c.FV(from + 3)));
                var size = Length(area);
                under += size;
                var normal = area * (T.One / T.Max(size, N(1e-12)));
                var push = area * (-weight * (high.Z - point.Z));
                var moving = velocity + Vec3<T>.Cross(angular, arm);
                var forward = Vec3<T>.Dot(moving, normal);
                if (forward > T.Zero)
                    push = push - normal * (N(0.5 * BatchWater.Drag) * density * forward * forward * size);
                var slide = moving - normal * forward;
                push = push - slide * (N(0.5 * BatchWater.Friction) * density * Length(slide) * size);
                force += push;
                moment += Vec3<T>.Cross(arm, push);
            }
            // 付加質量として重くした分に働く重力は、打ち消す。
            var scale = MassScale(c, a);
            var (most, mostTurn) = (c.F(wet + 2) * scale, c.F(wet + 3) * scale);
            var back = gravity * -most;
            force += back;
            moment += Vec3<T>.Cross(middle, back);

            // 足し過ぎた付加質量の運動量と角運動量。
            var facing = turn * own;
            var into = facing.Conjugate();
            var share = T.Min(T.One, under / c.F(wet + 10));
            var v = velocity + Vec3<T>.Cross(angular, middle);
            var (u, o) = (into.Rotate(v), into.Rotate(angular));
            var q = facing.Rotate(new((share * c.F(wet + 4) - most) * u.X, (share * c.F(wet + 5) - most) * u.Y, (share * c.F(wet + 6) - most) * u.Z));
            var l = facing.Rotate(new((share * c.F(wet + 7) - mostTurn) * o.X, (share * c.F(wet + 8) - mostTurn) * o.Y, (share * c.F(wet + 9) - mostTurn) * o.Z));
            var kept = c.At.CarriedAt + p * BatchSize.Carried;
            if (c.S(kept + 6) != T.Zero)
            {
                var rate = T.One / step;
                var pull = (c.SV(kept) - q) * rate;
                var twist = (c.SV(kept + 3) - l) * rate - Vec3<T>.Cross(v, q);
                force += pull;
                moment += twist + Vec3<T>.Cross(middle, pull);
            }
            c.SV(kept, q);
            c.SV(kept + 3, l);
            c.S(kept + 6, T.One);
            var slot = c.At.OutsideAt + a * 6;
            c.WV(slot, c.WV(slot) + force);
            c.WV(slot + 3, c.WV(slot + 3) + moment);
        }
    }

    /// <summary>組の全体に外から働く電気の力と、O のまわりのモーメント。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static (Vec3<T> Force, Vec3<T> Moment) Outside(in BatchCell<T, TMemory> c, int start)
    {
        var (force, moment) = (Zero, Zero);
        for (var b = start; b < End(c, start); b++)
        {
            var own = c.WV(c.At.OutsideAt + b * 6);
            force += own;
            moment += c.WV(c.At.OutsideAt + b * 6 + 3) + Vec3<T>.Cross(Offset(c, b), own);
        }
        return (force, moment);
    }

    /// <summary>重力と、動いているために要る力（遠心力など）。自由度ごとに to に置く。根では、遠心力などの分を CurveAt に分けて置く。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void MakeBias(in BatchCell<T, TMemory> c, Vec3<T> gravity, T step, int to)
    {
        Charge(c, gravity, step);
        for (var b = 0; b < c.At.Bodies; b++)
        {
            // 自由度の速さが変わらない時の、O での加速度。
            var (turn, flow) = (Zero, Zero);
            var root = Root(c, b);
            var (spin, velocity, r) = (Angular(c, b), Velocity(c, b), Offset(c, b));
            if (Moves(c, root))
            {
                var rootSpin = Angular(c, root);
                var rootFlow = Velocity(c, root) - Vec3<T>.Cross(rootSpin, Offset(c, root));
                (turn, flow) = (c.WV(c.At.CurveAt + root * 6), c.WV(c.At.CurveAt + root * 6 + 3));
                var (relative, slip) = (spin - rootSpin, velocity - Vec3<T>.Cross(spin, r) - rootFlow);
                turn += Vec3<T>.Cross(rootSpin, relative);
                flow += Vec3<T>.Cross(rootSpin, slip) + Vec3<T>.Cross(rootFlow, relative);
            }
            else if (Floats(c, b))
                flow = Vec3<T>.Cross(velocity, spin);
            c.WV(c.At.CurveAt + b * 6, turn);
            c.WV(c.At.CurveAt + b * 6 + 3, flow);
            var mass = MassOf(c, b);
            var push = (flow + Vec3<T>.Cross(turn, r) + Vec3<T>.Cross(spin, velocity)) * mass;
            var twist = TurnBy(c, b, turn) + Vec3<T>.Cross(spin, TurnBy(c, b, spin)) + Vec3<T>.Cross(r, push);
            var electric = c.WV(c.At.OutsideAt + b * 6);
            c.WV(c.At.ForceAt + b * 6, twist - c.WV(c.At.OutsideAt + b * 6 + 3) - Vec3<T>.Cross(r, electric));
            c.WV(c.At.ForceAt + b * 6 + 3, push - electric);
        }
        for (var b = c.At.Bodies - 1; b >= 0; b--)
        {
            var (twist, push) = (c.WV(c.At.ForceAt + b * 6), c.WV(c.At.ForceAt + b * 6 + 3));
            var root = Root(c, b);
            if (Moves(c, root))
            {
                c.WV(c.At.ForceAt + root * 6, c.WV(c.At.ForceAt + root * 6) + twist);
                c.WV(c.At.ForceAt + root * 6 + 3, c.WV(c.At.ForceAt + root * 6 + 3) + push);
            }
            // 重力は、先の全体の重心に働く。
            twist = twist - Vec3<T>.Cross(c.WV(c.At.WholeAt + b * 10 + 1), gravity);
            push = push - gravity * c.W(c.At.WholeAt + b * 10);
            for (var i = Way(c, b); i < Way(c, b) + Ways(c, b); i++)
                c.W(to + i, Vec3<T>.Dot(c.WV(Axis(c, i)), twist) + Vec3<T>.Dot(c.WV(Axis(c, i) + 3), push));
        }
    }

    /// <summary>組の全体の運動量と、O のまわりの角運動量。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static (Vec3<T> Push, Vec3<T> Twist) Total(in BatchCell<T, TMemory> c, int start)
    {
        var (push, twist) = (Zero, Zero);
        for (var b = start; b < End(c, start); b++)
        {
            var p = Velocity(c, b) * MassOf(c, b);
            push += p;
            twist += TurnBy(c, b, Angular(c, b)) + Vec3<T>.Cross(Offset(c, b), p);
        }
        return (push, twist);
    }

    /// <summary>
    /// 空間に浮いた組の全体の運動量を、KeptAt の値に合わせるように、根の動きを直す。
    /// 自由度の速さで進めると、向きが変わる分だけ運動量がわずかに変わる。外から力を受けない限り変わらないという法則を、そのまま満たさせる。
    /// </summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void KeepMomentum(in BatchCell<T, TMemory> c)
    {
        for (var b = 0; b < c.At.Bodies; b = End(c, b))
        {
            if (!Floats(c, b))
                continue;
            var (push, twist) = Total(c, b);
            push = c.WV(c.At.KeptAt + b * 6) - push;
            twist = c.WV(c.At.KeptAt + b * 6 + 3) - twist;
            var at = c.At.WholeAt + b * 10;
            var one = T.One / c.W(at);
            var center = c.WV(at + 1) * one;
            // 全体の重心のまわりの慣性の逆行列で、角速度の差を求める。
            var m = c.W(at);
            T xx = c.W(at + 4) - m * (center.Y * center.Y + center.Z * center.Z), yy = c.W(at + 5) - m * (center.Z * center.Z + center.X * center.X), zz = c.W(at + 6) - m * (center.X * center.X + center.Y * center.Y);
            T xy = c.W(at + 7) + m * center.X * center.Y, yz = c.W(at + 8) + m * center.Y * center.Z, zx = c.W(at + 9) + m * center.Z * center.X;
            T a = yy * zz - yz * yz, d = zx * yz - xy * zz, e = xy * yz - zx * yy;
            var inverse = T.One / (xx * a + xy * d + zx * e);
            var spin = Symmetric(a * inverse, (xx * zz - zx * zx) * inverse, (xx * yy - xy * xy) * inverse, d * inverse, (xy * zx - xx * yz) * inverse, e * inverse, twist - Vec3<T>.Cross(center, push));
            var flow = push * one - Vec3<T>.Cross(spin, center);
            var way = c.At.RateAt + Way(c, b);
            c.WV(way, c.WV(way) + flow);
            c.WV(way + 3, c.WV(way + 3) + spin);
            for (var i = b; i < End(c, b); i++)
            {
                c.WV(Speed(c, i), Velocity(c, i) + flow + Vec3<T>.Cross(spin, Offset(c, i)));
                c.WV(Speed(c, i) + 3, Angular(c, i) + spin);
            }
        }
    }

    // ---- 連立方程式 ----

    /// <summary>質量の行列を、枝の形のまま分解する。</summary>
    /// <param name="time">0 なら、そのまま。正なら、その間に働く抵抗と、動きを決めた自由度（Locked）も入れる。</param>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Factor(in BatchCell<T, TMemory> c, T time)
    {
        for (var i = 0; i < c.At.Ways; i++)
            for (var j = i; j >= 0; j = Next(c, j))
            {
                var value = c.W(Mass(c, i, j));
                if (time > T.Zero && (c.WI(Locked(c, i)) != 0 || c.WI(Locked(c, j)) != 0))
                    value = i == j ? T.One : T.Zero;
                else if (i == j && time > T.Zero)
                    value += c.W(c.At.DampAt + i) * time * N(0.5);
                c.W(Split(c, i, j), value);
            }
        for (var k = c.At.Ways - 1; k >= 0; k--)
        {
            var one = T.One / c.W(Split(c, k, k));
            c.W(Split(c, k, k), one);
            for (var i = Next(c, k); i >= 0; i = Next(c, i))
            {
                var share = c.W(Split(c, k, i));
                if (share == T.Zero)
                    continue;
                share *= one;
                for (var j = i; j >= 0; j = Next(c, j))
                    c.W(Split(c, i, j), c.W(Split(c, i, j)) - share * c.W(Split(c, k, j)));
                c.W(Split(c, k, i), share);
            }
        }
    }

    /// <summary>組の自由度 [start, end) について、x に置いた力積を、それによる速さの変化に変える。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Solve(in BatchCell<T, TMemory> c, int start, int end, int x)
    {
        for (var i = end - 1; i >= start; i--)
        {
            var value = c.W(x + i - start);
            if (value != T.Zero)
                for (var j = Next(c, i); j >= 0; j = Next(c, j))
                    c.W(x + j - start, c.W(x + j - start) - c.W(Split(c, i, j)) * value);
        }
        for (var i = start; i < end; i++)
        {
            var sum = c.W(x + i - start) * c.W(Split(c, i, i));
            for (var j = Next(c, i); j >= 0; j = Next(c, j))
                sum -= c.W(Split(c, i, j)) * c.W(x + j - start);
            c.W(x + i - start, sum);
        }
    }

    // ---- 力積の行 ----

    // 行ごとに、力の向き3つ、自由度ごとの効き方、力積1つによる自由度ごとの速さの変化。
    private static int Row(in BatchCell<T, TMemory> c, int row) => c.At.RowAt + row * (3 + 2 * c.At.RowSpan);
    private static int RowBody(in BatchCell<T, TMemory> c, int row, int side) => c.WI(c.At.RowWhole + row * 2 + side);
    /// <summary>行の side の側の物の、組の自由度の数。両方が同じ組の時は、1つ目の側に含める。</summary>
    private static int RowWays(in BatchCell<T, TMemory> c, int row, int side)
    {
        int b = RowBody(c, row, side), a = RowBody(c, row, 0);
        return !Moves(c, b) || side == 1 && Moves(c, a) && Start(c, a) == Start(c, b) ? 0 : TreeEnd(c, b) - TreeStart(c, b);
    }

    /// <summary>物 b の点 arm（重心から測る）に加える力の、自由度ごとの効き方を加える。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Effect(in BatchCell<T, TMemory> c, int b, Vec3<T> arm, Vec3<T> force, int to)
    {
        var twist = Vec3<T>.Cross(Offset(c, b) + arm, force);
        var start = TreeStart(c, b);
        // 根へ向かう道の上の自由度だけに効く。物 b の自由度が無いことは無い。
        for (var i = Way(c, b) + Ways(c, b) - 1; i >= 0; i = Next(c, i))
            c.W(to + i - start, c.W(to + i - start) + Vec3<T>.Dot(c.WV(Axis(c, i)), twist) + Vec3<T>.Dot(c.WV(Axis(c, i) + 3), force));
    }

    /// <summary>行の効き方から、力積1つによる速さの変化を求める。</summary>
    private static void Answer(in BatchCell<T, TMemory> c, int row)
    {
        var at = Row(c, row) + 3;
        for (var side = 0; side < 2; side++)
        {
            var count = RowWays(c, row, side);
            if (count == 0)
                continue;
            var start = TreeStart(c, RowBody(c, row, side));
            var to = at + c.At.RowSpan;
            for (var i = 0; i < count; i++)
                c.W(to + i, c.WI(Locked(c, start + i)) != 0 ? T.Zero : c.W(at + i));
            Solve(c, start, start + count, to);
            at += count;
        }
    }

    /// <summary>点 arm（a の重心から測る）で a と b が向き合う、法線と2つの接線の行を作る。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void SetPoint(in BatchCell<T, TMemory> c, int row, int a, int b, Vec3<T> arm, Vec3<T> normal)
    {
        var (u, v) = BatchContacts<T, TReal, TMemory>.Plane(normal);
        var other = arm - Between(c, a, b);
        for (var i = 0; i < 3; i++)
        {
            var way = i == 0 ? normal : i == 1 ? u : v;
            c.WI(c.At.RowWhole + (row + i) * 2, a);
            c.WI(c.At.RowWhole + (row + i) * 2 + 1, b);
            var at = Row(c, row + i);
            c.WV(at, way);
            for (var k = 0; k < c.At.RowSpan; k++)
                c.W(at + 3 + k, T.Zero);
            if (Moves(c, a))
                Effect(c, a, arm, way * -T.One, at + 3);
            if (Moves(c, b))
                Effect(c, b, other, way, at + 3 + (Moves(c, a) && Start(c, a) != Start(c, b) ? RowWays(c, row + i, 0) : 0));
            Answer(c, row + i);
        }
    }

    /// <summary>関節 b の、値が増える向きの行。範囲の上の端では、逆の向きにする。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void SetDrive(in BatchCell<T, TMemory> c, int row, int b, bool reversed)
    {
        c.WI(c.At.RowWhole + row * 2, b);
        c.WI(c.At.RowWhole + row * 2 + 1, c.At.Bodies);
        var at = Row(c, row) + 3;
        for (var k = 0; k < c.At.RowSpan; k++)
            c.W(at + k, T.Zero);
        var sign = reversed ? -T.One : T.One;
        for (var i = 0; i < Ways(c, b); i++)
            c.W(at + Way(c, b) - TreeStart(c, b) + i, sign * Lean(c, b, i));
        Answer(c, row);
    }

    /// <summary>関節 b の i 番目の自由度が、関節の値を増やす割合。玉の関節では、値は軸の傾き。</summary>
    private static T Lean(in BatchCell<T, TMemory> c, int b, int i)
    {
        if (Joint(c, b) != ball)
            return T.One;
        var (axis, found) = Tilt(c, b);
        return found ? Vec3<T>.Dot(axis, c.WV(Axis(c, Way(c, b) + i))) * Sense(c, b) : T.Zero;
    }

    /// <summary>玉の関節の、傾きが増える向き。傾いていなければ Found が偽。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static (Vec3<T> Axis, bool Found) Tilt(in BatchCell<T, TMemory> c, int b)
    {
        var j = JointAt(c, b);
        var tilt = Vec3<T>.Cross(Turn(c, First(c, b)).Rotate(c.FV(j + 6)), Turn(c, Second(c, b)).Rotate(c.FV(j + 15)));
        var length = Length(tilt);
        return length < N(1e-6) ? (Zero, false) : (tilt * (T.One / length), true);
    }

    /// <summary>関節 b の値が増える速さ。</summary>
    private static T WayRate(in BatchCell<T, TMemory> c, int b, int rates)
    {
        var sum = T.Zero;
        for (var i = 0; i < Ways(c, b); i++)
            sum += Lean(c, b, i) * c.W(rates + Way(c, b) + i);
        return sum;
    }

    /// <summary>行の向きの速さ。rates は、自由度の速さの場所。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static T Rate(in BatchCell<T, TMemory> c, int row, int rates)
    {
        var at = Row(c, row) + 3;
        var sum = T.Zero;
        for (var side = 0; side < 2; side++)
        {
            var count = RowWays(c, row, side);
            if (count == 0)
                continue;
            var start = rates + TreeStart(c, RowBody(c, row, side));
            for (var i = 0; i < count; i++)
                sum += c.W(at + i) * c.W(start + i);
            at += count;
        }
        return sum;
    }

    /// <summary>行の力積を加えた分だけ、自由度の速さを変える。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Kick(in BatchCell<T, TMemory> c, int row, T push, int rates)
    {
        if (push == T.Zero)
            return;
        var at = Row(c, row) + 3 + c.At.RowSpan;
        for (var side = 0; side < 2; side++)
        {
            var count = RowWays(c, row, side);
            if (count == 0)
                continue;
            var start = rates + TreeStart(c, RowBody(c, row, side));
            for (var i = 0; i < count; i++)
                c.W(start + i, c.W(start + i) + c.W(at + i) * push);
            at += count;
        }
    }

    // 次の2つは、ばねの計算で続けて呼ぶ Kick と Rate をまとめたもの。同じ値を何度も読み書きしないだけで、結果は変わらない。
    // 1つの点の法線と接線の3行は、同じ物の組に加わるので、自由度の並びが同じ。

    /// <summary>行 row の力積を加え、続く2つの行（接線）の速さを返す。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static (T U, T V) KickThenSlip(in BatchCell<T, TMemory> c, int row, T push, int rates)
    {
        int at = Row(c, row) + 3, next = Row(c, row + 1) + 3, last = Row(c, row + 2) + 3, span = c.At.RowSpan, offset = 0;
        T u = T.Zero, v = T.Zero;
        for (var side = 0; side < 2; side++)
        {
            var count = RowWays(c, row, side);
            if (count == 0)
                continue;
            var start = rates + TreeStart(c, RowBody(c, row, side));
            for (var i = 0; i < count; i++)
            {
                var speed = c.W(start + i) + c.W(at + span + offset + i) * push;
                c.W(start + i, speed);
                u += c.W(next + offset + i) * speed;
                v += c.W(last + offset + i) * speed;
            }
            offset += count;
        }
        return (u, v);
    }

    /// <summary>行 row + 1 と row + 2（接線）の力積を、まとめて加える。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void KickSlip(in BatchCell<T, TMemory> c, int row, T first, T second, int rates)
    {
        int next = Row(c, row + 1) + 3 + c.At.RowSpan, last = Row(c, row + 2) + 3 + c.At.RowSpan, offset = 0;
        for (var side = 0; side < 2; side++)
        {
            var count = RowWays(c, row, side);
            if (count == 0)
                continue;
            var start = rates + TreeStart(c, RowBody(c, row, side));
            for (var i = 0; i < count; i++)
                c.W(start + i, c.W(start + i) + c.W(next + offset + i) * first + c.W(last + offset + i) * second);
            offset += count;
        }
    }

    /// <summary>行 from の力積1つで変わる、行 row の速さ。どの物に加わる行の組でもよい。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static T Softness(in BatchCell<T, TMemory> c, int row, int from)
    {
        var sum = T.Zero;
        var own = Row(c, row) + 3;
        for (var side = 0; side < 2; side++)
        {
            var count = RowWays(c, row, side);
            if (count == 0)
                continue;
            var start = TreeStart(c, RowBody(c, row, side));
            var other = Row(c, from) + 3 + c.At.RowSpan;
            for (var k = 0; k < 2; k++)
            {
                var ways = RowWays(c, from, k);
                if (ways > 0 && TreeStart(c, RowBody(c, from, k)) == start)
                    for (var i = 0; i < count; i++)
                        sum += c.W(own + i) * c.W(other + i);
                other += ways;
            }
            own += count;
        }
        return sum;
    }

    // ---- 始まりと終わり ----

    /// <summary>物ごとの位置と運動量から、自由度の速さを求める。関節が許さない速度は、力積で止めた時と同じだけ失われる。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Begin(in BatchCell<T, TMemory> c)
    {
        for (var b = 0; b < c.At.Bodies; b++)
            if (Joint(c, b) == ball)
                c.SQ(DriveAt(c, b) + 7, Turn(c, Root(c, b)).Conjugate() * Turn(c, b));
        Pose(c);
        Gather(c);
        MakeMass(c);
        Factor(c, T.Zero);
        for (var i = 0; i < c.At.Ways; i++)
            c.W(c.At.RateAt + i, T.Zero);
        for (var b = 0; b < c.At.Bodies; b++)
        {
            var at = c.At.MotionAt + b * motion;
            var push = c.SV(at + 10);
            var twist = c.SV(at + 13) + Vec3<T>.Cross(Offset(c, b), push);
            for (var i = Way(c, b) + Ways(c, b) - 1; i >= 0; i = Next(c, i))
                c.W(c.At.RateAt + i, c.W(c.At.RateAt + i) + Vec3<T>.Dot(c.WV(Axis(c, i)), twist) + Vec3<T>.Dot(c.WV(Axis(c, i) + 3), push));
        }
        for (var b = 0; b < c.At.Bodies; b = End(c, b))
            Solve(c, TreeStart(c, b), TreeEnd(c, b), c.At.RateAt + TreeStart(c, b));
        c.SI(c.At.CountWhole + Fresh, 0);
        c.S(c.At.SumAt + BiasTime, T.Zero);
        Carry(c, c.At.RateAt);
    }

    /// <summary>
    /// 外で書き換えた運動量を、関節が許す速さに直して、物ごとの運動量に書き戻す。力積は、質量の行列を通して関節でつながった物に伝わる。CPU で使う。
    /// </summary>
    public static void Refresh(in BatchCell<T, TMemory> c)
    {
        Begin(c);
        Keep(c);
    }

    /// <summary>
    /// 物の重心に力積と角力積を同時に加えた時の、速度と角速度の変化を、関節で伝わる分まで含めて、values に上書きする。物は動かさない。CPU で使う。
    /// time の間に働く抵抗と、強さに余裕があって速さを保つモーターも入れる。
    /// </summary>
    /// <param name="values">物ごとの、加える力積と角力積。</param>
    public static void Respond(in BatchCell<T, TMemory> c, T time, Span<(Vec3<T> Linear, Vec3<T> Angular)> values)
    {
        Begin(c);
        for (var i = 0; i < c.At.Ways; i++)
            c.W(c.At.FirstRateAt + i, c.W(c.At.RateAt + i));
        Lock(c, time);
        Factor(c, time);
        for (var i = 0; i < c.At.Ways; i++)
            c.W(c.At.RateAt + i, T.Zero);
        for (var b = 0; b < c.At.Bodies; b++)
        {
            var (push, turn) = values[b];
            var twist = turn + Vec3<T>.Cross(Offset(c, b), push);
            for (var i = Way(c, b) + Ways(c, b) - 1; i >= 0; i = Next(c, i))
                if (c.WI(Locked(c, i)) == 0)
                    c.W(c.At.RateAt + i, c.W(c.At.RateAt + i) + Vec3<T>.Dot(c.WV(Axis(c, i)), twist) + Vec3<T>.Dot(c.WV(Axis(c, i) + 3), push));
        }
        for (var b = 0; b < c.At.Bodies; b = End(c, b))
            Solve(c, TreeStart(c, b), TreeEnd(c, b), c.At.RateAt + TreeStart(c, b));
        Carry(c, c.At.RateAt);
        for (var b = 0; b < c.At.Bodies; b++)
            values[b] = (Velocity(c, b), Angular(c, b));
        // 次に進める時は、残した運動量から求め直す。
        c.SI(c.At.CountWhole + Fresh, 1);
    }

    /// <summary>物ごとの運動量と、自由度の速さを、次のステップと読み出しのために残す。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Keep(in BatchCell<T, TMemory> c)
    {
        for (var i = 0; i < c.At.Ways; i++)
            c.S(c.At.KeptRateAt + i, c.W(c.At.RateAt + i));
        for (var b = 0; b < c.At.Bodies; b++)
        {
            var at = c.At.MotionAt + b * motion;
            c.SV(at + 10, Velocity(c, b) * MassOf(c, b));
            c.SV(at + 13, TurnBy(c, b, Angular(c, b)));
        }
    }

    // ---- 移動 ----

    private static Vec3<T> Moved(in BatchCell<T, TMemory> c, int way, T half) =>
        (c.WV(c.At.FirstRateAt + way) + c.WV(c.At.RateAt + way)) * half + c.WV(c.At.ShiftAt + way);

    /// <summary>ステップの前後の平均の速さで動かす。食い込みを戻す分（ShiftAt）も加える。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Travel(in BatchCell<T, TMemory> c, Vec3<T> gravity, T time)
    {
        var half = N(0.5) * time;
        for (var b = 0; b < c.At.Bodies; b++)
        {
            var way = Way(c, b);
            if (Floats(c, b))
            {
                var at = c.At.MotionAt + b * motion;
                var move = Moved(c, way, half);
                // 運動量は O のまわりで数えるので、O が動いた分と、その間に重力が動いた先で働いた分を直す。
                var weight = gravity * (c.W(c.At.WholeAt + b * 10) * half);
                if (c.At.Charged != 0)
                    weight += Outside(c, b).Force * half;
                // 物が1つだけなら O は重心のままで、直す分は無い（丸めの誤差を足すと、止まっている向きが回り出す）。
                if (End(c, b) > b + 1)
                    c.WV(c.At.KeptAt + b * 6 + 3, c.WV(c.At.KeptAt + b * 6 + 3) - Vec3<T>.Cross(move, c.WV(c.At.KeptAt + b * 6) - weight));
                var (from, shift) = (c.SV(at), c.SV(at + 3) + move);
                var to = from + shift;
                c.SV(at, to);
                c.SV(at + 3, shift - (to - from));
                c.SQ(at + 6, Unit(Spun(Moved(c, way + 3, half)) * c.SQ(at + 6)));
            }
            else if (Joint(c, b) == ball)
                c.SQ(DriveAt(c, b) + 7, Unit(Spun(Moved(c, way, half)) * c.SQ(DriveAt(c, b) + 7)));
            else
            {
                var at = DriveAt(c, b);
                var move = (c.W(c.At.FirstRateAt + way) + c.W(c.At.RateAt + way)) * half + c.W(c.At.ShiftAt + way) + c.S(at + 6);
                var from = c.S(at);
                c.S(at, from + move);
                c.S(at + 6, move - (from + move - from));
            }
        }
    }
}
