using System.Numerics;
using System.Runtime.CompilerServices;
using ILGPU;
using UniPhys.Physics;

namespace UniPhys.Physics.Continuum;

/// <summary>計算を続けられない理由。</summary>
[Flags]
public enum BatchFailure
{
    None = 0,
    /// <summary>触れる点が、用意した数を超えた。</summary>
    TooManyContacts = 1,
    /// <summary>値が、数でなくなった。</summary>
    NotFinite = 2,
}

/// <summary>1つの世界を進める計算。GPU では1つの処理が1つの世界を受け持つ。</summary>
/// <remarks>
/// 物理の法則、時間刻みの決め方、衝突と摩擦の扱いは RigidSolver と同じ。違うのは、関節の連立方程式の解き方（BatchTree）と、決まった大きさの場所だけを使うこと、
/// FP32 でも動くように丸めの分だけ緩めた収束の判定。関節の輪と、物体どうしの引力は扱わない。
/// </remarks>
internal static partial class BatchStep<T, TReal, TMemory> where T : unmanaged, INumber<T> where TReal : struct, IReal<T> where TMemory : struct, IBatchMemory
{
    private const int maxImpacts = 64, maxSweeps = 60, maxDrivenSweeps = 200, maxCorrections = 12;
    /// <summary>状態の合計の並び。</summary>
    public const int Time = 0, Heat = 1, Work = 2, SupportTime = 3, LastStep = 4, TimeRest = 5, Sums = 6;
    public const int Steps = 0, Failure = 1, OldCount = 2, MostContacts = 3, Counts = 4;
    /// <summary>関節の種類。JointKind と同じ順。</summary>
    private const int hinge = (int)JointKind.Hinge, ball = (int)JointKind.Ball, slide = (int)JointKind.Slide;
    /// <summary>モーターの種類。</summary>
    public const int NoMotor = 0, Turning = 1, Placing = 2, Swinging = 3, Pushing = 4;
    private const int motorDrive = 0, brakeDrive = 1, endDrive = 2;
    private const int body = BatchSize.Body, bodyWhole = BatchSize.BodyWhole, motion = BatchSize.Motion, drive = BatchSize.Drive;

    private static T N(double v) => TReal.From(v);
    private static T Touch => TReal.From(1e-3);
    private static T Large => TReal.From(1e30);
    private static T Length(Vec3<T> v) => TReal.Sqrt(Vec3<T>.Dot(v, v));
    private static Vec3<T> Zero => new(T.Zero, T.Zero, T.Zero);
    private static Vec3<T> Unit(int axis) => new(axis == 0 ? T.One : T.Zero, axis == 1 ? T.One : T.Zero, axis == 2 ? T.One : T.Zero);

    public static void Kernel(Index1D world, BatchData<T> data, Vec3<T> gravity, T time) => Take(BatchCell<T, TMemory>.Of(data, world), gravity, time);

    // ---- 物の今の状態 ----

    private static bool Moves(in BatchCell<T, TMemory> c, int b) => b < c.At.Bodies;
    private static T Lightness(in BatchCell<T, TMemory> c, int b) => Moves(c, b) ? c.F(c.At.BodyAt + b * body) : T.Zero;
    private static Vec3<T> Center(in BatchCell<T, TMemory> c, int b) => Moves(c, b) ? c.SV(c.At.MotionAt + b * motion) : Zero;
    private static Vec3<T> Fraction(in BatchCell<T, TMemory> c, int b) => Moves(c, b) ? c.SV(c.At.MotionAt + b * motion + 3) : Zero;
    private static Quat<T> Turn(in BatchCell<T, TMemory> c, int b) => Moves(c, b) ? c.SQ(c.At.MotionAt + b * motion + 6) : new(T.Zero, T.Zero, T.Zero, T.One);
    /// <summary>a の中心から見た b の中心。</summary>
    private static Vec3<T> Between(in BatchCell<T, TMemory> c, int a, int b) => Center(c, b) - Center(c, a) + (Fraction(c, b) - Fraction(c, a));
    private static int Joint(in BatchCell<T, TMemory> c, int b) => c.FI(c.At.BodyWhole + b * bodyWhole + 1);
    private static int First(in BatchCell<T, TMemory> c, int b) => c.FI(c.At.BodyWhole + b * bodyWhole + 2);
    private static int Second(in BatchCell<T, TMemory> c, int b) => c.FI(c.At.BodyWhole + b * bodyWhole + 3);
    private static int Start(in BatchCell<T, TMemory> c, int b) => c.FI(c.At.BodyWhole + b * bodyWhole + 4);
    private static int End(in BatchCell<T, TMemory> c, int b) => c.FI(c.At.BodyWhole + b * bodyWhole + 5);
    private static bool Bounded(in BatchCell<T, TMemory> c, int b) => c.FI(c.At.BodyWhole + b * bodyWhole + 6) != 0;
    private static int JointAt(in BatchCell<T, TMemory> c, int b) => c.At.JointAt + b * BatchSize.Joint;
    private static int DriveAt(in BatchCell<T, TMemory> c, int b) => c.At.DriveAt + b * drive;
    private static int Speed(in BatchCell<T, TMemory> c, int b) => c.At.SpeedAt + b * 6;
    private static Vec3<T> Velocity(in BatchCell<T, TMemory> c, int b) => c.WV(Speed(c, b));
    private static Vec3<T> Angular(in BatchCell<T, TMemory> c, int b) => c.WV(Speed(c, b) + 3);

    private static Vec3<T> Symmetric(T xx, T yy, T zz, T xy, T yz, T zx, Vec3<T> v) => new(xx * v.X + xy * v.Y + zx * v.Z, xy * v.X + yy * v.Y + yz * v.Z, zx * v.X + yz * v.Y + zz * v.Z);
    private static Vec3<T> FixedTurn(in BatchCell<T, TMemory> c, int at, Vec3<T> v) => Symmetric(c.F(at), c.F(at + 1), c.F(at + 2), c.F(at + 3), c.F(at + 4), c.F(at + 5), v);
    private static Vec3<T> InverseTurn(in BatchCell<T, TMemory> c, int b, Vec3<T> v)
    {
        var at = c.At.TurnAt + b * 12;
        return Symmetric(c.W(at), c.W(at + 1), c.W(at + 2), c.W(at + 3), c.W(at + 4), c.W(at + 5), v);
    }

    /// <summary>物とともに回した対称な行列を to に置く。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Turned(in BatchCell<T, TMemory> c, int from, Quat<T> q, int to)
    {
        var back = q.Conjugate();
        var x = q.Rotate(FixedTurn(c, from, back.Rotate(Unit(0))));
        var y = q.Rotate(FixedTurn(c, from, back.Rotate(Unit(1))));
        var z = q.Rotate(FixedTurn(c, from, back.Rotate(Unit(2))));
        var half = N(0.5);
        c.W(to, x.X);
        c.W(to + 1, y.Y);
        c.W(to + 2, z.Z);
        c.W(to + 3, (x.Y + y.X) * half);
        c.W(to + 4, (y.Z + z.Y) * half);
        c.W(to + 5, (z.X + x.Z) * half);
    }

    /// <summary>今の向きでの慣性。</summary>
    private static void Orient(in BatchCell<T, TMemory> c)
    {
        for (var b = 0; b < c.At.Bodies; b++)
        {
            var q = Turn(c, b);
            Turned(c, c.At.BodyAt + b * body + 2, q, c.At.TurnAt + b * 12);
            Turned(c, c.At.BodyAt + b * body + 8, q, c.At.TurnAt + b * 12 + 6);
        }
    }

    /// <summary>運動量から、今の速度を求める。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void FindSpeeds(in BatchCell<T, TMemory> c)
    {
        for (var b = 0; b < c.At.Bodies; b++)
        {
            var at = c.At.MotionAt + b * motion;
            c.WV(Speed(c, b), c.SV(at + 10) * Lightness(c, b));
            c.WV(Speed(c, b) + 3, InverseTurn(c, b, c.SV(at + 13)));
        }
        c.WV(Speed(c, c.At.Bodies), Zero);
        c.WV(Speed(c, c.At.Bodies) + 3, Zero);
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static T Kinetic(in BatchCell<T, TMemory> c)
    {
        var sum = T.Zero;
        for (var b = 0; b < c.At.Bodies; b++)
        {
            var at = c.At.MotionAt + b * motion;
            sum += Vec3<T>.Dot(c.SV(at + 10), Velocity(c, b)) + Vec3<T>.Dot(c.SV(at + 13), Angular(c, b));
        }
        return sum * N(0.5);
    }

    private static void Push(in BatchCell<T, TMemory> c, int b, Vec3<T> impulse, Vec3<T> turn)
    {
        if (!Moves(c, b))
            return;
        var at = c.At.MotionAt + b * motion;
        c.SV(at + 10, c.SV(at + 10) + impulse);
        c.SV(at + 13, c.SV(at + 13) + turn);
    }

    private static void AddTo(in BatchCell<T, TMemory> c, int sum, T value) => c.S(c.At.SumAt + sum, c.S(c.At.SumAt + sum) + value);

    // ---- 関節 ----

    /// <summary>関節の条件の1成分を、子と親の側の行に直す。at は、2つ目の物の中心から見た点。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void SetRow(in BatchCell<T, TMemory> c, int b, int row, Vec3<T> at, Vec3<T> force, Vec3<T> torque)
    {
        var (first, second) = (First(c, b), Second(c, b));
        var turn = Vec3<T>.Cross(at, force) + torque;
        var back = (Vec3<T>.Cross(at + Between(c, first, second), force) + torque) * -T.One;
        var isSecond = second == b;
        int own = BatchTree<T, TReal, TMemory>.Child(c, b, row), other = BatchTree<T, TReal, TMemory>.Parent(c, b, row);
        c.WV(isSecond ? own : other, force);
        c.WV((isSecond ? own : other) + 3, turn);
        c.WV(isSecond ? other : own, force * -T.One);
        c.WV((isSecond ? other : own) + 3, back);
    }

    private static T RateOf(in BatchCell<T, TMemory> c, int b, int row, int speeds)
    {
        var root = c.FI(c.At.BodyWhole + b * bodyWhole);
        return BatchTree<T, TReal, TMemory>.Along(c, BatchTree<T, TReal, TMemory>.Child(c, b, row), speeds + b * 6) + (Moves(c, root) ? BatchTree<T, TReal, TMemory>.Along(c, BatchTree<T, TReal, TMemory>.Parent(c, b, row), speeds + root * 6) : T.Zero);
    }

    /// <summary>動ける向き。Ball では、傾きが増える向き。傾いていなければ Found が偽。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static (Vec3<T> Force, Vec3<T> Torque, bool Found) Way(in BatchCell<T, TMemory> c, int b)
    {
        var j = JointAt(c, b);
        var axis = Turn(c, First(c, b)).Rotate(c.FV(j + 6));
        if (Joint(c, b) == slide)
            return (axis, Zero, true);
        if (Joint(c, b) == hinge)
            return (Zero, axis, true);
        var tilt = Vec3<T>.Cross(axis, Turn(c, Second(c, b)).Rotate(c.FV(j + 15)));
        var length = Length(tilt);
        return length < N(1e-6) ? (Zero, Zero, false) : (Zero, tilt * (T.One / length), true);
    }

    /// <summary>今の速度での、動ける向きの速さ。</summary>
    private static T WayRate(in BatchCell<T, TMemory> c, int b)
    {
        var (force, torque, found) = Way(c, b);
        return found ? LeverRate(c, b, force, torque, c.At.SpeedAt) : T.Zero;
    }

    private static T LeverRate(in BatchCell<T, TMemory> c, int b, Vec3<T> force, Vec3<T> torque, int speeds)
    {
        var (first, second) = (First(c, b), Second(c, b));
        var at = Turn(c, second).Rotate(c.FV(JointAt(c, b) + 3));
        int p = speeds + first * 6, q = speeds + second * 6;
        return Vec3<T>.Dot(force, c.WV(q) - c.WV(p)) + Vec3<T>.Dot(Vec3<T>.Cross(at, force) + torque, c.WV(q + 3)) - Vec3<T>.Dot(Vec3<T>.Cross(at + Between(c, first, second), force) + torque, c.WV(p + 3));
    }

    private static T EndGap(in BatchCell<T, TMemory> c, int b) => T.Max(N(1e-5), N(32) * TReal.Epsilon) * (Joint(c, b) == slide ? c.F(JointAt(c, b) + 22) : T.One);

    /// <summary>モーターが目指す速さ。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static T Aim(in BatchCell<T, TMemory> c, int b)
    {
        var at = DriveAt(c, b);
        var kind = Motor(c, b);
        T value = c.S(at), settling = N(0.05);
        if (kind == Turning)
            return c.O(b, 1);
        if (kind == Placing)
            return T.Max(-c.O(b, 2), T.Min(c.O(b, 2), (c.O(b, 1) - value) / settling));
        if (kind == Swinging)
        {
            T middle = c.O(b, 1), reach = c.O(b, 2), rate = c.O(b, 3), fastest = c.O(b, 6);
            var phase = c.S(at + 1) - c.O(b, 4);
            var sin = TReal.Sin(phase);
            var still = c.O(b, 5) != T.Zero && sin <= T.Zero;
            var goal = still ? middle : middle + reach * sin;
            var speed = still ? T.Zero : reach * TReal.Cos(phase) * rate;
            return T.Max(-fastest, T.Min(fastest, speed + (goal - value) / settling));
        }
        return c.O(b, 1) >= T.Zero ? Large : -Large;
    }

    /// <summary>モーターの種類。</summary>
    private static int Motor(in BatchCell<T, TMemory> c, int b) => TReal.ToInt(c.O(b, 0));
    private static bool Weak(in BatchCell<T, TMemory> c, int b) => c.SI(c.At.WeakWhole + b) != 0;
    private static bool HasMotor(in BatchCell<T, TMemory> c, int b) => Joint(c, b) >= 0 && Joint(c, b) != ball && Motor(c, b) != NoMotor && c.O(b, 7) > T.Zero;

    /// <summary>関節の条件と一緒に直接解くモーターか。速さを決めるモーターで、強さに余裕があり、範囲の端にもブレーキにも邪魔されないもの。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static bool Firm(in BatchCell<T, TMemory> c, int b, T time)
    {
        if (!HasMotor(c, b) || Weak(c, b) || Motor(c, b) == Pushing || c.O(b, 8) > T.Zero)
            return false;
        if (!Bounded(c, b))
            return true;
        var value = c.S(DriveAt(c, b));
        var travel = N(2) * (T.Abs(WayRate(c, b)) + T.Abs(Aim(c, b))) * time + EndGap(c, b);
        return value - travel >= c.F(JointAt(c, b) + 19) && value + travel <= c.F(JointAt(c, b) + 20);
    }

    /// <summary>今の配置での関節の条件を並べて、分解する。</summary>
    /// <param name="time">0 なら、関節の条件だけ。正なら、その間に働く抵抗と、強さに余裕のあるモーターも加える。</param>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Link(in BatchCell<T, TMemory> c, T time)
    {
        for (var b = 0; b < c.At.Bodies; b++)
        {
            var kind = Joint(c, b);
            var whole = BatchTree<T, TReal, TMemory>.Whole(c, b);
            var (rows, hard, motor) = (0, 0, -1);
            if (kind >= 0)
            {
                var j = JointAt(c, b);
                var (turnA, turnB) = (Turn(c, First(c, b)), Turn(c, Second(c, b)));
                var at = turnB.Rotate(c.FV(j + 3));
                var reach = c.F(j + 22);
                if (kind == slide)
                {
                    SetRow(c, b, 0, at, turnA.Rotate(c.FV(j + 9)), Zero);
                    SetRow(c, b, 1, at, turnA.Rotate(c.FV(j + 12)), Zero);
                    for (var i = 0; i < 3; i++)
                        SetRow(c, b, 2 + i, at, Zero, turnA.Rotate(Unit(i)) * reach);
                    hard = 5;
                }
                else
                {
                    for (var i = 0; i < 3; i++)
                        SetRow(c, b, i, at, Unit(i), Zero);
                    hard = 3;
                    if (kind == hinge)
                    {
                        var along = turnB.Rotate(c.FV(j + 6));
                        SetRow(c, b, 3, at, Zero, Vec3<T>.Cross(along, turnA.Rotate(c.FV(j + 9))) * reach);
                        SetRow(c, b, 4, at, Zero, Vec3<T>.Cross(along, turnA.Rotate(c.FV(j + 12))) * reach);
                        hard = 5;
                    }
                }
                rows = hard;
                for (var i = 0; i < hard; i++)
                    c.W(BatchTree<T, TReal, TMemory>.Give(c, b, i), T.Zero);
                if (time > T.Zero)
                {
                    var damping = c.F(j + 21);
                    var (force, torque, _) = Way(c, b);
                    if (damping > T.Zero)
                    {
                        for (var i = 0; i < (kind == ball ? 3 : 1); i++)
                        {
                            SetRow(c, b, rows, at, kind == ball ? Zero : force, kind == ball ? Unit(i) : torque);
                            c.W(BatchTree<T, TReal, TMemory>.Give(c, b, rows), N(2) / (damping * time));
                            rows++;
                        }
                    }
                    if (Firm(c, b, time))
                    {
                        motor = rows;
                        SetRow(c, b, rows, at, force, torque);
                        c.W(BatchTree<T, TReal, TMemory>.Give(c, b, rows), T.Zero);
                        rows++;
                    }
                }
            }
            c.WI(whole, rows);
            c.WI(whole + 1, hard);
            c.WI(whole + 2, motor);
        }
        BatchTree<T, TReal, TMemory>.Factor(c, 0, c.At.Bodies);
    }

    /// <summary>関節の条件からのずれ [m] を、行の場所 to に置く。moved なら、MoveAt の動きの後のずれ。最も大きいずれと、関節の大きさの比を返す。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static T Misses(in BatchCell<T, TMemory> c, int b, bool moved, out T m0, out T m1, out T m2, out T m3, out T m4)
    {
        var j = JointAt(c, b);
        var (first, second) = (First(c, b), Second(c, b));
        var (turnA, turnB) = (moved ? MovedTurn(c, first) : Turn(c, first), moved ? MovedTurn(c, second) : Turn(c, second));
        var apart = Between(c, first, second);
        if (moved)
            apart += MovedShift(c, second) - MovedShift(c, first);
        apart = apart + turnB.Rotate(c.FV(j + 3)) - turnA.Rotate(c.FV(j));
        var reach = c.F(j + 22);
        (m0, m1, m2, m3, m4) = (apart.X, apart.Y, apart.Z, T.Zero, T.Zero);
        if (Joint(c, b) == slide)
        {
            var q = turnA.Conjugate() * turnB;
            var twice = q.W < T.Zero ? N(-2) * reach : N(2) * reach;
            (m0, m1, m2, m3, m4) = (Vec3<T>.Dot(apart, turnA.Rotate(c.FV(j + 9))), Vec3<T>.Dot(apart, turnA.Rotate(c.FV(j + 12))), twice * q.X, twice * q.Y, twice * q.Z);
        }
        else if (Joint(c, b) == hinge)
        {
            var along = turnB.Rotate(c.FV(j + 6));
            (m3, m4) = (reach * Vec3<T>.Dot(along, turnA.Rotate(c.FV(j + 9))), reach * Vec3<T>.Dot(along, turnA.Rotate(c.FV(j + 12))));
        }
        return T.Max(T.Max(T.Max(T.Abs(m0), T.Abs(m1)), T.Abs(m2)), T.Max(T.Abs(m3), T.Abs(m4))) / reach;
    }

    /// <summary>関節の今の角度か距離。何回も回った時は、回った数だけ増える。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Follow(in BatchCell<T, TMemory> c)
    {
        for (var b = 0; b < c.At.Bodies; b++)
        {
            if (Joint(c, b) < 0)
                continue;
            var j = JointAt(c, b);
            var (turnA, turnB) = (Turn(c, First(c, b)), Turn(c, Second(c, b)));
            var axis = c.FV(j + 6);
            T value;
            if (Joint(c, b) == slide)
                value = c.F(j + 18) + Vec3<T>.Dot(Between(c, First(c, b), Second(c, b)) + turnB.Rotate(c.FV(j + 3)) - turnA.Rotate(c.FV(j)), turnA.Rotate(axis));
            else if (Joint(c, b) == ball)
            {
                var (from, to) = (turnA.Rotate(axis), turnB.Rotate(c.FV(j + 15)));
                value = TReal.Atan2(Length(Vec3<T>.Cross(from, to)), Vec3<T>.Dot(from, to));
            }
            else
            {
                var q = turnA.Conjugate() * turnB;
                value = c.F(j + 18) + N(2) * TReal.Atan2(q.X * axis.X + q.Y * axis.Y + q.Z * axis.Z, q.W);
                // 前の値に最も近い回転の数を選ぶ。
                value += N(2 * Math.PI) * Round((c.S(DriveAt(c, b)) - value) / N(2 * Math.PI));
            }
            c.S(DriveAt(c, b), value);
        }
    }

    private static T Round(T v) => TReal.From(TReal.ToInt(v < T.Zero ? v - N(0.5) : v + N(0.5)));

    /// <summary>1つの組の連立方程式を、すべての組について解く。LoadAt の力積を、同じ場所の動きに変える。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void SolveAll(in BatchCell<T, TMemory> c, bool aimed)
    {
        var b = 0;
        while (b < c.At.Bodies)
        {
            var end = End(c, b);
            BatchTree<T, TReal, TMemory>.Solve(c, b, end, c.At.LoadAt + b * 6, aimed);
            b = end;
        }
    }

    /// <summary>今の運動量を LoadAt に置く。</summary>
    private static void LoadMomentum(in BatchCell<T, TMemory> c)
    {
        for (var b = 0; b < c.At.Bodies; b++)
        {
            var at = c.At.MotionAt + b * motion;
            c.WV(c.At.LoadAt + b * 6, c.SV(at + 10));
            c.WV(c.At.LoadAt + b * 6 + 3, c.SV(at + 13));
        }
    }

    /// <summary>求めた関節の力積のうち、count 行までを、share 倍して運動量に加える。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void PushBonds(in BatchCell<T, TMemory> c, bool all, T share)
    {
        for (var b = 0; b < c.At.Bodies; b++)
        {
            var rows = c.WI(BatchTree<T, TReal, TMemory>.Whole(c, b) + (all ? 0 : 1));
            var root = c.FI(c.At.BodyWhole + b * bodyWhole);
            for (var i = 0; i < rows; i++)
            {
                var push = c.W(BatchTree<T, TReal, TMemory>.Bond(c, b, i)) * share;
                int own = BatchTree<T, TReal, TMemory>.Child(c, b, i), other = BatchTree<T, TReal, TMemory>.Parent(c, b, i);
                Push(c, b, c.WV(own) * push, c.WV(own + 3) * push);
                Push(c, root, c.WV(other) * push, c.WV(other + 3) * push);
            }
        }
    }

    /// <summary>今の配置で、関節が許さない速度を無くす。Link(0) の後に使う。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void CloseSpeeds(in BatchCell<T, TMemory> c)
    {
        for (var b = 0; b < c.At.Bodies; b++)
            for (var i = 0; i < c.WI(BatchTree<T, TReal, TMemory>.Whole(c, b)); i++)
                c.W(BatchTree<T, TReal, TMemory>.Target(c, b, i), T.Zero);
        LoadMomentum(c);
        SolveAll(c, true);
        PushBonds(c, true, T.One);
        FindSpeeds(c);
    }

    // ---- 力積の行 ----

    private static int Row(in BatchCell<T, TMemory> c, int row) => c.At.RowAt + row * (12 + c.At.Span * 6);

    /// <summary>物 a と b に加わる力積1つの行と、それによる動きを求める。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void SetPush(in BatchCell<T, TMemory> c, int row, int a, Vec3<T> forceA, Vec3<T> turnA, int b, Vec3<T> forceB, Vec3<T> turnB)
    {
        var at = Row(c, row);
        c.WI(c.At.RowWhole + row * 2, a);
        c.WI(c.At.RowWhole + row * 2 + 1, b);
        c.WV(at, forceA);
        c.WV(at + 3, turnA);
        c.WV(at + 6, forceB);
        c.WV(at + 9, turnB);
        var to = at + 12;
        var together = Moves(c, a) && Moves(c, b) && Start(c, a) == Start(c, b);
        if (Moves(c, a))
            to = Reply(c, a, at, together ? b : -1, at + 6, to);
        if (Moves(c, b) && !together)
            Reply(c, b, at + 6, -1, 0, to);
    }

    /// <summary>物 a（と、同じ組の b）に力積を加えた時の、組の全体の動きを to に置く。続きの場所を返す。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static int Reply(in BatchCell<T, TMemory> c, int a, int push, int b, int second, int to)
    {
        var (start, end) = (Start(c, a), End(c, a));
        for (var i = 0; i < (end - start) * 6; i++)
            c.W(to + i, T.Zero);
        for (var i = 0; i < 6; i++)
            c.W(to + (a - start) * 6 + i, c.W(push + i));
        if (b >= 0)
            for (var i = 0; i < 6; i++)
                c.W(to + (b - start) * 6 + i, c.W(to + (b - start) * 6 + i) + c.W(second + i));
        BatchTree<T, TReal, TMemory>.Reply(c, start, end, to, a, b >= 0 ? b : a, c.At.FlagWhole + c.At.Bodies + 1);
        return to + (end - start) * 6;
    }

    /// <summary>行の向きの、speeds での速さ。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static T Rate(in BatchCell<T, TMemory> c, int row, int speeds)
    {
        int at = Row(c, row), a = c.WI(c.At.RowWhole + row * 2), b = c.WI(c.At.RowWhole + row * 2 + 1);
        var sum = T.Zero;
        if (Moves(c, a))
            sum += BatchTree<T, TReal, TMemory>.Along(c, at, speeds + a * 6);
        if (Moves(c, b))
            sum += BatchTree<T, TReal, TMemory>.Along(c, at + 6, speeds + b * 6);
        return sum;
    }

    /// <summary>行 from の力積1つで変わる、行 row の速さ。from と row は、同じ2つの物に加わる。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static T Softness(in BatchCell<T, TMemory> c, int row, int from)
    {
        int at = Row(c, row), reply = Row(c, from) + 12, a = c.WI(c.At.RowWhole + row * 2), b = c.WI(c.At.RowWhole + row * 2 + 1);
        var sum = T.Zero;
        if (Moves(c, a))
            sum += BatchTree<T, TReal, TMemory>.Along(c, at, reply + (a - Start(c, a)) * 6);
        if (Moves(c, b))
        {
            var skip = Moves(c, a) && Start(c, a) != Start(c, b) ? End(c, a) - Start(c, a) : 0;
            sum += BatchTree<T, TReal, TMemory>.Along(c, at + 6, reply + (skip + b - Start(c, b)) * 6);
        }
        return sum;
    }

    /// <summary>力積を加え、速さを使う物の speeds を変える。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Kick(in BatchCell<T, TMemory> c, int row, T push, int speeds)
    {
        if (push == T.Zero)
            return;
        int reply = Row(c, row) + 12, a = c.WI(c.At.RowWhole + row * 2), b = c.WI(c.At.RowWhole + row * 2 + 1);
        for (var side = 0; side < 2; side++)
        {
            var g = side == 0 ? a : b;
            if (Moves(c, g) && (side == 0 || !Moves(c, a) || Start(c, a) != Start(c, b)))
            {
                for (var m = Start(c, g); m < End(c, g); m++, reply += 6)
                    if (c.WI(c.At.FlagWhole + m) != 0)
                        for (var i = 0; i < 6; i++)
                            c.W(speeds + m * 6 + i, c.W(speeds + m * 6 + i) + c.W(reply + i) * push);
            }
        }
    }

    /// <summary>行の力積を、運動量に加える。</summary>
    private static void PushRow(in BatchCell<T, TMemory> c, int row, T push)
    {
        var at = Row(c, row);
        Push(c, c.WI(c.At.RowWhole + row * 2), c.WV(at) * push, c.WV(at + 3) * push);
        Push(c, c.WI(c.At.RowWhole + row * 2 + 1), c.WV(at + 6) * push, c.WV(at + 9) * push);
    }

    private static void ClearWatch(in BatchCell<T, TMemory> c)
    {
        for (var i = 0; i < 2 * (c.At.Bodies + 1); i++)
            c.WI(c.At.FlagWhole + i, 0);
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Watch(in BatchCell<T, TMemory> c, int b)
    {
        c.WI(c.At.FlagWhole + b, 1);
        // 根からそこまでの物の動きも、求める途中で要る。
        var need = c.At.FlagWhole + c.At.Bodies + 1;
        while (Moves(c, b) && c.WI(need + b) == 0)
        {
            c.WI(need + b, 1);
            b = Joint(c, b) < 0 ? c.At.Bodies : c.FI(c.At.BodyWhole + b * bodyWhole);
        }
    }

    // ---- 触れる点 ----

    private static int Contact(in BatchCell<T, TMemory> c, int i) => c.At.ContactAt + i * BatchSize.Contact;
    private static int ContactWhole(in BatchCell<T, TMemory> c, int i) => c.At.ContactWhole + i * BatchSize.ContactWhole;
    private static int PartAt(in BatchCell<T, TMemory> c, int p) => c.At.PartAt + p * BatchSize.Part;
    private static int BodyOf(in BatchCell<T, TMemory> c, int p) => c.FI(c.At.PartWhole + p * BatchSize.PartWhole + 1);

    /// <summary>物体 p を、物 a の中心から見た置き方で表す。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static Obstacle<T> Placed(in BatchCell<T, TMemory> c, int p, int a)
    {
        var (at, b) = (PartAt(c, p), BodyOf(c, p));
        var turn = Turn(c, b);
        var q = turn * c.FQ(at + 3);
        var (x, y, z) = (q.Rotate(Unit(0)), q.Rotate(Unit(1)), q.Rotate(Unit(2)));
        return new()
        {
            Kind = c.FI(c.At.PartWhole + p * BatchSize.PartWhole), Size = c.FV(at + 7), Center = Between(c, a, b) + turn.Rotate(c.FV(at)),
            Axes = new() { M00 = x.X, M10 = x.Y, M20 = x.Z, M01 = y.X, M11 = y.Y, M21 = y.Z, M02 = z.X, M12 = z.Y, M22 = z.Z },
        };
    }

    /// <summary>2つの物体の、すき間の下限、近づく速さの上限、薄い方の厚さの半分。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static (T Apart, T Speed, T Scale) Near(in BatchCell<T, TMemory> c, int a, int b, int p, int q, T extra)
    {
        int at = PartAt(c, p), bt = PartAt(c, q);
        var arm = Turn(c, a).Rotate(c.FV(at));
        var other = Turn(c, b).Rotate(c.FV(bt));
        T ra = c.F(at + 11), rb = c.F(bt + 11);
        var way = Between(c, a, b) + other - arm;
        var speed = Length(Velocity(c, b) + Vec3<T>.Cross(Angular(c, b), other) - Velocity(c, a) - Vec3<T>.Cross(Angular(c, a), arm))
            + Length(Angular(c, a)) * ra + Length(Angular(c, b)) * rb + extra;
        var apart = Length(way) - ra - rb;
        // 床のような大きな物は、囲む球では大きすぎる。小さい方の球の中心から、大きい方の表面までの距離でも調べる。
        if (apart < T.Zero)
            apart = T.Max(apart, ra < rb ? ObstacleDistance<T, TReal>.Look(Placed(c, q, a), arm, c.Fixed).Distance - ra : ObstacleDistance<T, TReal>.Look(Placed(c, p, a), arm + way, c.Fixed).Distance - rb);
        return (apart, speed, T.Min(c.F(at + 10), c.F(bt + 10)));
    }

    /// <summary>物どうしを囲む球の、すき間と、近づく速さの上限。空間に固定した物では、すき間を 0 とする。</summary>
    private static (T Apart, T Speed) NearBodies(in BatchCell<T, TMemory> c, int a, int b, T extra)
    {
        if (!Moves(c, a) || !Moves(c, b))
            return (T.Zero, T.One);
        T ra = c.F(c.At.BodyAt + a * body + 14), rb = c.F(c.At.BodyAt + b * body + 14);
        return (Length(Between(c, a, b)) - ra - rb, Length(Velocity(c, b) - Velocity(c, a)) + Length(Angular(c, a)) * ra + Length(Angular(c, b)) * rb + extra);
    }

    /// <summary>次の時間刻み。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static T NextStep(in BatchCell<T, TMemory> c, T pull, T limit)
    {
        var step = limit;
        for (var b = 0; b < c.At.Bodies; b++)
        {
            var linked = End(c, b) - Start(c, b) > 1 || Joint(c, b) >= 0;
            var turn = Length(Angular(c, b));
            if (turn > T.Zero)
                step = T.Min(step, N(linked ? 0.03 : 0.1) / turn);
            // 関節のまわりの揺れ。
            if (linked && pull > T.Zero)
                step = T.Min(step, N(0.02) * TReal.Sqrt(c.F(c.At.BodyAt + b * body + 15) / pull));
        }
        for (var k = 0; k < c.At.Pairs; k++)
        {
            var at = c.At.PairWhole + k * BatchSize.PairWhole;
            int a = c.FI(at), b = c.FI(at + 1);
            var (far, fast) = NearBodies(c, a, b, pull * step);
            if (far > T.Zero && far * N(0.5) >= fast * step)
                continue;
            for (var p = c.FI(at + 2); p < c.FI(at + 3); p++)
                for (var q = c.FI(at + 4); q < c.FI(at + 5); q++)
                {
                    var (apart, speed, scale) = Near(c, a, b, p, q, pull * step);
                    if (speed > T.Zero)
                        step = T.Min(step, T.Max(apart * N(0.5), N(0.25) * scale) / speed);
                    if (pull > T.Zero && apart < N(0.25) * scale)
                        step = T.Min(step, N(0.02) * TReal.Sqrt(scale / pull));
                }
        }
        // 残りをちょうど割り切る長さにし、最後に極端に短いステップを残さない。
        var share = limit / step - T.Max(N(1e-9), N(16) * TReal.Epsilon);
        var count = TReal.ToInt(share);
        if (TReal.From(count) < share)
            count++;
        return limit / TReal.From(count < 1 ? 1 : count);
    }

    /// <summary>step の間に触れるかもしれない点を集め、数を返す。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static int FindContacts(in BatchCell<T, TMemory> c, T pull, T step)
    {
        var (count, manifold) = (0, 0);
        for (var k = 0; k < c.At.Pairs; k++)
        {
            var pair = c.At.PairWhole + k * BatchSize.PairWhole;
            int a = c.FI(pair), b = c.FI(pair + 1);
            var (far, fast) = NearBodies(c, a, b, pull * step);
            if (far > fast * step + Touch * c.F(c.At.BodyAt + (Moves(c, a) ? a : b) * body + 14))
                continue;
            for (var p = c.FI(pair + 2); p < c.FI(pair + 3); p++)
                for (var q = c.FI(pair + 4); q < c.FI(pair + 5); q++)
                {
                    var (apart, speed, scale) = Near(c, a, b, p, q, pull * step);
                    var margin = speed * step + Touch * scale;
                    if (apart > margin)
                        continue;
                    var (one, two) = (Placed(c, p, a), Placed(c, q, a));
                    var points = BatchContacts<T, TReal, TMemory>.Find(c, one, two, margin, scale);
                    var flat = one.Kind != (int)SolidKind.Torus && two.Kind != (int)SolidKind.Torus;
                    for (var i = 0; i < points; i++)
                    {
                        if (count >= c.At.Contacts)
                        {
                            Fail(c, BatchFailure.TooManyContacts);
                            return count;
                        }
                        var from = c.At.PointAt + c.WI(c.At.PointWhole + i) * BatchSize.Point;
                        var (to, whole) = (Contact(c, count), ContactWhole(c, count));
                        for (var f = 0; f < 8; f++)
                            c.W(to + f, c.W(from + f));
                        // これより遅い接触は、衝突として扱わない。
                        c.W(to + 8, T.Max(T.Max(N(1e-9), N(16) * TReal.Epsilon) * speed, N(0.04) * TReal.Sqrt(scale * pull)));
                        c.W(to + 9, scale);
                        c.W(to + 12, TReal.Sqrt(c.F(PartAt(c, p) + 13) * c.F(PartAt(c, q) + 13)));
                        c.WI(whole, p);
                        c.WI(whole + 1, q);
                        c.WI(whole + 2, manifold);
                        c.WI(whole + 3, flat ? 1 : 0);
                        c.WI(whole + 4, 0);
                        count++;
                    }
                    if (points > 0)
                        manifold++;
                }
        }
        if (count > c.SI(c.At.CountWhole + MostContacts))
            c.SI(c.At.CountWhole + MostContacts, count);
        return count;
    }

    private static void Fail(in BatchCell<T, TMemory> c, BatchFailure failure) => c.SI(c.At.CountWhole + Failure, c.SI(c.At.CountWhole + Failure) | (int)failure);

    /// <summary>触れる点が離れる速さ。speeds での値。</summary>
    private static T Parting(in BatchCell<T, TMemory> c, int contact, int speeds)
    {
        var (at, whole) = (Contact(c, contact), ContactWhole(c, contact));
        int a = BodyOf(c, c.WI(whole)), b = BodyOf(c, c.WI(whole + 1));
        var arm = c.WV(at);
        int va = speeds + a * 6, vb = speeds + b * 6;
        return Vec3<T>.Dot(c.WV(vb) + Vec3<T>.Cross(c.WV(vb + 3), arm - Between(c, a, b)) - c.WV(va) - Vec3<T>.Cross(c.WV(va + 3), arm), c.WV(at + 3));
    }

    /// <summary>点 arm（a の中心から測る）で a と b が向き合う、法線と2つの接線の行を作る。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void SetPoint(in BatchCell<T, TMemory> c, int row, int a, int b, Vec3<T> arm, Vec3<T> normal)
    {
        var (u, v) = BatchContacts<T, TReal, TMemory>.Plane(normal);
        var other = arm - Between(c, a, b);
        for (var i = 0; i < 3; i++)
        {
            var way = i == 0 ? normal : i == 1 ? u : v;
            SetPush(c, row + i, a, way * -T.One, Vec3<T>.Cross(arm, way) * -T.One, b, way, Vec3<T>.Cross(other, way));
        }
    }

    /// <summary>触れているとみなす、位置のずれ。物の大きさに対する割合。</summary>
    private static T Slack => N(0.1) * Touch;
    /// <summary>支える力の配分を決める時の、触れた点の柔らかさ。触れた点での動きやすさに対する割合。</summary>
    private static T Yield => N(0.1);
    /// <summary>この値より動きにくい向きには、力積を加えない。</summary>
    private static T Least => T.Max(N(1e-6), N(64) * TReal.Epsilon);

    // ---- 1ステップ ----

    [MethodImpl(MethodImplOptions.NoInlining)]
    public static void Take(in BatchCell<T, TMemory> c, Vec3<T> gravity, T time)
    {
        if (c.SI(c.At.CountWhole + Failure) != 0)
            return;
        var pull = Length(gravity);
        var remaining = time;
        var impacts = 0;
        Orient(c);
        FindSpeeds(c);
        // 前のステップの終わりから向きは変わっていないが、途中の値は世界の間で使い回さないので作り直す。
        Link(c, T.Zero);
        while (remaining > time * N(1e-6) && c.SI(c.At.CountWhole + Failure) == 0)
        {
            var step = NextStep(c, pull, remaining);
            var count = FindContacts(c, pull, step);
            // 速く近づく点は、触れる時刻まで進めてから衝突として解く。遅い点は、食い込まないように支える。
            var (hit, held) = (false, 0);
            for (var i = 0; i < count; i++)
            {
                var at = Contact(c, i);
                var closing = -Parting(c, i, c.At.SpeedAt);
                var gap = c.W(at + 6);
                if (impacts >= maxImpacts || closing <= c.W(at + 8))
                {
                    c.WI(ContactWhole(c, i) + 4, 1);
                    held++;
                }
                else if (gap <= Touch * c.W(at + 9))
                    hit = true;
                else
                    step = T.Min(step, gap / closing);
            }
            // 関節が範囲の端に着く時刻まで進めてから、止める。
            var ends = 0;
            if (impacts < maxImpacts)
                for (var b = 0; b < c.At.Bodies; b++)
                    for (var side = 0; side < 2; side++)
                    {
                        if (!HasEnd(c, b, side))
                            continue;
                        var closing = (side == 0 ? -T.One : T.One) * WayRate(c, b);
                        if (closing <= T.Max(N(1e-9), N(64) * TReal.Epsilon))
                            continue;
                        var gap = Left(c, b, side);
                        if (gap <= EndGap(c, b))
                            ends++;
                        else
                            step = T.Min(step, gap / closing);
                    }
            if (hit)
            {
                Bounce(c, count);
                impacts++;
            }
            else if (ends > 0)
            {
                StopAtEnds(c);
                impacts++;
            }
            else
            {
                Advance(c, gravity, step, count);
                remaining -= step;
                impacts = 0;
                c.S(c.At.SumAt + LastStep, step);
            }
        }
        // 小さい刻みを足す時に失う端数を、別に持つ。
        T begun = c.S(c.At.SumAt + Time), added = time + c.S(c.At.SumAt + TimeRest), now = begun + added;
        c.S(c.At.SumAt + Time, now);
        c.S(c.At.SumAt + TimeRest, added - (now - begun));
        c.SI(c.At.CountWhole + Steps, c.SI(c.At.CountWhole + Steps) + 1);
        var energy = Kinetic(c);
        if (!(energy < Large))
            Fail(c, BatchFailure.NotFinite);
    }

    private static bool HasEnd(in BatchCell<T, TMemory> c, int b, int side) => Joint(c, b) >= 0 && Bounded(c, b) && (side == 1 || Joint(c, b) != ball) && Way(c, b).Found;

    /// <summary>範囲の端までの残り。</summary>
    private static T Left(in BatchCell<T, TMemory> c, int b, int side) => side == 0 ? c.S(DriveAt(c, b)) - c.F(JointAt(c, b) + 19) : c.F(JointAt(c, b) + 20) - c.S(DriveAt(c, b));

    private static int Driven(in BatchCell<T, TMemory> c, int d) => c.At.DrivenAt + d * BatchSize.Driven;
    private static int DrivenWhole(in BatchCell<T, TMemory> c, int d) => c.At.DrivenWhole + d * BatchSize.DrivenWhole;

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static int AddDrive(in BatchCell<T, TMemory> c, int count, int kind, int b, int slot, T aim, T most)
    {
        c.WI(DrivenWhole(c, count), kind);
        c.WI(DrivenWhole(c, count) + 1, b);
        c.WI(DrivenWhole(c, count) + 2, slot);
        c.W(Driven(c, count) + 2, aim);
        c.W(Driven(c, count) + 3, most);
        Watch(c, First(c, b));
        Watch(c, Second(c, b));
        return count + 1;
    }

    /// <summary>関節の動ける向きの行。範囲の上の端では、逆の向きにする。</summary>
    private static void SetDrive(in BatchCell<T, TMemory> c, int row, int b, bool reversed)
    {
        var (force, torque, _) = Way(c, b);
        if (reversed)
            (force, torque) = (force * -T.One, torque * -T.One);
        var (first, second) = (First(c, b), Second(c, b));
        var at = Turn(c, second).Rotate(c.FV(JointAt(c, b) + 3));
        SetPush(c, row, first, force * -T.One, (Vec3<T>.Cross(at + Between(c, first, second), force) + torque) * -T.One, second, force, Vec3<T>.Cross(at, force) + torque);
    }

    /// <summary>関節が無いとした時の、行の力積1つで変わる速さ。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static T FreeSoftness(in BatchCell<T, TMemory> c, int row)
    {
        int at = Row(c, row), a = c.WI(c.At.RowWhole + row * 2), b = c.WI(c.At.RowWhole + row * 2 + 1);
        var sum = T.Zero;
        for (var side = 0; side < 2; side++)
        {
            var g = side == 0 ? a : b;
            if (Moves(c, g))
                sum += Vec3<T>.Dot(c.WV(at + side * 6), c.WV(at + side * 6)) * Lightness(c, g) + Vec3<T>.Dot(c.WV(at + side * 6 + 3), InverseTurn(c, g, c.WV(at + side * 6 + 3)));
        }
        return sum;
    }

    /// <summary>
    /// 半分の力積 → 移動 → 半分の力積。一様な重力の放物線は厳密に解ける。支える力積と摩擦は、ステップの後の速度が条件を満たすように決める。
    /// </summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Advance(in BatchCell<T, TMemory> c, Vec3<T> gravity, T time, int found)
    {
        var n = c.At.Bodies;
        for (var i = 0; i < (n + 1) * 6; i++)
            c.W(c.At.FirstSpeedAt + i, c.W(c.At.SpeedAt + i));
        for (var b = 0; b < n; b++)
        {
            var at = c.At.MotionAt + b * motion;
            var start = c.At.StartAt + b * 6;
            c.WV(start, c.SV(at + 10));
            c.WV(start + 3, c.SV(at + 13));
            Push(c, b, gravity * (c.F(c.At.BodyAt + b * body + 1) * time), Zero);
            c.WV(c.At.PushedAt + b * 6, c.SV(at + 10));
            c.WV(c.At.PushedAt + b * 6 + 3, c.SV(at + 13));
            c.WI(c.At.FlagWhole + 2 * (n + 1) + b * 2, 0);
            c.WI(c.At.FlagWhole + 2 * (n + 1) + b * 2 + 1, 0);
        }
        // 支える点だけを前に詰める。
        var count = 0;
        for (var i = 0; i < found; i++)
        {
            if (c.WI(ContactWhole(c, i) + 4) == 0)
                continue;
            if (i != count)
            {
                for (var f = 0; f < BatchSize.Contact; f++)
                    c.W(Contact(c, count) + f, c.W(Contact(c, i) + f));
                for (var f = 0; f < BatchSize.ContactWhole; f++)
                    c.WI(ContactWhole(c, count) + f, c.WI(ContactWhole(c, i) + f));
            }
            count++;
        }
        var drives = 0;
        // 強さの足りないモーターと、通り過ぎる範囲の端は、増えるだけなので、必ず終わる。
        for (var again = true; again;)
        {
            again = false;
            Restore(c);
            FindSpeeds(c);
            Link(c, time);
            drives = ListDrives(c, time, count);
            MakeSupports(c, time, count);
            for (var i = 0; i < count; i++)
                // 触れた2つの間のモーターがすべて動きを決めていると、押し合っても離れられない。力の上限のある反復に回す。
                if (c.W(Contact(c, i) + 13) == T.Zero && Loosen(c, BodyOf(c, c.WI(ContactWhole(c, i))), BodyOf(c, c.WI(ContactWhole(c, i) + 1))))
                    again = true;
            if (again)
                continue;
            MakeDrives(c, time, count, drives);
            if (Pairs(c, count * 3 + drives))
                MakePairs(c, count * 3 + drives);
            Settle(c, time, count, drives);
            again = Overrun(c, time, count, drives);
        }
        Finish(c, time, count, drives);
    }

    /// <summary>重力だけを加えた運動量に戻す。</summary>
    private static void Restore(in BatchCell<T, TMemory> c)
    {
        for (var b = 0; b < c.At.Bodies; b++)
        {
            c.SV(c.At.MotionAt + b * motion + 10, c.WV(c.At.PushedAt + b * 6));
            c.SV(c.At.MotionAt + b * motion + 13, c.WV(c.At.PushedAt + b * 6 + 3));
        }
    }

    private static void Weaken(in BatchCell<T, TMemory> c, int b) => c.SI(c.At.WeakWhole + b, 1);

    /// <summary>関節をたどって a から b へ行く道の、直接解いているモーターを、反復に回す。1つでも回したら真。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static bool Loosen(in BatchCell<T, TMemory> c, int a, int b)
    {
        if (!Moves(c, a) || !Moves(c, b) || Start(c, a) != Start(c, b))
            return false;
        var loosened = false;
        while (a != b)
        {
            // 番号は、根に近いほど小さい。大きい方を、根へ1つ戻す。
            var far = a > b ? a : b;
            if (c.WI(BatchTree<T, TReal, TMemory>.Whole(c, far) + 2) >= 0)
            {
                Weaken(c, far);
                loosened = true;
            }
            var root = c.FI(c.At.BodyWhole + far * bodyWhole);
            if (a > b)
                a = root;
            else
                b = root;
        }
        return loosened;
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static int ListDrives(in BatchCell<T, TMemory> c, T time, int count)
    {
        ClearWatch(c);
        for (var i = 0; i < count; i++)
        {
            Watch(c, BodyOf(c, c.WI(ContactWhole(c, i))));
            Watch(c, BodyOf(c, c.WI(ContactWhole(c, i) + 1)));
        }
        var drives = 0;
        for (var b = 0; b < c.At.Bodies; b++)
        {
            if (Joint(c, b) < 0)
                continue;
            var firm = c.WI(BatchTree<T, TReal, TMemory>.Whole(c, b) + 2) >= 0;
            if (HasMotor(c, b) && !firm)
                drives = AddDrive(c, drives, motorDrive, b, 0, Aim(c, b), c.O(b, 7) * time);
            if (Joint(c, b) == hinge && c.O(b, 8) > T.Zero)
                drives = AddDrive(c, drives, brakeDrive, b, 3, T.Zero, c.O(b, 8) * time);
            for (var side = 0; side < 2; side++)
            {
                if (!HasEnd(c, b, side))
                    continue;
                // この残りより近い端だけを、初めから条件に入れる。
                var gap = Left(c, b, side);
                if (c.WI(c.At.FlagWhole + 2 * (c.At.Bodies + 1) + b * 2 + side) != 0 || gap <= N(3) * T.Abs(WayRate(c, b)) * time + N(10) * EndGap(c, b))
                    drives = AddDrive(c, drives, endDrive, b, 1 + side, gap, T.Zero);
            }
        }
        return drives;
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void MakeSupports(in BatchCell<T, TMemory> c, T time, int count)
    {
        for (var i = 0; i < count; i++)
        {
            var (at, whole) = (Contact(c, i), ContactWhole(c, i));
            int p = c.WI(whole), q = c.WI(whole + 1), a = BodyOf(c, p), b = BodyOf(c, q);
            var (arm, normal, scale) = (c.WV(at), c.WV(at + 3), c.W(at + 9));
            SetPoint(c, i * 3, a, b, arm, normal);
            var closing = -Rate(c, i * 3, c.At.FirstSpeedAt);
            T uu = Softness(c, i * 3 + 1, i * 3 + 1), vv = Softness(c, i * 3 + 2, i * 3 + 2), uv = Softness(c, i * 3 + 1, i * 3 + 2), nn = Softness(c, i * 3, i * 3);
            var half = N(0.5);
            var most = (uu + vv) * half + TReal.Sqrt((uu - vv) * (uu - vv) * half * half + uv * uv);
            // 関節とモーターに止められて動けない向きには、力積を加えない。
            var least = Least * (Lightness(c, a) + Lightness(c, b));
            // 1ステップの後に許す、近づく速さ。計算の誤差で生じた隙間を本物とみなすと、4輪の車などで、重さが一部の点だけにかかってしまう。
            var gap = T.Max(T.Zero, c.W(at + 6) - (Shares(c, i) ? Slack * scale : T.Zero));
            c.W(at + 10, T.Max(T.Zero, N(2) * gap / time - closing));
            c.W(at + 11, T.Max(T.Zero, -c.W(at + 6) - Slack * scale));
            c.W(at + 13, nn > least ? T.One / nn : T.Zero);
            c.W(at + 14, most > least ? T.One / most : T.Zero);
            // 前のステップの力積から始めると、積み重なった物体でもすぐに収束する。
            var (near, best) = (-1, N(0.05) * scale);
            for (var k = 0; k < c.SI(c.At.CountWhole + OldCount); k++)
            {
                if (c.SI(c.At.OldWhole + k * 2) != p || c.SI(c.At.OldWhole + k * 2 + 1) != q)
                    continue;
                var far = Length(c.SV(c.At.OldAt + k * 7) - arm);
                if (far < best)
                    (near, best) = (k, far);
            }
            var (push, slide) = (T.Zero, Zero);
            if (near >= 0)
            {
                // 支える力積は、ステップの長さに比例する。
                var share = time / c.S(c.At.SumAt + SupportTime);
                push = c.S(c.At.OldAt + near * 7 + 3) * share;
                slide = c.SV(c.At.OldAt + near * 7 + 4) * share;
            }
            c.W(at + 15, push);
            c.W(at + 16, Vec3<T>.Dot(slide, c.WV(Row(c, i * 3 + 1) + 6)));
            c.W(at + 17, Vec3<T>.Dot(slide, c.WV(Row(c, i * 3 + 2) + 6)));
        }
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void MakeDrives(in BatchCell<T, TMemory> c, T time, int count, int drives)
    {
        for (var d = 0; d < drives; d++)
        {
            var (at, whole, row) = (Driven(c, d), DrivenWhole(c, d), count * 3 + d);
            int kind = c.WI(whole), b = c.WI(whole + 1), slot = c.WI(whole + 2);
            SetDrive(c, row, b, slot == 2);
            var softness = Softness(c, row, row);
            // ほかの関節に止められて、動けない向き。
            var stuck = !(softness > T.Max(N(1e-12), N(64) * TReal.Epsilon) * FreeSoftness(c, row));
            var start = Rate(c, row, c.At.FirstSpeedAt);
            c.W(at, stuck ? T.Zero : T.One / softness);
            c.W(at + 1, start);
            // 速く近づく時は、端に着く時刻までしか進めないので、ここでは残りを超えない速さだけを決める。
            if (kind == endDrive)
                c.W(at + 2, T.Max(T.Zero, N(2) * c.W(at + 2) / time + start));
            var most = c.W(at + 3);
            c.W(at + 4, most > T.Zero ? most : stuck ? T.Zero : T.Abs(start) / softness * N(1e-3));
            var push = c.S(DriveAt(c, b) + 2 + slot) * time;
            c.W(at + 5, stuck ? T.Zero : most > T.Zero ? T.Max(-most, T.Min(most, push)) : push);
        }
    }

    /// <summary>行の力積を1つ、条件に合う値へ直したもの。</summary>
    private static T Next(in BatchCell<T, TMemory> c, int d, T now)
    {
        var at = Driven(c, d);
        T mass = c.W(at), push = c.W(at + 5), most = c.W(at + 3);
        return c.WI(DrivenWhole(c, d)) == endDrive ? T.Max(T.Zero, push - (now + c.W(at + 2)) * mass) : T.Max(-most, T.Min(most, push + (c.W(at + 2) - now) * mass));
    }

    /// <summary>
    /// 支える力積、モーターなどの力積、関節の力積を求めて加える。関節の力積は、動いた後の位置が関節の条件を満たすように決める。
    /// </summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Settle(in BatchCell<T, TMemory> c, T time, int count, int drives)
    {
        var n = c.At.Bodies;
        // ステップの前後の平均の速度で動くので、後の速度を2倍だけ直すと、位置がその分だけ直る。
        for (var b = 0; b < n; b++)
        {
            var whole = BatchTree<T, TReal, TMemory>.Whole(c, b);
            int rows = c.WI(whole), hard = c.WI(whole + 1);
            if (rows == 0)
                continue;
            Misses(c, b, false, out var m0, out var m1, out var m2, out var m3, out var m4);
            for (var i = 0; i < rows; i++)
            {
                var begun = RateOf(c, b, i, c.At.FirstSpeedAt);
                c.W(BatchTree<T, TReal, TMemory>.Begun(c, b, i), begun);
                var miss = i == 0 ? m0 : i == 1 ? m1 : i == 2 ? m2 : i == 3 ? m3 : m4;
                c.W(BatchTree<T, TReal, TMemory>.Target(c, b, i), i == c.WI(whole + 2) ? Aim(c, b) : i < hard ? N(-2) * miss / time - begun : -begun);
            }
        }
        var last = Large;
        for (var round = 0; round <= maxCorrections; round++)
        {
            if (round > 0)
                Restore(c);
            Hold(c, count, drives, round == 0);
            LoadMomentum(c);
            SolveAll(c, true);
            PushBonds(c, true, T.One);
            FindSpeeds(c);
            Separate(c, count);
            var worst = T.Zero;
            for (var b = 0; b < n; b++)
                TryMove(c, b, time);
            for (var b = 0; b < n; b++)
                if (Joint(c, b) >= 0)
                    worst = T.Max(worst, Misses(c, b, true, out _, out _, out _, out _, out _));
            // 丸めの誤差より小さくはならない。減らなくなったら終える。
            if (worst <= T.Max(N(1e-11), N(4) * TReal.Epsilon) || worst > last * N(0.5) && worst <= N(256) * TReal.Epsilon)
                break;
            last = worst;
            for (var b = 0; b < n; b++)
            {
                if (Joint(c, b) < 0)
                    continue;
                Misses(c, b, true, out var m0, out var m1, out var m2, out var m3, out var m4);
                for (var i = 0; i < c.WI(BatchTree<T, TReal, TMemory>.Whole(c, b) + 1); i++)
                {
                    var target = BatchTree<T, TReal, TMemory>.Target(c, b, i);
                    c.W(target, c.W(target) - N(2) * (i == 0 ? m0 : i == 1 ? m1 : i == 2 ? m2 : i == 3 ? m3 : m4) / time);
                }
            }
        }
    }

    /// <summary>
    /// 支える力積と摩擦を、1点ずつ順に直しながら、すべての点で条件を満たすまで繰り返し（射影ガウス・ザイデル法）、運動量に加える。
    /// 法線の向き: 力積は 0 以上で、離れる点では 0。接線の向き: 力積は 摩擦係数 × 法線の力積 以下で、滑る点では滑りと逆を向く。
    /// </summary>
    /// <param name="first">ステップの初めなら、支える力の配分から決める。</param>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Hold(in BatchCell<T, TMemory> c, int count, int drives, bool first)
    {
        if (count + drives == 0)
            return;
        // 関節の条件を満たす、触れ合いの力積が無い時の速度から始める。
        LoadMomentum(c);
        SolveAll(c, true);
        for (var i = 0; i < c.At.Bodies * 6; i++)
            c.W(c.At.SpeedAt + i, c.W(c.At.LoadAt + i));
        if (!(Pairs(c, count * 3 + drives) && Balance(c, count, drives, first)))
            Repeat(c, count, drives, first);
        for (var i = 0; i < count; i++)
            for (var k = 0; k < 3; k++)
                PushRow(c, i * 3 + k, c.W(Contact(c, i) + 15 + k));
        for (var d = 0; d < drives; d++)
            PushRow(c, count * 3 + d, c.W(Driven(c, d) + 5));
    }

    /// <summary>連立方程式にするには行が多い時や、解けない時に、力積を1つずつ直して求める。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Repeat(in BatchCell<T, TMemory> c, int count, int drives, bool first)
    {
        var speeds = c.At.SpeedAt;
        for (var i = 0; i < count; i++)
            for (var k = 0; k < 3; k++)
                Kick(c, i * 3 + k, c.W(Contact(c, i) + 15 + k), speeds);
        for (var d = 0; d < drives; d++)
            Kick(c, count * 3 + d, c.W(Driven(c, d) + 5), speeds);
        // 車の4つの車輪のように支える点が多いと、硬い物では力の配分が1つに決まらない。わずかに柔らかい時の配分を先に求め、
        // それに最も近い、食い込まない解へ直す。本物の物体が、硬さ → ∞ の極限で落ち着く配分に近い。
        var shared = false;
        for (var i = 0; i < count; i++)
            shared |= Shares(c, i);
        if (first && shared)
            Sweep(c, count, drives, maxSweeps, true);
        Sweep(c, count, drives, count == 0 ? maxDrivenSweeps : first ? maxSweeps : maxSweeps / 4, false);
    }

    /// <summary>力の配分を先に決める点か。関節でつながった物が、動かない物に触れる所。</summary>
    private static bool Shares(in BatchCell<T, TMemory> c, int i)
    {
        int a = BodyOf(c, c.WI(ContactWhole(c, i))), b = BodyOf(c, c.WI(ContactWhole(c, i) + 1));
        return !Moves(c, b) && Moves(c, a) && Linked(c, a) || !Moves(c, a) && Moves(c, b) && Linked(c, b);
    }

    /// <summary>関節で、何かにつながっているか。</summary>
    private static bool Linked(in BatchCell<T, TMemory> c, int b) => Joint(c, b) >= 0 || c.FI(c.At.BodyWhole + b * bodyWhole + 5) - Start(c, b) > 1;

    /// <summary>触れた点とモーターなどの力積を、順に直しながら、変わらなくなるまで繰り返す。速度は SpeedAt に持つ。</summary>
    /// <param name="soft">配分を決める点を、力積の大きさに比例してわずかに沈ませるか。</param>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Sweep(in BatchCell<T, TMemory> c, int count, int drives, int most, bool soft)
    {
        var speeds = c.At.SpeedAt;
        for (var sweep = 0; sweep < most; sweep++)
        {
            var (change, size) = (T.Zero, T.Zero);
            for (var k = 0; k < count; k++)
            {
                // 行きと帰りで順番を逆にすると、積み重なった物体の下から上、上から下の両方へ力が早く伝わる。
                var i = sweep % 2 == 0 ? k : count - 1 - k;
                var at = Contact(c, i);
                var keep = soft && Shares(c, i) ? T.One / (T.One + Yield) : T.One;
                var old = c.W(at + 15);
                var push = T.Max(T.Zero, old - (Rate(c, i * 3, speeds) + c.W(at + 10)) * c.W(at + 13)) * keep;
                change = T.Max(change, T.Abs(push - old));
                size = T.Max(size, push);
                Kick(c, i * 3, push - old, speeds);
                c.W(at + 15, push);
                if (c.W(at + 12) > T.Zero)
                {
                    T u0 = c.W(at + 16), v0 = c.W(at + 17), mass = c.W(at + 14);
                    T u = (u0 - Rate(c, i * 3 + 1, speeds) * mass) * keep, v = (v0 - Rate(c, i * 3 + 2, speeds) * mass) * keep;
                    T length = TReal.Sqrt(u * u + v * v), limit = c.W(at + 12) * push;
                    if (length > limit)
                        (u, v) = (u * limit / length, v * limit / length);
                    change = T.Max(change, T.Max(T.Abs(u - u0), T.Abs(v - v0)));
                    Kick(c, i * 3 + 1, u - u0, speeds);
                    Kick(c, i * 3 + 2, v - v0, speeds);
                    c.W(at + 16, u);
                    c.W(at + 17, v);
                }
            }
            var settled = change <= T.Max(N(1e-6), N(8) * TReal.Epsilon) * size;
            for (var d = 0; d < drives; d++)
            {
                var at = Driven(c, d);
                var old = c.W(at + 5);
                var push = Next(c, d, Rate(c, count * 3 + d, speeds));
                settled &= T.Abs(push - old) <= T.Max(N(1e-9), N(16) * TReal.Epsilon) * T.Max(T.Abs(push), c.W(at + 4));
                Kick(c, count * 3 + d, push - old, speeds);
                c.W(at + 5, push);
            }
            if (settled)
                break;
        }
    }

    /// <summary>丸めや曲面の近似で生じたわずかな食い込みを、速度を変えずに戻す移動と回転を、ShiftAt に置く。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Separate(in BatchCell<T, TMemory> c, int count)
    {
        for (var i = 0; i < (c.At.Bodies + 1) * 6; i++)
            c.W(c.At.ShiftAt + i, T.Zero);
        var deep = false;
        for (var i = 0; i < count; i++)
        {
            deep |= c.W(Contact(c, i) + 11) > T.Zero;
            c.W(Contact(c, i) + 18, T.Zero);
        }
        if (!deep)
            return;
        for (var sweep = 0; sweep < 20; sweep++)
            for (var i = 0; i < count; i++)
            {
                var at = Contact(c, i);
                var old = c.W(at + 18);
                var lift = T.Max(T.Zero, old + (N(0.2) * c.W(at + 11) - Rate(c, i * 3, c.At.ShiftAt)) * c.W(at + 13));
                Kick(c, i * 3, lift - old, c.At.ShiftAt);
                c.W(at + 18, lift);
            }
        // 触れていない物も、関節を通して動く。
        for (var i = 0; i < (c.At.Bodies + 1) * 6; i++)
            c.W(c.At.LoadAt + i, T.Zero);
        for (var i = 0; i < count; i++)
            for (var side = 0; side < 2; side++)
            {
                var b = c.WI(c.At.RowWhole + i * 6 + side);
                if (Moves(c, b))
                    for (var k = 0; k < 6; k++)
                        c.W(c.At.LoadAt + b * 6 + k, c.W(c.At.LoadAt + b * 6 + k) + c.W(Row(c, i * 3) + side * 6 + k) * c.W(Contact(c, i) + 18));
            }
        SolveAll(c, false);
        for (var i = 0; i < c.At.Bodies * 6; i++)
            c.W(c.At.ShiftAt + i, c.W(c.At.LoadAt + i));
    }

    // ---- 移動 ----

    private static Quat<T> MovedTurn(in BatchCell<T, TMemory> c, int b) => Moves(c, b) ? c.WQ(c.At.MoveAt + b * 7 + 3) : new(T.Zero, T.Zero, T.Zero, T.One);
    private static Vec3<T> MovedShift(in BatchCell<T, TMemory> c, int b) => Moves(c, b) ? c.WV(c.At.MoveAt + b * 7) : Zero;

    /// <summary>ステップの前後の平均の速度で動かした時の、移動と、その後の向き。食い込みを戻す分も加える。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void TryMove(in BatchCell<T, TMemory> c, int b, T time)
    {
        var at = c.At.MotionAt + b * motion;
        var start = c.At.StartAt + b * 6;
        var half = N(0.5);
        c.WV(c.At.MoveAt + b * 7, (c.SV(at + 10) + c.WV(start)) * (half * Lightness(c, b) * time) + c.WV(c.At.ShiftAt + b * 6));
        // 角運動量を保って回る動きを、4次の Runge–Kutta 法で解く。
        var spin = (c.SV(at + 13) + c.WV(start + 3)) * half;
        var from = c.SQ(at + 6);
        var k1 = Spin(c, b, from, spin);
        var k2 = Spin(c, b, Along(from, k1, time * half), spin);
        var k3 = Spin(c, b, Along(from, k2, time * half), spin);
        var k4 = Spin(c, b, Along(from, k3, time), spin);
        var q = Along(from, k1 + k2 * N(2) + k3 * N(2) + k4, time / N(6));
        var extra = c.WV(c.At.ShiftAt + b * 6 + 3);
        c.WQ(c.At.MoveAt + b * 7 + 3, Along(q, new Quat<T>(extra.X, extra.Y, extra.Z, T.Zero) * q, T.One));
    }

    /// <summary>角運動量 spin で回る時の、ω q。</summary>
    private static Quat<T> Spin(in BatchCell<T, TMemory> c, int b, Quat<T> q, Vec3<T> spin)
    {
        var w = q.Rotate(FixedTurn(c, c.At.BodyAt + b * body + 2, q.Conjugate().Rotate(spin)));
        return new Quat<T>(w.X, w.Y, w.Z, T.Zero) * q;
    }

    /// <summary>dq/dt = rate / 2 のまま time だけ進め、長さを 1 に戻す。</summary>
    private static Quat<T> Along(Quat<T> q, Quat<T> rate, T time)
    {
        var next = q + rate * (time * N(0.5));
        return next * (T.One / TReal.Sqrt(next.Square));
    }

    /// <summary>動ける強さを超えたモーターと、このステップで通り過ぎる範囲の端を、反復に加える。解き直しが要れば真。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static bool Overrun(in BatchCell<T, TMemory> c, T time, int count, int drives)
    {
        var again = false;
        for (var b = 0; b < c.At.Bodies; b++)
        {
            var row = Joint(c, b) < 0 ? -1 : c.WI(BatchTree<T, TReal, TMemory>.Whole(c, b) + 2);
            if (row >= 0 && T.Abs(c.W(BatchTree<T, TReal, TMemory>.Bond(c, b, row))) > c.O(b, 7) * time)
            {
                Weaken(c, b);
                again = true;
            }
            for (var side = 0; side < 2; side++)
            {
                var known = !HasEnd(c, b, side);
                for (var d = 0; d < drives && !known; d++)
                    known = c.WI(DrivenWhole(c, d) + 1) == b && c.WI(DrivenWhole(c, d) + 2) == 1 + side;
                if (known)
                    continue;
                var (force, torque, _) = Way(c, b);
                var rate = (LeverRate(c, b, force, torque, c.At.FirstSpeedAt) + LeverRate(c, b, force, torque, c.At.SpeedAt)) * N(0.5) * (side == 0 ? T.One : -T.One);
                // 端の手前で丸めの分だけ越えるのは、次のステップで直す。
                if (rate * time < -T.Max(Left(c, b, side), T.Zero) - N(0.1) * EndGap(c, b))
                {
                    c.WI(c.At.FlagWhole + 2 * (c.At.Bodies + 1) + b * 2 + side, 1);
                    again = true;
                }
            }
        }
        return again;
    }

    /// <summary>決まった力積で動かし、熱と仕事を数え、動いた後の配置で関節の条件を満たす。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Finish(in BatchCell<T, TMemory> c, T time, int count, int drives)
    {
        var half = N(0.5);
        T heat = T.Zero, work = T.Zero;
        for (var i = 0; i < count; i++)
        {
            var at = Contact(c, i);
            // 力積がした仕事。すべて摩擦と、弾まない接触で失われる分である。
            for (var k = 0; k < 3; k++)
                heat -= c.W(at + 15 + k) * (Rate(c, i * 3 + k, c.At.FirstSpeedAt) + Rate(c, i * 3 + k, c.At.SpeedAt)) * half;
            var old = c.At.OldAt + i * 7;
            c.SV(old, c.WV(at));
            c.S(old + 3, c.W(at + 15));
            c.SV(old + 4, c.WV(Row(c, i * 3 + 1) + 6) * c.W(at + 16) + c.WV(Row(c, i * 3 + 2) + 6) * c.W(at + 17));
            c.SI(c.At.OldWhole + i * 2, c.WI(ContactWhole(c, i)));
            c.SI(c.At.OldWhole + i * 2 + 1, c.WI(ContactWhole(c, i) + 1));
        }
        c.SI(c.At.CountWhole + OldCount, count);
        c.S(c.At.SumAt + SupportTime, time);
        for (var b = 0; b < c.At.Bodies; b++)
        {
            if (Joint(c, b) < 0)
                continue;
            var at = DriveAt(c, b);
            for (var i = 0; i < 4; i++)
                c.S(at + 2 + i, T.Zero);
            Weigh(c, b, T.Zero, time);
            var whole = BatchTree<T, TReal, TMemory>.Whole(c, b);
            for (var i = c.WI(whole + 1); i < c.WI(whole); i++)
            {
                var push = c.W(BatchTree<T, TReal, TMemory>.Bond(c, b, i));
                var done = push * (c.W(BatchTree<T, TReal, TMemory>.Begun(c, b, i)) + RateOf(c, b, i, c.At.SpeedAt)) * half;
                if (i != c.WI(whole + 2))
                    heat -= done;
                else
                {
                    work += done;
                    Weigh(c, b, push, time);
                }
            }
            if (Motor(c, b) == Swinging)
            {
                // 桁を失わないように、1周ごとに戻す。
                var clock = c.S(at + 1) + c.O(b, 3) * time;
                c.S(at + 1, clock > N(2 * Math.PI) ? clock - N(2 * Math.PI) : clock);
            }
        }
        for (var d = 0; d < drives; d++)
        {
            int at = Driven(c, d), kind = c.WI(DrivenWhole(c, d)), b = c.WI(DrivenWhole(c, d) + 1);
            var push = c.W(at + 5);
            var done = push * (c.W(at + 1) + Rate(c, count * 3 + d, c.At.SpeedAt)) * half;
            if (kind == motorDrive)
            {
                work += done;
                Weigh(c, b, push, time);
            }
            else
            {
                heat -= done;
                c.S(DriveAt(c, b) + 2 + c.WI(DrivenWhole(c, d) + 2), push / time);
            }
        }
        AddTo(c, Heat, heat);
        AddTo(c, Work, work);
        // 位置を決めた関節の力積のうち、前半だけを残す。後半は、動いた後の配置で決め直す。
        PushBonds(c, false, -half);
        for (var b = 0; b < c.At.Bodies; b++)
        {
            var at = c.At.MotionAt + b * motion;
            // 小さい移動を足す時に失う端数を、別に持つ。
            var (from, shift) = (c.SV(at), c.SV(at + 3) + c.WV(c.At.MoveAt + b * 7));
            var to = from + shift;
            c.SV(at, to);
            c.SV(at + 3, shift - (to - from));
            c.SQ(at + 6, c.WQ(c.At.MoveAt + b * 7 + 3));
        }
        Orient(c);
        FindSpeeds(c);
        Follow(c);
        Link(c, T.Zero);
        CloseSpeeds(c);
    }

    /// <summary>モーターの力を覚え、強さの上限に近いモーターを、次も反復で解くと決める。</summary>
    private static void Weigh(in BatchCell<T, TMemory> c, int b, T push, T time)
    {
        c.S(DriveAt(c, b) + 2, push / time);
        c.SI(c.At.WeakWhole + b, T.Abs(push) > N(0.95) * c.O(b, 7) * time ? 1 : 0);
    }

    // ---- 衝突 ----

    /// <summary>範囲の端に当たった動きを、跳ね返さずに止める。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void StopAtEnds(in BatchCell<T, TMemory> c)
    {
        var energy = Kinetic(c);
        ClearWatch(c);
        var drives = 0;
        for (var b = 0; b < c.At.Bodies; b++)
            for (var side = 0; side < 2; side++)
                if (HasEnd(c, b, side) && Left(c, b, side) <= EndGap(c, b) && (side == 0 ? -T.One : T.One) * WayRate(c, b) > T.Max(N(1e-9), N(64) * TReal.Epsilon))
                    drives = AddDrive(c, drives, endDrive, b, 1 + side, T.Zero, T.Zero);
        for (var d = 0; d < drives; d++)
        {
            SetDrive(c, d, c.WI(DrivenWhole(c, d) + 1), c.WI(DrivenWhole(c, d) + 2) == 2);
            var softness = Softness(c, d, d);
            c.W(Driven(c, d), softness > T.Max(N(1e-12), N(64) * TReal.Epsilon) * FreeSoftness(c, d) ? T.One / softness : T.Zero);
            c.W(Driven(c, d) + 5, T.Zero);
        }
        for (var sweep = 0; sweep < maxDrivenSweeps; sweep++)
        {
            var settled = true;
            for (var d = 0; d < drives; d++)
            {
                var old = c.W(Driven(c, d) + 5);
                var push = Next(c, d, Rate(c, d, c.At.SpeedAt));
                Kick(c, d, push - old, c.At.SpeedAt);
                settled &= T.Abs(push - old) <= T.Max(N(1e-10), N(16) * TReal.Epsilon) * push;
                c.W(Driven(c, d) + 5, push);
            }
            if (settled)
                break;
        }
        for (var d = 0; d < drives; d++)
            PushRow(c, d, c.W(Driven(c, d) + 5));
        FindSpeeds(c);
        CloseSpeeds(c);
        AddTo(c, Heat, energy - Kinetic(c));
    }

    private static int Spring(in BatchCell<T, TMemory> c, int i) => c.At.SpringAt + i * BatchSize.Spring;

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static int AddSpring(in BatchCell<T, TMemory> c, int count, int contact, Vec3<T> arm, T weight)
    {
        if (count >= c.At.Springs)
        {
            Fail(c, BatchFailure.TooManyContacts);
            return count;
        }
        var at = Spring(c, count);
        c.WI(c.At.SpringWhole + count, contact);
        c.WV(at, arm);
        c.W(at + 3, weight);
        return count + 1;
    }

    /// <summary>触れている組 [from, to) を押し合うばね。強さは、触れた面の形から決まる（ヤング率を除く）。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static int AddSprings(in BatchCell<T, TMemory> c, int count, int from, int to)
    {
        var scale = c.W(Contact(c, from) + 9);
        var near = Touch * scale;
        if (c.WI(ContactWhole(c, from) + 3) == 0)
        {
            var sum = T.Zero;
            for (var i = from; i < to; i++)
                if (c.W(Contact(c, i) + 6) <= near)
                    sum += c.W(Contact(c, i) + 7);
            for (var i = from; i < to; i++)
                if (c.W(Contact(c, i) + 6) <= near)
                    count = AddSpring(c, count, i, c.WV(Contact(c, i)), c.W(Contact(c, i) + 7) * N(0.1) * scale / sum);
            return count;
        }
        for (var i = from; i < to; i++)
            for (var f = 0; f < 8; f++)
                c.W(c.At.PointAt + (i - from) * BatchSize.Point + f, c.W(Contact(c, i) + f));
        var corners = BatchContacts<T, TReal, TMemory>.Hull(c, to - from, c.WV(Contact(c, from) + 3), near);
        if (corners == 0)
            return count;
        var first = Corner(c, 0);
        if (corners == 1)
            return AddSpring(c, count, from, first, N(0.1) * scale);
        if (corners == 2)
        {
            // 線で触れる時（円柱の側面など）。両端と中央に、線に広がる力と同じ働きになる重みを付ける。
            var second = Corner(c, 1);
            var line = N(Math.PI / 4) * Length(first - second);
            count = AddSpring(c, count, from, first, line / N(6));
            count = AddSpring(c, count, from, second, line / N(6));
            return AddSpring(c, count, from, (first + second) * N(0.5), line * N(2) / N(3));
        }
        // 面で触れる時。三角形に分け、辺の中点に面積の 1/3 ずつを持たせると、面に広がる力と合力もモーメントも同じになる。
        var (start, total, before) = (count, T.Zero, T.Zero);
        var half = N(0.5);
        for (var i = 1; i < corners; i++)
        {
            var (q, r) = (Corner(c, i), i + 1 < corners ? Corner(c, i + 1) : first);
            var area = i + 1 < corners ? Length(Vec3<T>.Cross(q - first, r - first)) * half : T.Zero;
            // 最初の角と i 番目の角を結ぶ辺は、両側の三角形が共有する。
            count = AddSpring(c, count, from, (first + q) * half, (before + area) / N(3));
            if (i + 1 < corners)
                count = AddSpring(c, count, from, (q + r) * half, area / N(3));
            total += area;
            before = area;
        }
        // 平らな面を押し込む時の硬さ 2aE*（a は同じ面積の円の半径）に合わせる。
        var stiffness = N(2) * TReal.Sqrt(total / N(Math.PI)) / total;
        for (var i = start; i < count; i++)
            c.W(Spring(c, i) + 3, c.W(Spring(c, i) + 3) * stiffness);
        return count;
    }

    private static Vec3<T> Corner(in BatchCell<T, TMemory> c, int i) => c.WV(c.At.PointAt + c.WI(c.At.PointWhole + i) * BatchSize.Point);

    /// <summary>
    /// 触れた点のばねが縮んで戻るまでを解く。ばねが硬い極限では、その間に物体は動かないので、時間の単位は結果に影響しない。
    /// 戻る時の力を e² 倍に弱めると、蓄えた弾性エネルギーのうち e² だけが運動に戻る（e は反発係数）。
    /// </summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Bounce(in BatchCell<T, TMemory> c, int count)
    {
        var springs = 0;
        for (var from = 0; from < count;)
        {
            var to = from + 1;
            var least = c.W(Contact(c, from) + 6);
            while (to < count && c.WI(ContactWhole(c, to) + 2) == c.WI(ContactWhole(c, from) + 2))
            {
                least = T.Min(least, c.W(Contact(c, to) + 6));
                to++;
            }
            if (least <= Touch * c.W(Contact(c, from) + 9))
                springs = AddSprings(c, springs, from, to);
            from = to;
        }
        ClearWatch(c);
        var hardest = T.Zero;
        for (var i = 0; i < springs; i++)
        {
            var (at, whole) = (Spring(c, i), ContactWhole(c, c.WI(c.At.SpringWhole + i)));
            int p = PartAt(c, c.WI(whole)), q = PartAt(c, c.WI(whole + 1));
            Watch(c, BodyOf(c, c.WI(whole)));
            Watch(c, BodyOf(c, c.WI(whole + 1)));
            // 蓄えるエネルギーは柔らかい方ほど多いので、その割合で e² を平均する。
            T ea = c.F(p + 12), eb = c.F(q + 12), share = eb / (ea + eb);
            c.W(at + 4, share * c.F(p + 14) * c.F(p + 14) + (T.One - share) * c.F(q + 14) * c.F(q + 14));
            c.W(at + 3, c.W(at + 3) * ea * share);
            hardest = T.Max(hardest, c.W(at + 3));
            for (var f = 5; f < BatchSize.Spring; f++)
                c.W(at + f, T.Zero);
        }
        var fastest = T.Zero;
        for (var i = 0; i < springs; i++)
        {
            var (at, contact) = (Spring(c, i), c.WI(c.At.SpringWhole + i));
            var whole = ContactWhole(c, contact);
            SetPoint(c, i * 3, BodyOf(c, c.WI(whole)), BodyOf(c, c.WI(whole + 1)), c.WV(at), c.WV(Contact(c, contact) + 3));
            // 強さの比だけが結果に効くので、最も硬いばねを1とする。
            c.W(at + 3, c.W(at + 3) / hardest);
            fastest += c.W(at + 3) * Softness(c, i * 3, i * 3);
            c.W(at + 10, Softness(c, i * 3 + 1, i * 3 + 1));
            c.W(at + 11, Softness(c, i * 3 + 2, i * 3 + 2));
            c.W(at + 12, Softness(c, i * 3 + 1, i * 3 + 2));
        }
        var energy = Kinetic(c);
        // 最も速い振動の、角振動数の2乗の上限から決める。
        var dt = N(0.02) / TReal.Sqrt(fastest);
        var speeds = c.At.SpeedAt;
        var busy = springs > 0;
        for (var k = 0; k < 100_000 && busy; k++)
        {
            busy = false;
            for (var i = 0; i < springs; i++)
            {
                var at = Spring(c, i);
                var closing = -Rate(c, i * 3, speeds);
                var depth = c.W(at + 5) + closing * dt;
                c.W(at + 5, depth);
                c.W(at + 6, closing);
                busy |= depth > T.Zero || closing > N(0.25) * c.W(Contact(c, c.WI(c.At.SpringWhole + i)) + 8);
            }
            for (var i = 0; i < springs && busy; i++)
            {
                var at = Spring(c, i);
                var (depth, loading) = (c.W(at + 5), c.W(at + 6) > T.Zero);
                var push = depth > T.Zero ? c.W(at + 3) * depth * dt * (loading ? T.One : c.W(at + 4)) : T.Zero;
                // 離れた所からもう一度縮む時は、触れた所から数え直す。
                if (push == T.Zero && (depth > T.Zero || !loading))
                    c.W(at + 5, T.Zero);
                if (push > T.Zero)
                {
                    Kick(c, i * 3, push, speeds);
                    c.W(at + 7, c.W(at + 7) + push);
                    T u = Rate(c, i * 3 + 1, speeds), v = Rate(c, i * 3 + 2, speeds), friction = c.W(Contact(c, c.WI(c.At.SpringWhole + i)) + 12);
                    var speed = TReal.Sqrt(u * u + v * v);
                    if (friction > T.Zero && speed > T.Zero)
                    {
                        (u, v) = (u / speed, v / speed);
                        var soft = u * u * c.W(at + 10) + v * v * c.W(at + 11) + N(2) * u * v * c.W(at + 12);
                        var slow = -T.Min(friction * push, speed / soft);
                        Kick(c, i * 3 + 1, u * slow, speeds);
                        Kick(c, i * 3 + 2, v * slow, speeds);
                        c.W(at + 8, c.W(at + 8) + u * slow);
                        c.W(at + 9, c.W(at + 9) + v * slow);
                    }
                }
            }
        }
        for (var i = 0; i < springs; i++)
            for (var k = 0; k < 3; k++)
                PushRow(c, i * 3 + k, c.W(Spring(c, i) + 7 + k));
        FindSpeeds(c);
        CloseSpeeds(c);
        AddTo(c, Heat, energy - Kinetic(c));
    }
}
