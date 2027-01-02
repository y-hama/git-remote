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
/// 物理の法則、時間刻みの決め方、衝突と摩擦の扱いは RigidSolver と同じ。違うのは、関節の連立方程式の解き方（BatchStep.Motion）と、決まった大きさの場所だけを使うこと、
/// FP32 でも動くように丸めの分だけ緩めた収束の判定。関節の輪と、物体どうしの引力は扱わない。
/// </remarks>
internal static partial class BatchStep<T, TReal, TMemory> where T : unmanaged, INumber<T> where TReal : struct, IReal<T> where TMemory : struct, IBatchMemory
{
    private const int maxImpacts = 64, maxSweeps = 60, maxDrivenSweeps = 200;
    /// <summary>状態の合計の並び。</summary>
    public const int Time = 0, Heat = 1, Work = 2, SupportTime = 3, LastStep = 4, TimeRest = 5, BiasTime = 6;
    // 系の外との出入り。動かない物から受けた力積（運動量3、角運動量3）と、条件で出入りした分、条件で置き直した分。
    public const int Wall = 7, Entered = 13, Applied = 24, Sums = 36, Residue = 35;
    public const int Steps = 0, Failure = 1, OldCount = 2, MostContacts = 3, Fresh = 4, MostBounce = 5, Counts = 11, Unsettled = 9, Cut = 10;
    // 時刻0からの合計。速さの原因を調べる時に使う。
    public const int SubSteps = 6, BounceCalls = 7, BounceSweeps = 8;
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
    private static T Lightness(in BatchCell<T, TMemory> c, int b) => Moves(c, b) ? c.F(c.At.BodyAt + b * body) / MassScale(c, b) : T.Zero;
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

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static T Kinetic(in BatchCell<T, TMemory> c)
    {
        var sum = T.Zero;
        for (var b = 0; b < c.At.Bodies; b++)
            sum += Vec3<T>.Dot(Velocity(c, b), Velocity(c, b)) * MassOf(c, b) + Vec3<T>.Dot(Angular(c, b), TurnBy(c, b, Angular(c, b)));
        return sum * N(0.5);
    }

    private static void AddTo(in BatchCell<T, TMemory> c, int sum, T value) => c.S(c.At.SumAt + sum, c.S(c.At.SumAt + sum) + value);

    // ---- 関節 ----

    private static T EndGap(in BatchCell<T, TMemory> c, int b) => T.Max(N(1e-5), N(32) * TReal.Epsilon) * (Joint(c, b) == slide ? c.F(JointAt(c, b) + 22) : T.One);

    // ---- 世界ごとに変える性質（ScaleAt から） ----

    /// <summary>この世界の、質量と慣性の倍率。形は同じなので、どちらも密度に比例する。</summary>
    private static T MassScale(in BatchCell<T, TMemory> c, int b) => c.S(c.At.ScaleAt + b * BatchSize.Scale);
    private static T MassOf(in BatchCell<T, TMemory> c, int b) => c.F(c.At.BodyAt + b * body + 1) * MassScale(c, b);

    /// <summary>部品 p と q の接触の摩擦に掛ける倍率。全体の倍率と、それぞれの物の倍率の積。</summary>
    private static T Grip(in BatchCell<T, TMemory> c, int p, int q) => c.S(c.At.ScaleAt + (c.At.Bodies + 1) * BatchSize.Scale)
        * c.S(c.At.ScaleAt + BodyOf(c, p) * BatchSize.Scale + 1) * c.S(c.At.ScaleAt + BodyOf(c, q) * BatchSize.Scale + 1);

    /// <summary>関節の乾いた摩擦とブレーキの、トルクの上限。回っていなければ、この大きさまで止めておける。</summary>
    private static T Dry(in BatchCell<T, TMemory> c, int b) => c.O(b, 8) + c.F(JointAt(c, b) + 23) + c.S(c.At.ScaleAt + b * BatchSize.Scale + 2);

    /// <summary>モーターの無負荷の速さ。0 なら、速さの限りは無い。</summary>
    private static T NoLoad(in BatchCell<T, TMemory> c, int b)
    {
        var own = c.S(c.At.ScaleAt + b * BatchSize.Scale + 3);
        return own > T.Zero ? own : c.F(JointAt(c, b) + 24);
    }

    /// <summary>
    /// 速さ rate で回るモーターが、want の向きに出せるトルクの割合。直流モーターの、速いほど出せるトルクが直線で減る特性。
    /// 回る向きと逆に（止める向きに）は、そのまま出せる。
    /// </summary>
    private static T Share(T noLoad, T rate, T want) =>
        noLoad > T.Zero && rate * want > T.Zero ? T.Max(T.Zero, T.One - T.Abs(rate) / noLoad) : T.One;

    /// <summary>今の速さで、モーターが出せるトルクの上限。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static T Available(in BatchCell<T, TMemory> c, int b)
    {
        var noLoad = NoLoad(c, b);
        if (!(noLoad > T.Zero))
            return c.O(b, 7);
        var rate = WayRate(c, b, c.At.FirstRateAt);
        return c.O(b, 7) * Share(noLoad, rate, Aim(c, b) - rate);
    }

    /// <summary>モーターが目指す速さ。無負荷の速さは超えない。</summary>
    private static T Aim(in BatchCell<T, TMemory> c, int b)
    {
        var wanted = Wanted(c, b);
        var noLoad = NoLoad(c, b);
        return noLoad > T.Zero ? T.Max(-noLoad, T.Min(noLoad, wanted)) : wanted;
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static T Wanted(in BatchCell<T, TMemory> c, int b)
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

    /// <summary>速さを決めてしまい、要った力を後で調べるモーターか。速さを決めるモーターで、強さに余裕があり、範囲の端にもブレーキにも邪魔されないもの。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static bool Firm(in BatchCell<T, TMemory> c, int b, T time)
    {
        if (!HasMotor(c, b) || Weak(c, b) || Motor(c, b) == Pushing || Dry(c, b) > T.Zero)
            return false;
        if (!Bounded(c, b))
            return true;
        var value = c.S(DriveAt(c, b));
        var travel = N(2) * (T.Abs(WayRate(c, b, c.At.FirstRateAt)) + T.Abs(Aim(c, b))) * time + EndGap(c, b);
        return value - travel >= c.F(JointAt(c, b) + 19) && value + travel <= c.F(JointAt(c, b) + 20);
    }

    /// <summary>この後の time の間、速さを決めてしまう自由度に印を付け、抵抗を並べる。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Lock(in BatchCell<T, TMemory> c, T time)
    {
        for (var b = 0; b < c.At.Bodies; b++)
            for (var i = Way(c, b); i < Way(c, b) + Ways(c, b); i++)
            {
                c.WI(Locked(c, i), Joint(c, b) >= 0 && Firm(c, b, time) ? 1 : 0);
                c.W(c.At.DampAt + i, Joint(c, b) >= 0 ? c.F(JointAt(c, b) + 21) : T.Zero);
            }
    }

    /// <summary>触れ合いが無い時の、time の後の自由度の速さを RateAt に求める。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Coast(in BatchCell<T, TMemory> c, T time)
    {
        var x = c.At.RateAt;
        for (var b = 0; b < c.At.Bodies; b++)
            for (var i = Way(c, b); i < Way(c, b) + Ways(c, b); i++)
            {
                var push = c.W(c.At.BiasAt + i) + c.W(c.At.DampAt + i) * c.W(c.At.FirstRateAt + i);
                if (HasMotor(c, b) && Motor(c, b) == Pushing)
                    push -= c.O(b, 1) * Share(NoLoad(c, b), c.W(c.At.FirstRateAt + i), c.O(b, 1));
                c.W(x + i, -push * time);
            }
        // 速さを決めた自由度の動きが、ほかの自由度に及ぼす力。
        for (var b = 0; b < c.At.Bodies; b++)
        {
            var k = Way(c, b);
            if (Joint(c, b) < 0 || c.WI(Locked(c, k)) == 0)
                continue;
            var change = Aim(c, b) - c.W(c.At.FirstRateAt + k);
            for (var i = TreeStart(c, b); i < TreeEnd(c, b); i++)
                if (c.WI(Locked(c, i)) == 0)
                    c.W(x + i, c.W(x + i) - Coupled(c, i, k) * change);
        }
        for (var b = 0; b < c.At.Bodies; b++)
            if (Joint(c, b) >= 0 && c.WI(Locked(c, Way(c, b))) != 0)
                c.W(x + Way(c, b), Aim(c, b) - c.W(c.At.FirstRateAt + Way(c, b)));
        for (var b = 0; b < c.At.Bodies; b = End(c, b))
            Solve(c, TreeStart(c, b), TreeEnd(c, b), x + TreeStart(c, b));
        for (var i = 0; i < c.At.Ways; i++)
            c.W(x + i, c.W(x + i) + c.W(c.At.FirstRateAt + i));
    }

    /// <summary>質量の行列の要素。一方がもう一方の根の側に無ければ 0。</summary>
    private static T Coupled(in BatchCell<T, TMemory> c, int i, int j)
    {
        var (far, near) = i > j ? (i, j) : (j, i);
        var way = far;
        while (way > near)
            way = Next(c, way);
        return way == near ? c.W(Mass(c, far, near)) : T.Zero;
    }

    /// <summary>速さを決めた自由度 k を、その速さにするために、モーターが加えた力積。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static T Needed(in BatchCell<T, TMemory> c, int b, T time, int count, int drives)
    {
        int k = Way(c, b), start = TreeStart(c, b);
        var sum = (c.W(c.At.BiasAt + k) + c.W(c.At.DampAt + k) * (c.W(c.At.FirstRateAt + k) + c.W(c.At.RateAt + k)) * N(0.5)) * time;
        for (var i = start; i < TreeEnd(c, b); i++)
            sum += Coupled(c, i, k) * (c.W(c.At.RateAt + i) - c.W(c.At.FirstRateAt + i));
        for (var row = 0; row < count * 3 + drives; row++)
        {
            var push = row < count * 3 ? c.W(Contact(c, row / 3) + 15 + row % 3) : c.W(Driven(c, row - count * 3) + 5);
            var at = Row(c, row) + 3;
            for (var side = 0; side < 2 && push != T.Zero; side++)
            {
                if (RowWays(c, row, side) > 0 && TreeStart(c, RowBody(c, row, side)) == start)
                    sum -= c.W(at + k - start) * push;
                at += RowWays(c, row, side);
            }
        }
        return sum;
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
        // 薄い板は、付加質量のモーメントで速く向きを変える。
        var step = c.At.Plates > 0 ? T.Min(limit, N(1.0 / 960)) : limit;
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
            var near = c.At.NearAt + c.FI(at + 6) * 2;
            if (far > T.Zero && far * N(0.5) >= fast * step)
            {
                // 調べていない印。近づく速さは負にならない。
                if (c.FI(at + 2) < c.FI(at + 3) && c.FI(at + 4) < c.FI(at + 5))
                    c.W(near + 1, -T.One);
                continue;
            }
            for (var p = c.FI(at + 2); p < c.FI(at + 3); p++)
                for (var q = c.FI(at + 4); q < c.FI(at + 5); q++, near += 2)
                {
                    var (apart, closest, scale) = Near(c, a, b, p, q, T.Zero);
                    // すき間と速さは、続く接触探しでも使う。
                    c.W(near, apart);
                    c.W(near + 1, closest);
                    var speed = closest + pull * step;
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
            var near = c.At.NearAt + c.FI(pair + 6) * 2;
            var known = c.FI(pair + 2) < c.FI(pair + 3) && c.FI(pair + 4) < c.FI(pair + 5) && c.W(near + 1) >= T.Zero;
            for (var p = c.FI(pair + 2); p < c.FI(pair + 3); p++)
                for (var q = c.FI(pair + 4); q < c.FI(pair + 5); q++, near += 2)
                {
                    T apart, speed, scale;
                    if (known)
                        (apart, speed, scale) = (c.W(near), c.W(near + 1) + pull * step, T.Min(c.F(PartAt(c, p) + 10), c.F(PartAt(c, q) + 10)));
                    else
                        (apart, speed, scale) = Near(c, a, b, p, q, pull * step);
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
                        c.W(to + 12, c.F(c.At.FrictionAt + p * c.At.Parts + q) * Grip(c, p, q));
                        c.WI(whole, p);
                        c.WI(whole + 1, q);
                        c.WI(whole + 2, manifold);
                        c.WI(whole + 3, flat ? 1 : 0);
                        c.WI(whole + 4, 0);
                        if (Passes(c, count))
                            continue;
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

    /// <summary>
    /// 近づいているように見えても、回ることで軌道が曲がり、相手の面に届かない（届いても速さがほぼ無い）点。転がる輪の前の点などで、
    /// 今の速さを延ばして「ぶつかる」と数えると、ブレーキをかけてしまう。曲がり（向心加速度の法線の成分）を入れた2次の式で、
    /// 面に届く時の速さ √(v² − 2a×すき間) を求めて確かめる。
    /// </summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static bool Passes(in BatchCell<T, TMemory> c, int contact)
    {
        var (at, whole) = (Contact(c, contact), ContactWhole(c, contact));
        var closing = -Parting(c, contact, c.At.SpeedAt);
        if (closing <= c.W(at + 8))
            return false;
        int a = BodyOf(c, c.WI(whole)), b = BodyOf(c, c.WI(whole + 1));
        Vec3<T> wa = c.WV(c.At.SpeedAt + a * 6 + 3), wb = c.WV(c.At.SpeedAt + b * 6 + 3), ra = c.WV(at), rb = ra - Between(c, a, b);
        var bend = Vec3<T>.Dot(Vec3<T>.Cross(wb, Vec3<T>.Cross(wb, rb)) - Vec3<T>.Cross(wa, Vec3<T>.Cross(wa, ra)), c.WV(at + 3));
        return bend > T.Zero && closing * closing - N(2) * bend * c.W(at + 6) <= c.W(at + 8) * c.W(at + 8);
    }

    private static void Fail(in BatchCell<T, TMemory> c, BatchFailure failure) => c.SI(c.At.CountWhole + Failure, c.SI(c.At.CountWhole + Failure) | (int)failure);

    /// <summary>触れる点が離れる速さ。speeds での値。</summary>
    private static T Parting(in BatchCell<T, TMemory> c, int contact, int speeds) => Parting(c, contact, c.WV(Contact(c, contact)), speeds);

    /// <summary>触れる点と同じ2つの物と向きで、点 arm（a の重心から測る）が離れる速さ。</summary>
    private static T Parting(in BatchCell<T, TMemory> c, int contact, Vec3<T> arm, int speeds)
    {
        var (at, whole) = (Contact(c, contact), ContactWhole(c, contact));
        int a = BodyOf(c, c.WI(whole)), b = BodyOf(c, c.WI(whole + 1));
        int va = speeds + a * 6, vb = speeds + b * 6;
        return Vec3<T>.Dot(c.WV(vb) + Vec3<T>.Cross(c.WV(vb + 3), arm - Between(c, a, b)) - c.WV(va) - Vec3<T>.Cross(c.WV(va + 3), arm), c.WV(at + 3));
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
        // GPU では、衝突が必要になった世界はそこで止まり、次の回でそろって解く。
        // 同じ組のスレッドが別々の時に衝突を解くと、そのたびに組の全部が待つため。回を分けても、世界ごとの計算の順は変わらない。
        var carried = c.At.HeldWhole;
        var pull = Length(gravity);
        T remaining;
        int impacts;
        if (c.At.Round > 0)
        {
            if (c.WI(carried) == 0)
                return;
            c.WI(carried, 0);
            (remaining, impacts) = (c.W(c.At.HeldAt), c.WI(carried + 1));
            Bounce(c, c.WI(carried + 2));
            impacts++;
        }
        else
        {
            c.WI(carried, 0);
            if (c.SI(c.At.CountWhole + Failure) != 0)
                return;
            (remaining, impacts) = (time, 0);
            if (c.At.Rules > 0)
                Rules(c, time);
            for (var i = 0; i < c.At.Bodies * 6; i++)
                c.W(c.At.PushAt + i, T.Zero);
            if (c.SI(c.At.CountWhole + Fresh) != 0)
                Begin(c);
            else
            {
                for (var i = 0; i < c.At.Ways; i++)
                    c.W(c.At.RateAt + i, c.S(c.At.KeptRateAt + i));
                Pose(c);
                Gather(c);
                Carry(c, c.At.RateAt);
            }
            // 1度の移動ごとに、質量の行列は1回だけ求める。衝突では向きが変わらない。
            MakeMass(c);
            if (c.At.Stage == 1)
                return;
        }
        while (remaining > time * N(1e-6) && c.SI(c.At.CountWhole + Failure) == 0)
        {
            var step = NextStep(c, pull, remaining);
            var count = FindContacts(c, pull, step);
            if (c.At.Stage == 2)
                return;
            // 速く近づく点は、触れる時刻まで進めてから衝突として解く。遅い点は、食い込まないように支える。
            var (hit, held) = (false, 0);
            for (var i = 0; i < count; i++)
            {
                var at = Contact(c, i);
                var closing = -Parting(c, i, c.At.SpeedAt);
                var gap = c.W(at + 6);
                if (impacts >= maxImpacts || closing <= c.W(at + 8))
                {
                    if (closing > c.W(at + 8))
                        c.SI(c.At.CountWhole + Cut, c.SI(c.At.CountWhole + Cut) + 1);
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
                        var closing = (side == 0 ? -T.One : T.One) * WayRate(c, b, c.At.RateAt);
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
                if (c.At.Round < c.At.Rounds - 1)
                {
                    c.WI(carried, 1);
                    c.WI(carried + 1, impacts);
                    c.WI(carried + 2, count);
                    c.W(c.At.HeldAt, remaining);
                    return;
                }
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
                c.SI(c.At.CountWhole + SubSteps, c.SI(c.At.CountWhole + SubSteps) + 1);
                Advance(c, gravity, step, count);
                MakeMass(c);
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
        Loads(c, gravity, time);
        Keep(c);
        var energy = Kinetic(c);
        if (!(energy < Large))
            Fail(c, BatchFailure.NotFinite);
    }

    private static bool HasEnd(in BatchCell<T, TMemory> c, int b, int side) => Joint(c, b) >= 0 && Bounded(c, b) && (side == 1 || Joint(c, b) != ball) && (Joint(c, b) != ball || Tilt(c, b).Found);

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
        return count + 1;
    }

    /// <summary>
    /// 半分の力積 → 移動 → 半分の力積。一様な重力の放物線は厳密に解ける。支える力積と摩擦は、ステップの後の速度が条件を満たすように決める。
    /// </summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Advance(in BatchCell<T, TMemory> c, Vec3<T> gravity, T time, int found)
    {
        MakeBias(c, gravity, time, c.At.BiasAt);
        // 1つ前の刻みの値から、刻みの真ん中での値を推し量る（2次の Adams–Bashforth 法）。衝突で速さが変わった後は、推し量らない。
        var before = c.S(c.At.SumAt + BiasTime);
        var ahead = before > T.Zero ? T.Min(T.One, time / before) * N(0.5) : T.Zero;
        for (var i = 0; i < c.At.Ways; i++)
        {
            c.W(c.At.FirstRateAt + i, c.W(c.At.RateAt + i));
            var now = c.W(c.At.BiasAt + i);
            c.W(c.At.BiasAt + i, now + (now - c.S(c.At.OldBiasAt + i)) * ahead);
            c.S(c.At.OldBiasAt + i, now);
        }
        // 質量の行列も、同じく刻みの真ん中の値にする。始めの値のままでは、二重振り子などのエネルギーが刻みに比例してずれる。
        for (var i = 0; i < c.At.Ways; i++)
            for (var j = i; j >= 0; j = Next(c, j))
            {
                var now = c.W(Mass(c, i, j));
                var old = c.At.OldMassAt + (Mass(c, i, j) - c.At.MassAt);
                c.W(Mass(c, i, j), now + (now - c.S(old)) * ahead);
                c.S(old, now);
            }
        c.S(c.At.SumAt + BiasTime, time);
        for (var b = 0; b < c.At.Bodies * 2; b++)
            c.WI(c.At.FlagWhole + b, 0);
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
            Lock(c, time);
            Factor(c, time);
            Coast(c, time);
            drives = ListDrives(c, time);
            MakeSupports(c, time, count);
            for (var i = 0; i < count; i++)
                // 触れた2つの間のモーターがすべて動きを決めていると、押し合っても離れられない。力の上限のある反復に回す。
                if (c.W(Contact(c, i) + 13) == T.Zero && Loosen(c, BodyOf(c, c.WI(ContactWhole(c, i))), BodyOf(c, c.WI(ContactWhole(c, i) + 1))))
                    again = true;
            if (again)
                continue;
            MakeDrives(c, time, count, drives);
            Hold(c, count, drives);
            Separate(c, count);
            again = Overrun(c, time, count, drives);
        }
        Finish(c, gravity, time, count, drives);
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
            if (Joint(c, far) >= 0 && c.WI(Locked(c, Way(c, far))) != 0)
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
    private static int ListDrives(in BatchCell<T, TMemory> c, T time)
    {
        var drives = 0;
        for (var b = 0; b < c.At.Bodies; b++)
        {
            if (Joint(c, b) < 0)
                continue;
            if (HasMotor(c, b) && Motor(c, b) != Pushing && c.WI(Locked(c, Way(c, b))) == 0)
                drives = AddDrive(c, drives, motorDrive, b, 0, Aim(c, b), Available(c, b) * time);
            if (Joint(c, b) == hinge && Dry(c, b) > T.Zero)
                drives = AddDrive(c, drives, brakeDrive, b, 3, T.Zero, Dry(c, b) * time);
            for (var side = 0; side < 2; side++)
            {
                if (!HasEnd(c, b, side))
                    continue;
                // この残りより近い端だけを、初めから条件に入れる。
                var gap = Left(c, b, side);
                if (c.WI(c.At.FlagWhole + b * 2 + side) != 0 || gap <= N(3) * T.Abs(WayRate(c, b, c.At.FirstRateAt)) * time + N(10) * EndGap(c, b))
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
            // 2つの物体の、面の硬さ E* = 1 / ((1−ν₁²)/E₁ + (1−ν₂²)/E₂)。荷重の配分を決める時に使う。
            T first = c.F(PartAt(c, p) + 12), second = c.F(PartAt(c, q) + 12);
            c.W(at + 19, first / (T.One + first / second));
            SetPoint(c, i * 3, a, b, arm, normal);
            var closing = -Rate(c, i * 3, c.At.FirstRateAt);
            // 触れた所が横にずれていなければ、静止摩擦で止めておける。
            T across = Rate(c, i * 3 + 1, c.At.FirstRateAt), along = Rate(c, i * 3 + 2, c.At.FirstRateAt);
            if (TReal.Sqrt(across * across + along * along) <= N(0.1) * c.W(at + 8))
                c.W(at + 12, c.F(c.At.FrictionAt + (c.At.Parts + p) * c.At.Parts + q) * Grip(c, p, q));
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
                var far = Length(c.SV(c.At.OldAt + k * BatchSize.Old) - arm);
                if (far < best)
                    (near, best) = (k, far);
            }
            var (push, slide, softPush, softSlide) = (T.Zero, Zero, T.Zero, Zero);
            if (near >= 0)
            {
                // 支える力積は、ステップの長さに比例する。
                var share = time / c.S(c.At.SumAt + SupportTime);
                var old = c.At.OldAt + near * BatchSize.Old;
                push = c.S(old + 3) * share;
                slide = c.SV(old + 4) * share;
                softPush = c.S(old + 7) * share;
                softSlide = c.SV(old + 8) * share;
            }
            c.W(at + 15, push);
            c.W(at + 16, Vec3<T>.Dot(slide, c.WV(Row(c, i * 3 + 1))));
            c.W(at + 17, Vec3<T>.Dot(slide, c.WV(Row(c, i * 3 + 2))));
            c.W(at + 21, softPush);
            c.W(at + 22, Vec3<T>.Dot(softSlide, c.WV(Row(c, i * 3 + 1))));
            c.W(at + 23, Vec3<T>.Dot(softSlide, c.WV(Row(c, i * 3 + 2))));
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
            // モーターが動きを決めている向き。
            var stuck = !(softness > T.Zero);
            var start = Rate(c, row, c.At.FirstRateAt);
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
    private static T Judge(in BatchCell<T, TMemory> c, int d, T now)
    {
        var at = Driven(c, d);
        T mass = c.W(at), push = c.W(at + 5), most = c.W(at + 3);
        return c.WI(DrivenWhole(c, d)) == endDrive ? T.Max(T.Zero, push - (now + c.W(at + 2)) * mass) : T.Max(-most, T.Min(most, push + (c.W(at + 2) - now) * mass));
    }

    /// <summary>
    /// 支える力積、摩擦、モーターなどの力積を求めて、RateAt の速さに加える。RateAt には、触れ合いが無い時の速さを置いておく。
    /// 法線の向き: 力積は 0 以上で、離れる点では 0。接線の向き: 力積は 摩擦係数 × 法線の力積 以下で、滑る点では滑りと逆を向く。
    /// </summary>
    /// <remarks>
    /// 行が少なければ、まとめて解く。多ければ1つずつ直し、速さに誤りが残れば、力の伝わる組ごとにまとめて解き直す（D-302）。
    /// 画面の剛体も学習も、この同じ解き方を使う。
    /// </remarks>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Hold(in BatchCell<T, TMemory> c, int count, int drives)
    {
        var rows = count * 3 + drives;
        if (rows == 0)
            return;
        if (rows <= BatchSize.DirectFirst && Pairs(c, rows))
        {
            for (var i = 0; i < rows; i++)
                c.WI(c.At.RowMapAt + i, i);
            MakePairs(c, rows);
            if (Balance(c, count, drives, count, false))
                return;
        }
        Repeat(c, count, drives);
        SettleIslands(c, count, drives);
    }

    /// <summary>連立方程式にするには行が多い時や、解けない時に、力積を1つずつ直して求める。</summary>
    /// <remarks>支える力と摩擦を、1点ずつ順に直しながら、すべての点で条件を満たすまで繰り返す（射影ガウス・ザイデル法）。</remarks>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Repeat(in BatchCell<T, TMemory> c, int count, int drives)
    {
        var speeds = c.At.RateAt;
        var shared = false;
        for (var i = 0; i < count; i++)
            shared |= Shares(c, i);
        // 柔らかい解は答えが1つなので、前の刻みの自分の答えから始める。硬い解から始めると、止まっている物でも
        // 毎回、柔らかさの分を行き来して、繰り返しを使い切る。硬い解は、これまでと同じく柔らかい解から始める。
        // 単精度（学習）では、この始め方をすると車の走行で倍精度の答えから 0.2 mm 離れる（原因は未特定）ので、倍精度だけで使う。
        if (shared && TReal.Epsilon < N(1e-10))
            for (var i = 0; i < count; i++)
                for (var k = 0; k < 3; k++)
                    c.W(Contact(c, i) + 15 + k, c.W(Contact(c, i) + 21 + k));
        for (var i = 0; i < count; i++)
            for (var k = 0; k < 3; k++)
                Kick(c, i * 3 + k, c.W(Contact(c, i) + 15 + k), speeds);
        for (var d = 0; d < drives; d++)
            Kick(c, count * 3 + d, c.W(Driven(c, d) + 5), speeds);
        // 車の4つの車輪のように支える点が多いと、硬い物では力の配分が1つに決まらない。わずかに柔らかい時の配分を先に求め、
        // それに最も近い、食い込まない解へ直す。本物の物体が、硬さ → ∞ の極限で落ち着く配分に近い。
        if (shared)
        {
            Sweep(c, count, drives, maxSweeps, true);
            for (var i = 0; i < count; i++)
                for (var k = 0; k < 3; k++)
                    c.W(Contact(c, i) + 21 + k, c.W(Contact(c, i) + 15 + k));
        }
        Sweep(c, count, drives, count == 0 ? maxDrivenSweeps : maxSweeps, false);
    }

    /// <summary>まとめて解く前の力積（Line の 2 番目に置いてある）に戻す。</summary>
    private static void Undo(in BatchCell<T, TMemory> c, int own, int moved, int all)
    {
        var rows = own * 3 + moved;
        for (var i = 0; i < rows; i++)
        {
            var at = Impulse(c, i, own, all);
            var old = c.W(Line(c, rows, 2, i));
            Kick(c, c.WI(c.At.RowMapAt + i), old - c.W(at), c.At.RateAt);
            c.W(at, old);
        }
    }

    /// <summary>まとめて解いた触れた点に、滑っている点があるか。</summary>
    private static bool Slides(in BatchCell<T, TMemory> c, int own)
    {
        for (var n = 0; n < own; n++)
        {
            var at = Contact(c, c.WI(c.At.RowMapAt + n * 3) / 3);
            T push = c.W(at + 15), u = c.W(at + 16), v = c.W(at + 17), limit = c.W(at + 12) * push * N(0.999);
            if (limit > T.Zero && u * u + v * v >= limit * limit)
                return true;
        }
        return false;
    }

    private static int Label(in BatchCell<T, TMemory> c, int b)
    {
        while (c.WI(c.At.IslandAt + b) != b)
            b = c.WI(c.At.IslandAt + b);
        return b;
    }

    /// <summary>
    /// 解き残しを確かめ、残っていればまとめて解く。動く物を介してつながらない点どうしは、力が伝わらないので、組ごとに分けて解く
    /// （床のような動かない物は、組をつながない）。行列が小さくなり、解けていない組だけを解き直せる。
    /// </summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void SettleIslands(in BatchCell<T, TMemory> c, int count, int drives)
    {
        // 同じ木の物は、質量の行列でつながっている。
        for (var b = 0; b < c.At.Bodies; b++)
            c.WI(c.At.IslandAt + b, Start(c, b));
        for (var i = 0; i < count; i++)
        {
            int a = BodyOf(c, c.WI(ContactWhole(c, i))), b = BodyOf(c, c.WI(ContactWhole(c, i) + 1));
            if (!Moves(c, a) || !Moves(c, b))
                continue;
            int first = Label(c, a), second = Label(c, b);
            if (first != second)
                c.WI(c.At.IslandAt + first, second);
        }
        T worst = T.Zero;
        for (var island = 0; island < c.At.Bodies; island++)
        {
            if (Label(c, island) != island)
                continue;
            var (own, moved, shared) = (0, 0, false);
            for (var i = 0; i < count; i++)
            {
                int a = BodyOf(c, c.WI(ContactWhole(c, i))), b = BodyOf(c, c.WI(ContactWhole(c, i) + 1));
                if (Label(c, Moves(c, a) ? a : b) != island)
                    continue;
                for (var k = 0; k < 3; k++)
                    c.WI(c.At.RowMapAt + own * 3 + k, i * 3 + k);
                shared |= Shares(c, i);
                own++;
            }
            for (var d = 0; d < drives; d++)
                if (Label(c, c.WI(DrivenWhole(c, d) + 1)) == island)
                    c.WI(c.At.RowMapAt + own * 3 + moved++, count * 3 + d);
            var rows = own * 3 + moved;
            if (rows == 0)
                continue;
            var left = Remaining(c, own, moved, count);
            if (!(left > T.Zero))
                continue;
            // 滑っている点がある所は、下の理由で直接解いた答えを捨てる。繰り返しの答えで既に滑っていれば、解くだけ無駄になる
            // （車の走行中は、剛体の計算の約6割がこの捨てる答えだった）。行が少なければ安いので、そのまま解いてみる。
            if (!(shared && rows > BatchSize.DirectFirst && Slides(c, own)) && Pairs(c, rows))
            {
                MakePairs(c, rows);
                if (Balance(c, own, moved, count, true))
                {
                    // 関節でつながった物が動かない物に触れる所は、力の配分が1つに決まらない。滑る点があると動きも配分で変わり、
                    // 画面（倍精度）と学習（単精度）で違う答えになるので、その時は直した値をそのまま使う。滑らなければ動きは1つに決まる。
                    if (!(Remaining(c, own, moved, count) > T.Zero) && !(shared && Slides(c, own)))
                        continue;
                    // 解き切れたと確かめられない答えは使わず、直す前の力積に戻す。
                    Undo(c, own, moved, count);
                }
            }
            worst = T.Max(worst, left);
        }
        if (worst > T.Zero)
        {
            c.SI(c.At.CountWhole + Unsettled, c.SI(c.At.CountWhole + Unsettled) + 1);
            c.S(c.At.SumAt + Residue, T.Max(c.S(c.At.SumAt + Residue), worst));
        }
    }

    /// <summary>1つずつ直した後に、速さに残った誤り。力積が作る速さの変化の <see cref="BatchSize.Exact"/> 倍までなら、解けているので 0。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static T Remaining(in BatchCell<T, TMemory> c, int own, int moved, int all)
    {
        var speeds = c.At.RateAt;
        T left = T.Zero, made = T.Zero;
        for (var n = 0; n < own; n++)
        {
            var i = c.WI(c.At.RowMapAt + n * 3) / 3;
            var at = Contact(c, i);
            T mass = c.W(at + 13), old = c.W(at + 15);
            if (!(mass > T.Zero))
                continue;
            var push = T.Max(T.Zero, old - (Rate(c, i * 3, speeds) + c.W(at + 10)) * mass);
            left = T.Max(left, T.Abs(push - old) / mass);
            made = T.Max(made, old / mass);
            var slide = c.W(at + 14);
            if (!(c.W(at + 12) > T.Zero) || !(slide > T.Zero))
                continue;
            T u0 = c.W(at + 16), v0 = c.W(at + 17);
            T u = u0 - Rate(c, i * 3 + 1, speeds) * slide, v = v0 - Rate(c, i * 3 + 2, speeds) * slide;
            T length = TReal.Sqrt(u * u + v * v), limit = c.W(at + 12) * old;
            if (length > limit)
                (u, v) = (u * limit / length, v * limit / length);
            left = T.Max(left, T.Max(T.Abs(u - u0), T.Abs(v - v0)) / slide);
        }
        for (var n = 0; n < moved; n++)
        {
            var d = c.WI(c.At.RowMapAt + own * 3 + n) - all * 3;
            var at = Driven(c, d);
            var mass = c.W(at);
            if (!(mass > T.Zero))
                continue;
            var push = c.W(at + 5);
            left = T.Max(left, T.Abs(Judge(c, d, Rate(c, all * 3 + d, speeds)) - push) / mass);
            made = T.Max(made, T.Abs(push) / mass);
        }
        return left > N(BatchSize.Exact) * made ? left : T.Zero;
    }

    /// <summary>力の配分を先に決める点か。関節でつながった物が、動かない物に触れる所。</summary>
    private static bool Shares(in BatchCell<T, TMemory> c, int i)
    {
        int a = BodyOf(c, c.WI(ContactWhole(c, i))), b = BodyOf(c, c.WI(ContactWhole(c, i) + 1));
        return !Moves(c, b) && Moves(c, a) && Linked(c, a) || !Moves(c, a) && Moves(c, b) && Linked(c, b);
    }

    /// <summary>関節で、何かにつながっているか。</summary>
    private static bool Linked(in BatchCell<T, TMemory> c, int b) => Joint(c, b) >= 0 || c.FI(c.At.BodyWhole + b * bodyWhole + 5) - Start(c, b) > 1;

    /// <summary>触れた点とモーターなどの力積を、順に直しながら、変わらなくなるまで繰り返す。速さは RateAt に持つ。</summary>
    /// <param name="soft">配分を決める点を、力積の大きさに比例してわずかに沈ませるか。</param>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Sweep(in BatchCell<T, TMemory> c, int count, int drives, int most, bool soft)
    {
        var speeds = c.At.RateAt;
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
                var push = Judge(c, d, Rate(c, count * 3 + d, speeds));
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
        for (var i = 0; i < c.At.Ways; i++)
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
    }

    // ---- 移動 ----

    /// <summary>決めた速さに要る力が、モーターの強さを超えた時と、範囲の端を通り過ぎる時に、条件を加えて真を返す。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static bool Overrun(in BatchCell<T, TMemory> c, T time, int count, int drives)
    {
        var again = false;
        for (var b = 0; b < c.At.Bodies; b++)
        {
            if (Joint(c, b) >= 0 && c.WI(Locked(c, Way(c, b))) != 0)
            {
                var push = Needed(c, b, time, count, drives);
                c.W(c.At.NeededAt + b, push);
                if (T.Abs(push) > Available(c, b) * time)
                {
                    Weaken(c, b);
                    again = true;
                }
            }
            for (var side = 0; side < 2; side++)
            {
                var known = !HasEnd(c, b, side);
                for (var d = 0; d < drives && !known; d++)
                    known = c.WI(DrivenWhole(c, d) + 1) == b && c.WI(DrivenWhole(c, d) + 2) == 1 + side;
                if (known)
                    continue;
                var rate = (WayRate(c, b, c.At.FirstRateAt) + WayRate(c, b, c.At.RateAt)) * N(0.5) * (side == 0 ? T.One : -T.One);
                // 端の手前で丸めの分だけ越えるのは、次のステップで直す。
                if (rate * time < -T.Max(Left(c, b, side), T.Zero) - N(0.1) * EndGap(c, b))
                {
                    c.WI(c.At.FlagWhole + b * 2 + side, 1);
                    again = true;
                }
            }
        }
        return again;
    }

    /// <summary>触れる点で出た熱を、場所と一緒に覚える。覚える場所が足りなくなったら、同じ2つの物体の記録にまとめる。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Warm(in BatchCell<T, TMemory> c, int contact, Vec3<T> arm, T heat)
    {
        if (c.At.HeatMost == 0 || heat == T.Zero)
            return;
        var whole = ContactWhole(c, contact);
        int first = c.WI(whole), second = c.WI(whole + 1), a = BodyOf(c, first);
        var count = c.SI(c.At.HeatWhole);
        var slot = count;
        if (count == c.At.HeatMost)
        {
            for (slot = count - 1; slot > 0; slot--)
                if (c.SI(c.At.HeatWhole + 1 + slot * 2) == first && c.SI(c.At.HeatWhole + 2 + slot * 2) == second)
                    break;
            c.S(c.At.HeatAt + slot * 4, c.S(c.At.HeatAt + slot * 4) + heat);
            return;
        }
        c.SI(c.At.HeatWhole, count + 1);
        c.SI(c.At.HeatWhole + 1 + slot * 2, first);
        c.SI(c.At.HeatWhole + 2 + slot * 2, second);
        c.S(c.At.HeatAt + slot * 4, heat);
        c.SV(c.At.HeatAt + slot * 4 + 1, Center(c, a) + Fraction(c, a) + arm);
    }

    /// <summary>決まった力積で動かし、熱と仕事を数え、動いた後の配置で関節の条件を満たす。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Finish(in BatchCell<T, TMemory> c, Vec3<T> gravity, T time, int count, int drives)
    {
        var half = N(0.5);
        T heat = T.Zero, work = T.Zero;
        for (var i = 0; i < count; i++)
        {
            var at = Contact(c, i);
            // 力積がした仕事。すべて摩擦と、弾まない接触で失われる分である。
            var lost = T.Zero;
            for (var k = 0; k < 3; k++)
                lost -= c.W(at + 15 + k) * (Rate(c, i * 3 + k, c.At.FirstRateAt) + Rate(c, i * 3 + k, c.At.RateAt)) * half;
            heat += lost;
            Warm(c, i, c.WV(at), lost);
            Pushed(c, i, c.W(at + 15), c.W(at + 16), c.W(at + 17));
            if (c.At.Tally != 0)
                TallySlip(c, i, c.W(at + 15));
            var old = c.At.OldAt + i * BatchSize.Old;
            c.SV(old, c.WV(at));
            c.S(old + 3, c.W(at + 15));
            c.SV(old + 4, c.WV(Row(c, i * 3 + 1)) * c.W(at + 16) + c.WV(Row(c, i * 3 + 2)) * c.W(at + 17));
            c.S(old + 7, c.W(at + 21));
            c.SV(old + 8, c.WV(Row(c, i * 3 + 1)) * c.W(at + 22) + c.WV(Row(c, i * 3 + 2)) * c.W(at + 23));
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
            for (var i = Way(c, b); i < Way(c, b) + Ways(c, b); i++)
            {
                var mean = (c.W(c.At.FirstRateAt + i) + c.W(c.At.RateAt + i)) * half;
                heat += c.W(c.At.DampAt + i) * mean * mean * time;
                if (c.WI(Locked(c, i)) == 0 && !(HasMotor(c, b) && Motor(c, b) == Pushing))
                    continue;
                var push = c.WI(Locked(c, i)) != 0 ? c.W(c.At.NeededAt + b) : c.O(b, 1) * time;
                work += push * mean;
                Weigh(c, b, push, time);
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
            var done = push * (c.W(at + 1) + Rate(c, count * 3 + d, c.At.RateAt)) * half;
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
        // 空間に浮いた組の、全体の運動量。関節やモーターの力は、組の中で打ち消し合う。
        Carry(c, c.At.RateAt);
        for (var b = 0; b < c.At.Bodies; b = End(c, b))
        {
            if (!Floats(c, b))
                continue;
            var (push, twist) = Total(c, b);
            var (way, at) = (c.At.BiasAt + Way(c, b), c.At.WholeAt + b * 10);
            var mass = c.W(at);
            var center = c.WV(at + 1) + (push - Velocity(c, b) * mass) * (half * time);
            // 速さは真ん中の値の質量の行列で解いたので、始めの値で数えた運動量との差も足し戻す。
            var (moved, turned) = (Unsolved(c, b, Way(c, b)), Unsolved(c, b, Way(c, b) + 3));
            c.WV(c.At.KeptAt + b * 6, push + moved + (c.WV(way) + gravity * mass) * time);
            c.WV(c.At.KeptAt + b * 6 + 3, twist + turned + (c.WV(way + 3) + Vec3<T>.Cross(center, gravity)) * time);
            if (c.At.Charged != 0)
            {
                var (force, moment) = Outside(c, b);
                c.WV(c.At.KeptAt + b * 6, c.WV(c.At.KeptAt + b * 6) + force * time);
                c.WV(c.At.KeptAt + b * 6 + 3, c.WV(c.At.KeptAt + b * 6 + 3) + moment * time);
            }
        }
        Travel(c, gravity, time);
        Pose(c);
        Gather(c);
        Carry(c, c.At.RateAt);
        KeepMomentum(c);
        if (c.At.Air != 0)
            Count(c, time);
    }

    /// <summary>根の3つの自由度（first から）について、真ん中の値と始めの値の質量の行列の差が、速さの変化に掛かる分。</summary>
    private static Vec3<T> Unsolved(in BatchCell<T, TMemory> c, int b, int first) =>
        new(Unsolved1(c, b, first), Unsolved1(c, b, first + 1), Unsolved1(c, b, first + 2));

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static T Unsolved1(in BatchCell<T, TMemory> c, int b, int i)
    {
        var sum = T.Zero;
        for (var j = TreeStart(c, b); j < TreeEnd(c, b); j++)
        {
            var (far, near) = i > j ? (i, j) : (j, i);
            var way = far;
            while (way > near)
                way = Next(c, way);
            if (way != near)
                continue;
            var at = Mass(c, far, near);
            sum += (c.W(at) - c.S(c.At.OldMassAt + (at - c.At.MassAt))) * (c.W(c.At.RateAt + j) - c.W(c.At.FirstRateAt + j));
        }
        return sum;
    }

    private static void TallySlip(in BatchCell<T, TMemory> c, int contact, T push)
    {
        var whole = ContactWhole(c, contact);
        int a = BodyOf(c, c.WI(whole)), b = BodyOf(c, c.WI(whole + 1));
        if (Moves(c, a) == Moves(c, b))
            return;
        var (u, v) = (Rate(c, contact * 3 + 1, c.At.RateAt), Rate(c, contact * 3 + 2, c.At.RateAt));
        var at = c.At.TallyAt + (Moves(c, a) ? a : b) * 3 + 2;
        c.S(at, c.S(at) + push * TReal.Sqrt(u * u + v * v));
    }

    private static void Pushed(in BatchCell<T, TMemory> c, int contact, T push, T u, T v) => Pushed(c, contact, contact, c.WV(Contact(c, contact)), push, u, v);

    /// <summary>触れる点で加えた力積を、両側の物に、重心のまわりのモーメントと合わせて足す。関節が受ける力を求める時に使う。</summary>
    /// <param name="row">向きを置いた行の組の番号。</param>
    /// <param name="arm">力積を加えた点（a の重心から測る）。衝突では、ばねを置いた点。</param>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Pushed(in BatchCell<T, TMemory> c, int contact, int row, Vec3<T> arm, T push, T u, T v)
    {
        var whole = ContactWhole(c, contact);
        int a = BodyOf(c, c.WI(whole)), b = BodyOf(c, c.WI(whole + 1));
        var whole3 = c.WV(Row(c, row * 3)) * push + c.WV(Row(c, row * 3 + 1)) * u + c.WV(Row(c, row * 3 + 2)) * v;
        if (c.At.Tally != 0 && Moves(c, a) != Moves(c, b))
        {
            var at = c.At.TallyAt + (Moves(c, a) ? a : b) * 3;
            c.S(at, c.S(at) + push);
            c.S(at + 1, c.S(at + 1) + TReal.Sqrt(u * u + v * v));
        }
        if (Moves(c, a) != Moves(c, b))
        {
            // 動かない物との力積は、系の外との出入り。
            var given = Moves(c, b) ? whole3 : Zero - whole3;
            var turned = Vec3<T>.Cross(Center(c, a) + Fraction(c, a) + arm, given);
            AddTo(c, Wall, given.X);
            AddTo(c, Wall + 1, given.Y);
            AddTo(c, Wall + 2, given.Z);
            AddTo(c, Wall + 3, turned.X);
            AddTo(c, Wall + 4, turned.Y);
            AddTo(c, Wall + 5, turned.Z);
        }
        if (Moves(c, a))
        {
            var at = c.At.PushAt + a * 6;
            c.WV(at, c.WV(at) - whole3);
            c.WV(at + 3, c.WV(at + 3) - Vec3<T>.Cross(arm, whole3));
        }
        if (Moves(c, b))
        {
            var at = c.At.PushAt + b * 6;
            c.WV(at, c.WV(at) + whole3);
            c.WV(at + 3, c.WV(at + 3) + Vec3<T>.Cross(arm - Between(c, a, b), whole3));
        }
    }

    /// <summary>
    /// 関節が受ける力とトルクの大きさ。関節から先の物の運動量の変化から、重力と触れる点の力積を引いた残りのうち、関節が自由に動く向きを除いた分。
    /// </summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Loads(in BatchCell<T, TMemory> c, Vec3<T> gravity, T time)
    {
        var each = T.One / time;
        for (var b = 0; b < c.At.Bodies; b++)
        {
            var (at, to) = (c.At.MotionAt + b * motion, c.At.PushAt + b * 6);
            var mass = MassOf(c, b);
            c.WV(to, Velocity(c, b) * mass - c.SV(at + 10) - gravity * (mass * time) - c.WV(to));
            c.WV(to + 3, TurnBy(c, b, Angular(c, b)) - c.SV(at + 13) - c.WV(to + 3));
            if (c.At.Charged != 0)
            {
                c.WV(to, c.WV(to) - c.WV(c.At.OutsideAt + b * 6) * time);
                c.WV(to + 3, c.WV(to + 3) - c.WV(c.At.OutsideAt + b * 6 + 3) * time);
            }
        }
        for (var b = c.At.Bodies - 1; b >= 0; b--)
        {
            var (to, root) = (c.At.PushAt + b * 6, Root(c, b));
            var (force, moment) = (c.WV(to), c.WV(to + 3));
            if (Moves(c, root))
            {
                var up = c.At.PushAt + root * 6;
                c.WV(up, c.WV(up) + force);
                c.WV(up + 3, c.WV(up + 3) + moment + Vec3<T>.Cross(Between(c, root, b), force));
            }
            else if (Joint(c, b) >= 0)
            {
                // 空間や動かない物につないだ関節が受ける力積は、系の外との出入り。重心は、進む間の中ほどの位置で代表する。
                var at = Center(c, b) + Fraction(c, b) - Velocity(c, b) * (time * N(0.5));
                var turned = moment + Vec3<T>.Cross(at, force);
                AddTo(c, Wall, force.X);
                AddTo(c, Wall + 1, force.Y);
                AddTo(c, Wall + 2, force.Z);
                AddTo(c, Wall + 3, turned.X);
                AddTo(c, Wall + 4, turned.Y);
                AddTo(c, Wall + 5, turned.Z);
            }
            var kind = Joint(c, b);
            if (kind < 0)
                continue;
            var j = JointAt(c, b);
            var arm = Turn(c, b).Rotate(c.FV(Second(c, b) == b ? j + 3 : j));
            var torque = moment - Vec3<T>.Cross(arm, force);
            var along = Turn(c, root).Rotate(c.FV(j + 6));
            if (kind == ball)
                torque = Zero;
            else if (kind == hinge)
                torque -= along * Vec3<T>.Dot(torque, along);
            else
                force -= along * Vec3<T>.Dot(force, along);
            c.S(c.At.LoadAt + b * 2, Length(force) * each);
            c.S(c.At.LoadAt + b * 2 + 1, Length(torque) * each);
        }
    }

    /// <summary>モーターの力を覚え、強さの上限に近いモーターを、次も反復で解くと決める。</summary>
    private static void Weigh(in BatchCell<T, TMemory> c, int b, T push, T time)
    {
        c.S(DriveAt(c, b) + 2, push / time);
        c.SI(c.At.WeakWhole + b, T.Abs(push) > N(0.95) * Available(c, b) * time ? 1 : 0);
    }

    // ---- 衝突 ----

    /// <summary>衝突の間は、抵抗もモーターも働く時間が無いとして、力積への応え方を求める。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Free(in BatchCell<T, TMemory> c)
    {
        for (var i = 0; i < c.At.Ways; i++)
            c.WI(Locked(c, i), 0);
        Factor(c, T.Zero);
        c.S(c.At.SumAt + BiasTime, T.Zero);
    }

    /// <summary>範囲の端に当たった動きを、跳ね返さずに止める。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void StopAtEnds(in BatchCell<T, TMemory> c)
    {
        var energy = Kinetic(c);
        Free(c);
        var drives = 0;
        for (var b = 0; b < c.At.Bodies; b++)
            for (var side = 0; side < 2; side++)
                if (HasEnd(c, b, side) && Left(c, b, side) <= EndGap(c, b) && (side == 0 ? -T.One : T.One) * WayRate(c, b, c.At.RateAt) > T.Max(N(1e-9), N(64) * TReal.Epsilon))
                    drives = AddDrive(c, drives, endDrive, b, 1 + side, T.Zero, T.Zero);
        for (var d = 0; d < drives; d++)
        {
            SetDrive(c, d, c.WI(DrivenWhole(c, d) + 1), c.WI(DrivenWhole(c, d) + 2) == 2);
            var softness = Softness(c, d, d);
            c.W(Driven(c, d), softness > T.Zero ? T.One / softness : T.Zero);
            c.W(Driven(c, d) + 5, T.Zero);
        }
        for (var sweep = 0; sweep < maxDrivenSweeps; sweep++)
        {
            var settled = true;
            for (var d = 0; d < drives; d++)
            {
                var old = c.W(Driven(c, d) + 5);
                var push = Judge(c, d, Rate(c, d, c.At.RateAt));
                Kick(c, d, push - old, c.At.RateAt);
                settled &= T.Abs(push - old) <= T.Max(N(1e-10), N(16) * TReal.Epsilon) * push;
                c.W(Driven(c, d) + 5, push);
            }
            if (settled)
                break;
        }
        Carry(c, c.At.RateAt);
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
        return Missed(c, from, to, start, count) ? AddCorners(c, start, from, to) : count;
    }

    /// <summary>
    /// 面のばね [start, count) のどれも近づいていないのに、近づく点があるか。傾いて回る物の角だけが相手へ向かう時に起きる。
    /// この時、面のばねは何もしないので、角がいつまでも近づいたままになる。
    /// </summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static bool Missed(in BatchCell<T, TMemory> c, int from, int to, int start, int count)
    {
        for (var i = start; i < count; i++)
            if (-Parting(c, from, c.WV(Spring(c, i)), c.At.SpeedAt) > c.W(Contact(c, from) + 8))
                return false;
        for (var i = from; i < to; i++)
            if (Meeting(c, i))
                return true;
        return false;
    }

    /// <summary>触れていて、衝突として扱う速さで近づいている点か。</summary>
    private static bool Meeting(in BatchCell<T, TMemory> c, int i) =>
        c.W(Contact(c, i) + 6) <= Touch * c.W(Contact(c, i) + 9) && -Parting(c, i, c.At.SpeedAt) > c.W(Contact(c, i) + 8);

    /// <summary>面の代わりに、近づいている角を、点の衝突として押し合わせる。強さの合計は、1点で触れる時と同じ。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static int AddCorners(in BatchCell<T, TMemory> c, int count, int from, int to)
    {
        var meeting = 0;
        for (var i = from; i < to; i++)
            if (Meeting(c, i))
                meeting++;
        for (var i = from; i < to; i++)
            if (Meeting(c, i))
                count = AddSpring(c, count, i, c.WV(Contact(c, i)), N(0.1) * c.W(Contact(c, from) + 9) / N(meeting));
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
        Free(c);
        var hardest = T.Zero;
        for (var i = 0; i < springs; i++)
        {
            var (at, whole) = (Spring(c, i), ContactWhole(c, c.WI(c.At.SpringWhole + i)));
            int p = PartAt(c, c.WI(whole)), q = PartAt(c, c.WI(whole + 1));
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
            var hit = -Rate(c, i * 3, c.At.RateAt);
            for (var side = 0; side < 2; side++)
            {
                var one = BodyOf(c, c.WI(whole + side));
                if (Moves(c, one))
                    c.S(c.At.ImpactAt + one, T.Max(c.S(c.At.ImpactAt + one), hit));
            }
            // 強さの比だけが結果に効くので、最も硬いばねを1とする。
            c.W(at + 3, c.W(at + 3) / hardest);
            // このばねの角振動数の2乗。終わりの判定にも使う。
            c.W(at + 13, c.W(at + 3) * Softness(c, i * 3, i * 3));
            fastest += c.W(at + 13);
            c.W(at + 10, Softness(c, i * 3 + 1, i * 3 + 1));
            c.W(at + 11, Softness(c, i * 3 + 2, i * 3 + 2));
            c.W(at + 12, Softness(c, i * 3 + 1, i * 3 + 2));
        }
        var energy = Kinetic(c);
        // 最も速い振動の、角振動数の2乗の上限から決める。
        var dt = N(0.02) / TReal.Sqrt(fastest);
        var speeds = c.At.RateAt;
        var busy = springs > 0;
        // 今の刻み。効いているばねが柔らかい間は、その速さに合わせて大きくする。
        var h = dt;
        var k = 0;
        for (; k < 100_000 && busy; k++)
        {
            busy = false;
            var active = T.Zero;
            for (var i = 0; i < springs; i++)
            {
                var at = Spring(c, i);
                var closing = -Rate(c, i * 3, speeds);
                var depth = c.W(at + 5) + closing * h;
                // 戻る時の力は e² 倍なので、同じ精度を保てる刻みは、その平方根だけ大きい。
                if (depth > T.Zero || closing > T.Zero)
                    active += c.W(at + 13) * (closing > T.Zero ? T.One : c.W(at + 4));
                c.W(at + 5, depth);
                c.W(at + 6, closing);
                busy |= depth > T.Zero || closing > N(0.25) * c.W(Contact(c, c.WI(c.At.SpringWhole + i)) + 8);
            }
            var idle = busy;
            for (var i = 0; i < springs && busy; i++)
            {
                var at = Spring(c, i);
                var (depth, loading) = (c.W(at + 5), c.W(at + 6) > T.Zero);
                var push = depth > T.Zero ? c.W(at + 3) * depth * h * (loading ? T.One : c.W(at + 4)) : T.Zero;
                // 離れた所からもう一度縮む時は、触れた所から数え直す。
                if (push == T.Zero && (depth > T.Zero || !loading))
                    c.W(at + 5, T.Zero);
                // 近づくばねも、速さを変えるほどの力もなければ、この後は何も変わらない。
                // 反発の無いばねは、離れる速さが 0 になると、縮んだまま残り続ける。
                var least = N(0.25) * c.W(Contact(c, c.WI(c.At.SpringWhole + i)) + 8);
                // 丸めの大きさの近づく速さは、縮んでいる向きとみなさない。
                idle &= c.W(at + 6) <= least * N(1e-6) && push * c.W(at + 13) <= c.W(at + 3) * least * N(1e-6);
                if (push > T.Zero)
                {
                    var (u, v) = KickThenSlip(c, i * 3, push, speeds);
                    c.W(at + 7, c.W(at + 7) + push);
                    var friction = c.W(Contact(c, c.WI(c.At.SpringWhole + i)) + 12);
                    var speed = TReal.Sqrt(u * u + v * v);
                    if (friction > T.Zero && speed > T.Zero)
                    {
                        (u, v) = (u / speed, v / speed);
                        var soft = u * u * c.W(at + 10) + v * v * c.W(at + 11) + N(2) * u * v * c.W(at + 12);
                        var slow = -T.Min(friction * push, speed / soft);
                        KickSlip(c, i * 3, u * slow, v * slow, speeds);
                        c.W(at + 8, c.W(at + 8) + u * slow);
                        c.W(at + 9, c.W(at + 9) + v * slow);
                    }
                }
            }
            busy &= !idle;
            h = active > T.Zero ? T.Max(dt, T.Min(N(20) * dt, N(0.02) / TReal.Sqrt(active))) : dt;
        }
        for (var i = 0; i < springs; i++)
        {
            var at = Spring(c, i);
            var contact = c.WI(c.At.SpringWhole + i);
            // ばねの行は、ばねの番号で置いている。
            Pushed(c, contact, i, c.WV(at), c.W(at + 7), c.W(at + 8), c.W(at + 9));
        }
        Carry(c, c.At.RateAt);
        var left = energy - Kinetic(c);
        AddTo(c, Heat, left);
        if (c.At.HeatMost > 0)
        {
            // 点ごとの分け方は分からないので、受けた力積の大きさで分ける。
            var whole = T.Zero;
            for (var i = 0; i < springs; i++)
                whole += Length(new(c.W(Spring(c, i) + 7), c.W(Spring(c, i) + 8), c.W(Spring(c, i) + 9)));
            for (var i = 0; i < springs && whole > T.Zero; i++)
            {
                var at = Spring(c, i);
                Warm(c, c.WI(c.At.SpringWhole + i), c.WV(at), left * Length(new(c.W(at + 7), c.W(at + 8), c.W(at + 9))) / whole);
            }
        }
        c.SI(c.At.CountWhole + BounceCalls, c.SI(c.At.CountWhole + BounceCalls) + 1);
        c.SI(c.At.CountWhole + BounceSweeps, c.SI(c.At.CountWhole + BounceSweeps) + k);
        if (k >= 100_000 && busy)
            c.SI(c.At.CountWhole + Cut, c.SI(c.At.CountWhole + Cut) + 1);
        if (k > c.SI(c.At.CountWhole + MostBounce))
            c.SI(c.At.CountWhole + MostBounce, k);
    }
}
