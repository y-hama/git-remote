using System.Runtime.CompilerServices;
using ILGPU;

namespace UniPhys.Physics.Continuum;

// 条件で現れる・消える・動く物。ステップの初めに、その物の位置と速度を決め直す。
internal static partial class BatchStep<T, TReal, TMemory>
{
    /// <summary>今は無い物を置く高さ。ここより下の物は、無いとみなせる。</summary>
    private const double parked = -10_000;

    public static void RuleKernel(Index1D world, BatchData<T> d) => Rules(BatchCell<T, TMemory>.Of(d, world), T.Zero);

    /// <summary>相手の位置と速度。相手が空間の点なら、速度は 0。</summary>
    private static void Sought(in BatchCell<T, TMemory> c, int b, int point, out Vec3<T> position, out Vec3<T> velocity)
    {
        if (b < 0 || b >= c.At.Bodies)
        {
            (position, velocity) = (c.FV(point), Zero);
            return;
        }
        var at = c.At.MotionAt + b * motion;
        (position, velocity) = (c.SV(at) + c.SV(at + 3), c.SV(at + 10) * (c.F(c.At.BodyAt + b * body) / MassScale(c, b)));
    }

    private static bool Met(in BatchCell<T, TMemory> c, int when, int target, int point, int limit, T age, Vec3<T> own)
    {
        if (when == (int)RuleWhen.Always)
            return true;
        if (when == (int)RuleWhen.After)
            return age >= c.F(limit + 1);
        Sought(c, target, point, out var seek, out _);
        var to = seek - own;
        var apart = TReal.Sqrt(to.X * to.X + to.Y * to.Y);
        return when == (int)RuleWhen.Near ? apart < c.F(limit) : apart > c.F(limit);
    }

    /// <summary>向き (x, y) の長さを 1 にする。短すぎれば、代わりの向き。</summary>
    private static void Direction(T x, T y, T otherX, T otherY, out T unitX, out T unitY)
    {
        var length = TReal.Sqrt(x * x + y * y);
        var usable = length > N(1e-6);
        unitX = usable ? x / length : otherX;
        unitY = usable ? y / length : otherY;
    }

    /// <summary>time だけ進む前に、きまりのある物の位置と速度を決める。time が 0 なら、今の状態に合わせて置くだけ。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    public static void Rules(in BatchCell<T, TMemory> c, T time)
    {
        for (var r = 0; r < c.At.Rules; r++)
        {
            int whole = c.At.RuleWhole + r * BatchSize.RuleWhole, at = c.At.RuleAt + r * BatchSize.Rule, state = c.At.RuleStateAt + r * BatchSize.RuleState;
            var b = c.FI(whole);
            var from = c.At.MotionAt + b * motion;
            var started = c.S(state) > T.Zero;
            var age = c.S(state + 1);
            var absent = c.S(state + 3) > T.Zero;
            var hold = c.FI(whole + 10) != 0;
            // 止めていない物は、今いる所が自分の場所。
            var follows = !started || !hold && !absent;
            var own = follows ? c.SV(from) + c.SV(from + 3) : c.SV(state + 5);
            var turn = follows ? c.SQ(from + 6) : c.SQ(state + 8);

            var present = true;
            var when = c.FI(whole + 3);
            if (when >= 0)
            {
                var met = Met(c, when, c.FI(whole + 1), at, at + 3, age, own);
                var latched = c.S(state + 2) > T.Zero;
                if (met && c.FI(whole + 5) != 0)
                {
                    c.S(state + 2, T.One);
                    latched = true;
                }
                present = c.FI(whole + 4) != 0 ? !(met || latched) : met || latched;
            }

            var timed = c.FI(whole + 11) != 0;
            if (timed)
                present = present && age >= c.F(at + 17) && age < c.F(at + 18);
            // 時刻で出入りするだけの物は、無い間、速さと回転を覚えておき、現れる時にそこから続ける。
            var freezes = timed && c.FI(whole + 6) < 0 && !hold;
            if (freezes && !absent && (!present || !started))
            {
                c.SV(state + 19, c.SV(from + 10));
                c.SV(state + 22, c.SV(from + 13));
            }

            var velocity = Zero;
            var moveWhen = c.FI(whole + 6);
            if (moveWhen >= 0)
                velocity = Move(c, whole, at, state, moveWhen, started, present, time, age, ref own, ref turn);

            if (!present || hold || absent)
            {
                // 置き直す前後の差を、外との出入りに数える。置き直され続ける物の分は、止めていない物の出入りと分ける。
                var into = hold ? Applied : Entered;
                if (!absent)
                    Count(c, into, b, -T.One);
                if (!present)
                    Pin(c, b, new(N(100 * r), T.Zero, N(parked)), turn, Zero);
                else
                {
                    // この後の計算で time の間進むので、その分だけ手前に置く。
                    Pin(c, b, own - velocity * time, turn, velocity);
                    if (freezes && absent)
                    {
                        c.SV(from + 10, c.SV(state + 19));
                        c.SV(from + 13, c.SV(state + 22));
                        // 速さは、次のステップで運動量から求め直す。
                        c.SI(c.At.CountWhole + Fresh, 1);
                        Forget(c);
                    }
                    Count(c, into, b, T.One);
                }
            }
            c.S(state, T.One);
            c.S(state + 1, age + time);
            c.S(state + 3, present ? T.Zero : T.One);
            c.SV(state + 5, own);
            c.SQ(state + 8, turn);
        }
    }

    /// <summary>「条件で動く」きまりで、own と turn を time の分だけ進め、速度を返す。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static Vec3<T> Move(in BatchCell<T, TMemory> c, int whole, int at, int state, int when, bool started, bool present, T time, T age, ref Vec3<T> own, ref Quat<T> turn)
    {
        int target = c.FI(whole + 2), point = at + 14, action = c.FI(whole + 7), side = c.FI(whole + 8);
        Sought(c, target, point, out var seek, out var speed);
        T dx = own.X - seek.X, dy = own.Y - seek.Y;
        if (!started)
        {
            Direction(dx, dy, -T.One, T.Zero, out var hx, out var hy);
            c.S(state + 12, dx);
            c.S(state + 13, dy);
            c.S(state + 14, T.Zero);
            c.S(state + 15, T.Zero);
            c.S(state + 16, hx);
            c.S(state + 17, hy);
            c.S(state + 18, TReal.Sqrt(dx * dx + dy * dy));
        }
        if (!(time > T.Zero) || !present || !Met(c, when, target, point, at + 5, age, own))
            return Zero;
        var to = own;
        if (action == (int)RuleAction.Point)
            to = new(c.F(at + 8), c.F(at + 9), c.F(at + 10));
        else if (action == (int)RuleAction.Follow)
            to = new(seek.X + c.S(state + 12), seek.Y + c.S(state + 13), own.Z);
        else
        {
            // 相手の速度、いる向き、距離を、順になめらかに追う。向きは相手のまわりを回って変わる。
            var share = time / (c.F(at + 11) + time);
            T vx = c.S(state + 14) + (speed.X - c.S(state + 14)) * share, vy = c.S(state + 15) + (speed.Y - c.S(state + 15)) * share;
            c.S(state + 14, vx);
            c.S(state + 15, vy);
            T ux = c.S(state + 16), uy = c.S(state + 17), wx = ux, wy = uy;
            if (side != (int)RuleSide.Current && vx * vx + vy * vy > N(0.01))
            {
                Direction(vx, vy, ux, uy, out wx, out wy);
                if (side == (int)RuleSide.Behind)
                {
                    wx = -wx;
                    wy = -wy;
                }
            }
            // 真後ろへは、横を回って向かう。
            if (wx * ux + wy * uy < N(-0.99))
            {
                wx = -uy;
                wy = ux;
            }
            Direction(ux + (wx - ux) * share, uy + (wy - uy) * share, ux, uy, out var nx, out var ny);
            var reach = c.S(state + 18) + (c.F(at + 7) - c.S(state + 18)) * share;
            c.S(state + 16, nx);
            c.S(state + 17, ny);
            c.S(state + 18, reach);
            to = new(seek.X + nx * reach, seek.Y + ny * reach, own.Z);
        }
        var step = to - own;
        var length = Length(step);
        var most = c.F(at + 12) * time;
        if (most > T.Zero && length > most)
            step = step * (most / length);
        // 一瞬で遠くへ移る時の速さは、当たった物を飛ばさないように、伝えない。
        var velocity = most > T.Zero || action != (int)RuleAction.Point ? step * (T.One / time) : Zero;
        own = own + step;
        if (c.FI(whole + 9) != 0)
        {
            Direction(seek.X - own.X, seek.Y - own.Y, T.One, T.Zero, out var fx, out var fy);
            T half = TReal.Sqrt(T.Max(T.Zero, (T.One - fx) * N(0.5))), rest = TReal.Sqrt(T.Max(T.Zero, (T.One + fx) * N(0.5)));
            turn = new(T.Zero, T.Zero, fy < T.Zero ? -half : half, rest);
        }
        return velocity;
    }

    /// <summary>
    /// 物 b の今の量を、sign を掛けて into に足す。順に、質量、運動量3、原点のまわりの角運動量3、運動エネルギー、質量×位置3（重力の位置エネルギーは、ここから求める）。
    /// </summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Count(in BatchCell<T, TMemory> c, int into, int b, T sign)
    {
        var from = c.At.MotionAt + b * motion;
        var rate = c.At.KeptRateAt + Way(c, b);
        var mass = MassOf(c, b);
        var position = c.SV(from) + c.SV(from + 3);
        Vec3<T> momentum = c.SV(from + 10), spin = c.SV(from + 13);
        var turned = Vec3<T>.Cross(position, momentum) + spin;
        var energy = (Vec3<T>.Dot(momentum, momentum) / mass + Vec3<T>.Dot(spin, c.SV(rate + 3))) * N(0.5);
        AddTo(c, into, sign * mass);
        AddTo(c, into + 1, sign * momentum.X);
        AddTo(c, into + 2, sign * momentum.Y);
        AddTo(c, into + 3, sign * momentum.Z);
        AddTo(c, into + 4, sign * turned.X);
        AddTo(c, into + 5, sign * turned.Y);
        AddTo(c, into + 6, sign * turned.Z);
        AddTo(c, into + 7, sign * energy);
        AddTo(c, into + 8, sign * mass * position.X);
        AddTo(c, into + 9, sign * mass * position.Y);
        AddTo(c, into + 10, sign * mass * position.Z);
    }

    /// <summary>外から速さを書き換えた時は、付加質量の運動量を次の刻みで求め直す。その変化は力にしない。</summary>
    private static void Forget(in BatchCell<T, TMemory> c)
    {
        if (c.At.Water == 0)
            return;
        for (var p = 0; p < c.At.Parts; p++)
            c.S(c.At.CarriedAt + p * BatchSize.Carried + 6, T.Zero);
    }

    /// <summary>関節の無い物 b の、位置、向き、速度を決める。</summary>
    private static void Pin(in BatchCell<T, TMemory> c, int b, Vec3<T> position, Quat<T> turn, Vec3<T> velocity)
    {
        var from = c.At.MotionAt + b * motion;
        c.SV(from, position);
        c.SV(from + 3, Zero);
        c.SQ(from + 6, turn);
        Forget(c);
        c.SV(from + 10, velocity * MassOf(c, b));
        c.SV(from + 13, Zero);
        var rate = c.At.KeptRateAt + Way(c, b);
        c.SV(rate, velocity);
        c.SV(rate + 3, Zero);
    }
}
