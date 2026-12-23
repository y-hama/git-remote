using UniPhys.Core;

namespace UniPhys.Physics.Fields;

/// <summary>重力で引き合う物体。SI 単位。</summary>
/// <param name="Spin">自転の角運動量 [kg m²/s]。</param>
public readonly record struct GravityBody(double Mass, Vector3D Position, Vector3D Velocity, Vector3D Spin = default);

/// <summary>ある点の重力。計量は g₀₀ = −(1 − 2U/c²)、g₀ᵢ = −4Wᵢ/c³、gᵢⱼ = (1 + 2U/c²) δᵢⱼ。</summary>
/// <param name="Potential">ニュートンの重力ポテンシャルの符号を変えた U [m²/s²]。</param>
/// <param name="Drag">重力磁気のポテンシャル W [m³/s³]。動く質量と自転が、まわりの空間を引きずる。</param>
public readonly record struct WeakGravity(double Potential, Vector3D Drag);

/// <summary>
/// 一般相対論の、重力が弱く、光速より十分遅い極限（1次のポストニュートン近似）で、物体の運動を解く。
/// ニュートンの引力に、軌道の向きの回転、自転による空間の引きずり、時計の遅れ、重力波を出して軌道が縮む効果を加える。
/// </summary>
/// <remarks>運動方程式は Einstein–Infeld–Hoffmann。時間は3段のガウス法（6次）で進めるので、エネルギーと角運動量のずれが積もらない。</remarks>
public sealed class PostNewtonianSolver
{
    public const double Gravity = 6.67430e-11;

    private static readonly double root = Math.Sqrt(15);
    private static readonly double[] nodes = [0.5 - root / 10, 0.5, 0.5 + root / 10];
    private static readonly double[] weights = [5.0 / 18, 4.0 / 9, 5.0 / 18];
    private static readonly double[,] stages =
    {
        { 5.0 / 36, 2.0 / 9 - root / 15, 5.0 / 36 - root / 30 },
        { 5.0 / 36 + root / 24, 2.0 / 9, 5.0 / 36 - root / 24 },
        { 5.0 / 36 + root / 30, 2.0 / 9 + root / 15, 5.0 / 36 },
    };

    private readonly GravityBody[] bodies;
    private readonly double[] clocks;
    private readonly double c2;
    private readonly bool radiation;

    /// <param name="lightSpeed">光速 [m/s]。小さくすると、相対論の効果を誇張できる。無限大なら、ニュートンの万有引力になる。</param>
    /// <param name="radiation">重力波を出してエネルギーを失う効果を加えるか。2つずつの組ごとに求める。</param>
    public PostNewtonianSolver(IEnumerable<GravityBody> bodies, double lightSpeed = Electromagnetism.LightSpeed, bool radiation = false)
    {
        this.bodies = [.. bodies];
        clocks = new double[this.bodies.Length];
        (LightSpeed, c2, this.radiation) = (lightSpeed, lightSpeed * lightSpeed, radiation);
    }

    public double LightSpeed { get; }
    public double Time { get; private set; }
    public IReadOnlyList<GravityBody> Bodies => bodies;

    /// <summary>それぞれの物体とともに動く時計の、遠くで止まっている時計に対する遅れ [s]。物体自身の重力の分は含まない。</summary>
    public IReadOnlyList<double> ClockDelays => clocks;

    /// <summary>省いた、次の次数の効果の大きさの目安。重力ポテンシャルか速さの2乗 ÷ c² の、最も大きい所の値。1 に近づくと成り立たない。</summary>
    public double Strength => bodies.Select((b, i) => Math.Max(Vector3D.Dot(b.Velocity, b.Velocity), Around(b.Position, i).Potential) / c2).DefaultIfEmpty(0).Max();

    /// <summary>最も短い周期で回る組が1周する時間 ÷ 2π。</summary>
    public double ShortestTime
    {
        get
        {
            var shortest = double.PositiveInfinity;
            for (var a = 0; a < bodies.Length; a++)
                for (var b = 0; b < a; b++)
                    if (bodies[a].Mass + bodies[b].Mass is > 0 and var mass)
                        shortest = Math.Min(shortest, Math.Sqrt(Math.Pow((bodies[a].Position - bodies[b].Position).Length, 3) / (Gravity * mass)));
            return shortest;
        }
    }

    /// <summary>点 at の重力。</summary>
    /// <param name="skipped">数えない物体の番号。その物体自身がいる所の値を求める時に使う。</param>
    public WeakGravity Around(Vector3D at, int skipped = -1)
    {
        var (potential, drag) = (0.0, Vector3D.Zero);
        for (var i = 0; i < bodies.Length; i++)
            if (i != skipped)
            {
                var r = at - bodies[i].Position;
                var u = Gravity / r.Length;
                potential += u * bodies[i].Mass;
                drag += bodies[i].Velocity * (u * bodies[i].Mass) + Vector3D.Cross(bodies[i].Spin, r) * (u / Vector3D.Dot(r, r) / 2);
            }
        return new(potential, drag);
    }

    /// <summary>点 at を速度 velocity で動く時計が、遠くで止まっている時計の1秒の間に遅れる時間 [s]。</summary>
    public double ClockDelay(Vector3D at, Vector3D velocity, int skipped = -1)
    {
        var (u, w) = Around(at, skipped);
        var v2 = Vector3D.Dot(velocity, velocity);
        // dτ/dt = √(1 − 2U/c² + 2U²/c⁴ − (1 + 2U/c²)v²/c² + 8W·v/c⁴)。1 との差が小さいので、差のまま求める。
        var square = (2 * u + v2) / c2 + (2 * u * v2 - 2 * u * u - 8 * Vector3D.Dot(w, velocity)) / (c2 * c2);
        return square / (1 + Math.Sqrt(1 - square));
    }

    /// <summary>時刻を dt だけ進める。dt は ShortestTime の 0.1 倍以下にする。</summary>
    public void Step(double dt)
    {
        var n = bodies.Length;
        var start = (GravityBody[])bodies.Clone();
        var rates = new Rate[3][];
        rates[0] = rates[1] = rates[2] = Rates();
        // 3つの途中の時刻の変化率を、互いにつり合うまで繰り返し求める。
        var last = double.PositiveInfinity;
        for (var round = 0; round < 50; round++)
        {
            var next = new Rate[3][];
            for (var s = 0; s < 3; s++)
            {
                for (var i = 0; i < n; i++)
                {
                    var (x, v, spin) = (Vector3D.Zero, Vector3D.Zero, Vector3D.Zero);
                    for (var k = 0; k < 3; k++)
                    {
                        x += rates[k][i].Velocity * stages[s, k];
                        v += rates[k][i].Acceleration * stages[s, k];
                        spin += rates[k][i].Torque * stages[s, k];
                    }
                    bodies[i] = start[i] with { Position = start[i].Position + x * dt, Velocity = start[i].Velocity + v * dt, Spin = start[i].Spin + spin * dt };
                }
                next[s] = Rates();
            }
            var moved = 0.0;
            for (var s = 0; s < 3; s++)
                for (var i = 0; i < n; i++)
                    moved = Math.Max(moved, (next[s][i].Acceleration - rates[s][i].Acceleration).Length / Math.Max(next[s][i].Acceleration.Length, 1e-300));
            rates = next;
            // 丸めの大きさまで縮むと、それより小さくはならない。
            if (moved <= 1e-15 || moved < 1e-13 && moved >= last / 2)
                break;
            last = moved;
        }
        for (var i = 0; i < n; i++)
        {
            var (x, v, spin) = (Vector3D.Zero, Vector3D.Zero, Vector3D.Zero);
            for (var k = 0; k < 3; k++)
            {
                x += rates[k][i].Velocity * weights[k];
                v += rates[k][i].Acceleration * weights[k];
                spin += rates[k][i].Torque * weights[k];
                clocks[i] += rates[k][i].Delay * weights[k] * dt;
            }
            bodies[i] = start[i] with { Position = start[i].Position + x * dt, Velocity = start[i].Velocity + v * dt, Spin = start[i].Spin + spin * dt };
        }
        Time += dt;
    }

    private readonly record struct Rate(Vector3D Velocity, Vector3D Acceleration, Vector3D Torque, double Delay);

    private Rate[] Rates()
    {
        var n = bodies.Length;
        var (potential, newton) = (new double[n], new Vector3D[n]);
        for (var a = 0; a < n; a++)
            for (var b = 0; b < n; b++)
                if (a != b)
                {
                    var r = bodies[b].Position - bodies[a].Position;
                    var u = Gravity * bodies[b].Mass / r.Length;
                    potential[a] += u;
                    newton[a] += r * (u / Vector3D.Dot(r, r));
                }
        var result = new Rate[n];
        for (var a = 0; a < n; a++)
        {
            var body = bodies[a];
            if (double.IsPositiveInfinity(c2))
            {
                result[a] = new(body.Velocity, newton[a], Vector3D.Zero, 0);
                continue;
            }
            var (more, turn) = (Vector3D.Zero, Vector3D.Zero);
            var v = body.Velocity;
            for (var b = 0; b < n; b++)
            {
                if (a == b)
                    continue;
                var other = bodies[b];
                var (r, w) = (body.Position - other.Position, v - other.Velocity);
                var distance = r.Length;
                var toward = r * (1 / distance);
                var u = Gravity * other.Mass / distance;
                var along = Vector3D.Dot(toward, other.Velocity);
                var gain = Vector3D.Dot(v, v) + 2 * Vector3D.Dot(other.Velocity, other.Velocity) - 4 * Vector3D.Dot(v, other.Velocity)
                    - 1.5 * along * along - 4 * potential[a] - potential[b] - 0.5 * Vector3D.Dot(r, newton[b]);
                more += toward * (-u / distance * gain) + w * (u / distance * Vector3D.Dot(toward, 4 * v - 3 * other.Velocity)) + newton[b] * (3.5 * u);
                more += SpinForce(body, other, r, w);
                // 自転の軸は、相手のまわりを動くこと（測地歳差）と、相手の自転による引きずりで、向きを変える。
                var spin = Vector3D.Cross(toward, 1.5 * v - 2 * other.Velocity) * (u / distance)
                    + (toward * (3 * Vector3D.Dot(toward, other.Spin)) - other.Spin) * (Gravity / (distance * distance * distance));
                turn += Vector3D.Cross(spin, body.Spin);
                if (radiation)
                    more += Reaction(body.Mass, other.Mass, r, w);
            }
            result[a] = new(v, newton[a] + more * (1 / c2), turn * (1 / c2), ClockDelay(body.Position, v, a));
        }
        return result;
    }

    /// <summary>自転と軌道の間に働く力による加速度 × c²。</summary>
    /// <remarks>ラグランジアン −G/c² Σ S·(r/r³ × m_b(3/2 v_a − 2 v_b)) から出る。相手の自転だけを数えると、空間の引きずり（Lense–Thirring 効果）になる。</remarks>
    private static Vector3D SpinForce(GravityBody body, GravityBody other, Vector3D r, Vector3D w)
    {
        if (body.Spin == Vector3D.Zero && other.Spin == Vector3D.Zero)
            return Vector3D.Zero;
        var square = Vector3D.Dot(r, r);
        var cube = 1 / (square * Math.Sqrt(square));
        Vector3D Slope(Vector3D k) => (k - r * (3 * Vector3D.Dot(r, k) / square)) * cube;
        var change = Slope(w);
        // 質量で割った形にそろえる。どちらかの質量が 0 に近くても、相手の自転から受ける加速度は決まる。
        var own = body.Mass > 0
            ? (Slope(Vector3D.Cross(1.5 * body.Velocity - 2 * other.Velocity, body.Spin)) - 1.5 * Vector3D.Cross(body.Spin, change)) * (other.Mass / body.Mass)
            : Vector3D.Zero;
        // 相手から見た r は逆向きなので、傾きの符号が変わる。
        var theirs = -Slope(Vector3D.Cross(1.5 * other.Velocity - 2 * body.Velocity, other.Spin)) - 2 * Vector3D.Cross(other.Spin, change);
        return (own + theirs) * -Gravity;
    }

    /// <summary>重力波を出すことによる加速度 × c²（2.5次、Damour–Deruelle）。</summary>
    private Vector3D Reaction(double own, double other, Vector3D r, Vector3D w)
    {
        var (distance, mass) = (r.Length, own + other);
        if (own == 0 || other == 0)
            return Vector3D.Zero;
        var (toward, pull, v2) = (r * (1 / distance), Gravity * mass / distance, Vector3D.Dot(w, w));
        var size = 8 * Gravity * Gravity * own * other / (5 * c2 * LightSpeed * distance * distance * distance) * (other / mass);
        return (toward * (Vector3D.Dot(toward, w) * (3 * v2 + 17.0 / 3 * pull)) - w * (v2 + 3 * pull)) * size;
    }

    /// <summary>全体の運動量 [kg m/s] とエネルギー [J]（静止質量の分を除く）。重力波と自転の分は含まない。</summary>
    public (Vector3D Momentum, double Energy) Totals()
    {
        var (momentum, energy) = (Vector3D.Zero, 0.0);
        for (var a = 0; a < bodies.Length; a++)
        {
            var (m, v) = (bodies[a].Mass, bodies[a].Velocity);
            var v2 = Vector3D.Dot(v, v);
            var u = Around(bodies[a].Position, a).Potential;
            energy += m * (v2 / 2 - u / 2 + (3 * v2 * v2 / 8 + 1.5 * v2 * u + u * u / 2) / c2);
            momentum += m * v * (1 + (v2 - u) / (2 * c2));
            for (var b = 0; b < bodies.Length; b++)
                if (b != a)
                {
                    var r = bodies[a].Position - bodies[b].Position;
                    var (n, pull, w) = (r.Normalized(), Gravity * m * bodies[b].Mass / r.Length, bodies[b].Velocity);
                    energy -= pull / (4 * c2) * (7 * Vector3D.Dot(v, w) + Vector3D.Dot(n, v) * Vector3D.Dot(n, w));
                    momentum -= n * (pull * Vector3D.Dot(n, w) / (2 * c2));
                }
        }
        return (momentum, energy);
    }

    /// <summary>重力波が毎秒運び去るエネルギー [W]。質量の分布の偏り（四重極）の、時間の3階微分から求める。</summary>
    public double WavePower()
    {
        var q = Quadrupole(3);
        var sum = 0.0;
        foreach (var part in q)
            sum += part * part;
        return Gravity / (5 * c2 * c2 * LightSpeed) * sum;
    }

    /// <summary>重心から遠く離れた点 at に、光速で届いた重力波のひずみ。進む向きに垂直な2つの軸 (first, second) の、伸び縮み（＋）と、斜めの伸び縮み（×）。</summary>
    /// <remarks>今の運動から出た波が、距離 ÷ 光速だけ後に届いた時の値。</remarks>
    public (double Plus, double Cross) WaveStrain(Vector3D at, Vector3D first)
    {
        var toward = at.Normalized();
        first = (first - toward * Vector3D.Dot(first, toward)).Normalized();
        var second = Vector3D.Cross(toward, first);
        var q = Quadrupole(2);
        double Of(Vector3D a, Vector3D b)
        {
            double[] x = [a.X, a.Y, a.Z], y = [b.X, b.Y, b.Z];
            var sum = 0.0;
            for (var i = 0; i < 3; i++)
                for (var j = 0; j < 3; j++)
                    sum += q[i, j] * x[i] * y[j];
            return sum;
        }
        var size = 2 * Gravity / (c2 * c2 * at.Length);
        return (size * (Of(first, first) - Of(second, second)) / 2, size * Of(first, second));
    }

    /// <summary>質量の四重極モーメント（対角の和を 0 にしたもの）の、時間の2階か3階の微分。</summary>
    private double[,] Quadrupole(int order)
    {
        var n = bodies.Length;
        var (pull, jerk) = (new Vector3D[n], new Vector3D[n]);
        for (var a = 0; a < n; a++)
            for (var b = 0; b < n; b++)
                if (a != b)
                {
                    var (r, w) = (bodies[b].Position - bodies[a].Position, bodies[b].Velocity - bodies[a].Velocity);
                    var square = Vector3D.Dot(r, r);
                    var k = Gravity * bodies[b].Mass / (square * Math.Sqrt(square));
                    pull[a] += r * k;
                    jerk[a] += (w - r * (3 * Vector3D.Dot(r, w) / square)) * k;
                }
        var q = new double[3, 3];
        for (var a = 0; a < n; a++)
        {
            double[] x = [bodies[a].Position.X, bodies[a].Position.Y, bodies[a].Position.Z], v = [bodies[a].Velocity.X, bodies[a].Velocity.Y, bodies[a].Velocity.Z];
            double[] g = [pull[a].X, pull[a].Y, pull[a].Z], j = [jerk[a].X, jerk[a].Y, jerk[a].Z];
            for (var i = 0; i < 3; i++)
                for (var k = 0; k < 3; k++)
                    q[i, k] += bodies[a].Mass * (order == 2 ? 2 * v[i] * v[k] + x[i] * g[k] + g[i] * x[k] : 3 * (v[i] * g[k] + g[i] * v[k]) + x[i] * j[k] + j[i] * x[k]);
        }
        var trace = (q[0, 0] + q[1, 1] + q[2, 2]) / 3;
        for (var i = 0; i < 3; i++)
            q[i, i] -= trace;
        return q;
    }

    /// <summary>今の重力の中を、点 from から向き direction に出た光の道筋を、長さ length だけたどる。</summary>
    /// <returns>着いた点、そこでの向き（長さ1）、遠くの時計で測った、まっすぐな距離を光速で進む時間に対する遅れ [s]。</returns>
    /// <remarks>光が横切る間に、物体は動かないとみなす。重力が弱いので、曲がりは小さい。</remarks>
    public (Vector3D At, Vector3D Direction, double Delay) Light(Vector3D from, Vector3D direction, double length, int steps = 2000)
    {
        // まっすぐな線からのずれだけを積み上げ、大きな数の引き算で桁を失わないようにする。
        direction = direction.Normalized();
        var (offset, tilt, delay, gone) = (Vector3D.Zero, Vector3D.Zero, 0.0, 0.0);
        var nearest = bodies.Length == 0 ? length : 0;
        for (var guard = 0; gone < length && guard < 100 * steps; guard++)
        {
            // 物体に近い所ほど細かく刻む。
            var at = from + direction * gone + offset;
            nearest = bodies.Length == 0 ? length : bodies.Min(b => (at - b.Position).Length);
            var step = Math.Min(Math.Min(length / 20, nearest * 40.0 / steps), length - gone);
            var k1 = Slope(gone, offset, tilt);
            var k2 = Slope(gone + step / 2, offset + k1.Offset * (step / 2), tilt + k1.Tilt * (step / 2));
            var k3 = Slope(gone + step / 2, offset + k2.Offset * (step / 2), tilt + k2.Tilt * (step / 2));
            var k4 = Slope(gone + step, offset + k3.Offset * step, tilt + k3.Tilt * step);
            offset += (k1.Offset + 2 * k2.Offset + 2 * k3.Offset + k4.Offset) * (step / 6);
            tilt += (k1.Tilt + 2 * k2.Tilt + 2 * k3.Tilt + k4.Tilt) * (step / 6);
            delay += (k1.Delay + 2 * k2.Delay + 2 * k3.Delay + k4.Delay) * (step / 6);
            gone += step;
        }
        return (from + direction * length + offset, (direction + tilt).Normalized(), delay);

        // 振動数 ω = c|k|(1 − 2U/c²) + 4W·k/c² が変わらない条件（ハミルトンの方程式）を、進んだ長さで測る。
        (Vector3D Offset, Vector3D Tilt, double Delay) Slope(double gone, Vector3D offset, Vector3D tilt)
        {
            var at = from + direction * gone + offset;
            var way = (direction + tilt).Normalized();
            var (u, w) = Around(at);
            var pull = Vector3D.Zero;
            var c3 = c2 * LightSpeed;
            foreach (var b in bodies)
            {
                var r = at - b.Position;
                var square = Vector3D.Dot(r, r);
                var cube = Gravity / (square * Math.Sqrt(square));
                pull -= r * (2 * b.Mass * cube / c2);
                // −∇(4W·k)/c³。W は動く質量と自転の分の和。
                var twist = Vector3D.Cross(way, b.Spin);
                pull += r * (4 * b.Mass * Vector3D.Dot(b.Velocity, way) * cube / c3) - (twist - r * (3 * Vector3D.Dot(r, twist) / square)) * (2 * cube / c3);
            }
            // 向きに沿う成分は、向きを変えない。
            pull -= way * Vector3D.Dot(way, pull);
            var side = w - way * Vector3D.Dot(way, w);
            return (tilt + side * (4 / c3), pull, (2 * u / c2 - 4 * Vector3D.Dot(w, way) / c3) / LightSpeed);
        }
    }
}
