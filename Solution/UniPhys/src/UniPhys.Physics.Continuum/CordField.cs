using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>ひも1本（SI 単位）。</summary>
/// <param name="Nodes">初めの節点。まっすぐで、力の無い形。</param>
/// <param name="Radius">太さの半分。</param>
public sealed record Cord(Vector3D[] Nodes, double Radius, double Density, double Young, Vector3D Velocity, double Friction);

/// <summary>
/// 伸びと曲げに材質どおりの硬さを持つ、細い弾性体。節点の並びを、速度ベルレ法（エネルギーを保つ陽解法）で進める。
/// 伸びの力は EA × ひずみ、曲げのエネルギーは節点ごとに EI θ² / (2 × 区間の長さ)。ねじりと、ひもどうしの接触は無い。
/// 初めに端が物体の中にあれば、その端は物体に留まる。
/// </summary>
public sealed class CordField : IMatter
{
    /// <summary>円柱を横切る流れの抵抗係数（レイノルズ数が 1000〜200000 の測定値）。</summary>
    private const double Drag = 1.2;

    private sealed class Strand(Cord cord)
    {
        public readonly Cord Cord = cord;
        public readonly Vector3D[] X = [.. cord.Nodes], V = [.. cord.Nodes.Select(_ => cord.Velocity)], F = new Vector3D[cord.Nodes.Length];
        public readonly Vector3D[] Added = new Vector3D[cord.Nodes.Length];
        public readonly double[] Rest = [.. Enumerable.Range(0, cord.Nodes.Length - 1).Select(i => (cord.Nodes[i + 1] - cord.Nodes[i]).Length)];
        public readonly double[] Mass = new double[cord.Nodes.Length];
        /// <summary>端の節点が留まる物体と、物体の座標での位置。留まらなければ物体は −1。</summary>
        public readonly (int Body, Vector3D Local)[] Held = [.. cord.Nodes.Select(_ => (-1, Vector3D.Zero))];
        /// <summary>埋め込まれた端の出口の節点が、触れないでいる物体。無ければ −1。</summary>
        public readonly int[] Leaving = [.. cord.Nodes.Select(_ => -1)];
        public double Stretch, Bend, Squeezed;
    }

    private readonly Strand[] strands;
    /// <summary>相手ごとの、加え続ける加速度。</summary>
    private readonly Dictionary<object, Func<Vector3D, double, Vector3D>> pressed = [];
    private readonly Vector3D gravity, wind;
    private readonly double air, step;
    private readonly IObstacles? obstacles;
    private readonly bool[] still;
    private readonly Vector3D[] impulses, turns;
    private Vector3D momentum, angular;

    /// <param name="air">周りの媒質の密度 [kg/m³]。抵抗と浮力を働かせる。</param>
    /// <param name="still">剛体ごとに、動かない物か。動かない物が受けた力は、系の外との出入りに数える。</param>
    public CordField(IReadOnlyList<Cord> cords, Vector3D gravity, double air, Vector3D wind, IObstacles? obstacles, IReadOnlyList<bool> still, IReadOnlyList<double>? masses = null)
    {
        (this.gravity, this.air, this.wind, this.obstacles) = (gravity, air, wind, obstacles);
        this.still = [.. still];
        (impulses, turns) = (new Vector3D[still.Count], new Vector3D[still.Count]);
        strands = [.. cords.Select(c => new Strand(c))];
        step = double.PositiveInfinity;
        foreach (var s in strands)
        {
            var (c, area) = (s.Cord, Math.PI * s.Cord.Radius * s.Cord.Radius);
            s.Stretch = c.Young * area;
            s.Bend = c.Young * area * c.Radius * c.Radius / 4;
            for (var i = 0; i < s.Rest.Length; i++)
            {
                s.Mass[i] += c.Density * area * s.Rest[i] / 2;
                s.Mass[i + 1] += c.Density * area * s.Rest[i] / 2;
                // 縦波が区間の 0.15 を進む時間。接触の誤差は刻みに比例する（この刻みで、ぶつかるたびに数 %）。曲げの振動は、区間が太さより長ければ、これより遅い。
                step = Math.Min(step, 0.15 * s.Rest[i] / Math.Sqrt(c.Young / c.Density));
            }
            // 端が物体の中にあれば、端から続く、物体の中の部分は、物体に埋め込まれているとする。
            foreach (var (end, way) in new[] { (0, 1), (s.X.Length - 1, -1) })
                for (var body = 0; body < obstacles?.Forms.Count; body++)
                {
                    var state = obstacles.State(body);
                    bool Inside(int i) => NodeContact.Surface(obstacles.Forms[body], state, s.X[i]).Distance < 0;
                    if (!Inside(end))
                        continue;
                    var i = end;
                    for (; i >= 0 && i < s.X.Length && Inside(i); i += way)
                        s.Held[i] = (body, state.Pose.Inverse().Transform(s.X[i]));
                    // 出口のすぐ先は、表面に重なっていても押し返さない。押すと、ひもに無い力がかかり続ける。
                    for (var k = 0; k < (int)Math.Ceiling(2 * s.Cord.Radius / s.Rest[0]) + 1 && i >= 0 && i < s.X.Length; k++, i += way)
                        s.Leaving[i] = body;
                    break;
                }
            Forces(s);
        }
        // 重い物を吊る時、物体を1回進める間に、ひもの力で物体の速度が行き過ぎないようにする。
        var stiffest = strands.SelectMany(s => s.Held.Index().Where(h => h.Item.Body >= 0 && !this.still[h.Item.Body]).Select(h => s.Stretch / s.Rest[0])).DefaultIfEmpty(0).Max();
        Exchange = obstacles is null || this.still.All(x => x) ? double.PositiveInfinity : stiffest > 0 ? Math.Clamp(0.1 * Math.Sqrt(0.05 / stiffest), 2e-5, 2e-4) : 2e-4;
        // 軽い物は、接触のばね数本分の力で、1回のやり取りの間に行き過ぎないようにする。
        if (masses is not null && !double.IsPositiveInfinity(Exchange))
            foreach (var s in strands)
                for (var b = 0; b < masses.Count; b++)
                    if (!this.still[b])
                        Exchange = Math.Clamp(0.05 * step / Firmness * Math.Sqrt(masses[b] / (8 * s.Mass[1])), step, Exchange);
    }

    /// <summary>動く剛体と力をやり取りする間隔の上限 [s]。</summary>
    public double Exchange { get; private set; }
    /// <summary>ひもの時間刻み [s]。</summary>
    public double TimeStep => step;
    /// <summary>摩擦、衝突、空気の抵抗で熱になったエネルギー [J]。</summary>
    public double Heat { get; private set; }
    /// <summary>重力、空気、動かない物から受けた、運動量と原点のまわりの角運動量。</summary>
    public (Vector3D Momentum, Vector3D Angular) Outside => (momentum, angular);
    public bool Failed { get; private set; }

    public int Count => strands.Length;
    public IReadOnlyList<Vector3D> Nodes(int cord) => strands[cord].X;
    public IReadOnlyList<Vector3D> Velocities(int cord) => strands[cord].V;
    public double Radius(int cord) => strands[cord].Cord.Radius;
    /// <summary>端の節点が留まっている剛体。留まっていなければ −1。</summary>
    public (int First, int Last) Held(int cord) => (strands[cord].Held[0].Body, strands[cord].Held[^1].Body);

    public ConservedTotals Totals(int cord)
    {
        var s = strands[cord];
        var (mass, p, l, kinetic, potential, elastic) = (0.0, Vector3D.Zero, Vector3D.Zero, 0.0, 0.0, 0.0);
        for (var i = 0; i < s.X.Length; i++)
        {
            mass += s.Mass[i];
            p += s.V[i] * s.Mass[i];
            l += Vector3D.Cross(s.X[i], s.V[i]) * s.Mass[i];
            kinetic += Vector3D.Dot(s.V[i], s.V[i]) * s.Mass[i] / 2;
            potential -= Vector3D.Dot(gravity, s.X[i]) * s.Mass[i] * Weight(s);
        }
        for (var i = 0; i < s.Rest.Length; i++)
        {
            var strain = (s.X[i + 1] - s.X[i]).Length / s.Rest[i] - 1;
            elastic += s.Stretch * strain * strain * s.Rest[i] / 2;
        }
        for (var i = 1; i < s.Rest.Length; i++)
        {
            var (a, b) = (s.X[i] - s.X[i - 1], s.X[i + 1] - s.X[i]);
            var angle = Math.Atan2(Vector3D.Cross(a, b).Length, Vector3D.Dot(a, b));
            elastic += s.Bend * angle * angle / (s.Rest[i - 1] + s.Rest[i]);
        }
        return new(mass, p, l, kinetic, elastic + s.Squeezed) { Potential = potential };
    }

    /// <summary>重さから浮力を除いた割合。</summary>
    private double Weight(Strand s) => 1 - air / s.Cord.Density;

    /// <summary>time だけ進める。剛体は、<paramref name="advance"/> があれば、力をやり取りする間隔ごとに進める。</summary>
    public void Advance(double time, Action<double>? advance)
    {
        var parts = advance is null || double.IsPositiveInfinity(Exchange) ? 1 : (int)Math.Ceiling(time / Exchange);
        for (var part = 0; part < parts; part++)
        {
            Move(time / parts);
            advance?.Invoke(time / parts);
        }
    }

    public void Advance(double time) => Advance(time, obstacles is null ? null : obstacles.Advance);

    private void Move(double time)
    {
        var states = obstacles is null ? [] : Enumerable.Range(0, obstacles.Forms.Count).Select(obstacles.State).ToArray();
        var count = (int)Math.Ceiling(time / step);
        var h = time / count;
        foreach (var s in strands)
        {
            if (pressed.Count > 0)
                for (var i = 0; i < s.X.Length; i++)
                    s.Added[i] = pressed.Values.Aggregate(Vector3D.Zero, (sum, press) => sum + press(s.X[i], s.Cord.Density));
            for (var n = 0; n < count; n++)
                Substep(s, states, n * h, h);
        }
        for (var b = 0; b < impulses.Length; b++)
        {
            if (impulses[b] != Vector3D.Zero || turns[b] != Vector3D.Zero)
                obstacles!.Push(b, impulses[b], states[b].Pose.Position, turns[b]);
            (impulses[b], turns[b]) = (Vector3D.Zero, Vector3D.Zero);
        }
        Failed |= strands.Any(s => s.X.Any(x => !x.IsFinite));
    }

    /// <summary>剛体 b が点 at で力積を受ける。剛体の角力積は、形の原点のまわりにまとめる。</summary>
    private void Give(int b, ObstacleState[] states, Vector3D impulse, Vector3D at)
    {
        if (still[b])
            return;
        impulses[b] += impulse;
        turns[b] += Vector3D.Cross(at - states[b].Pose.Position, impulse);
    }

    /// <summary>系の外から受けた力積を数える。</summary>
    private void Take(Vector3D impulse, Vector3D at)
    {
        momentum += impulse;
        angular += Vector3D.Cross(at, impulse);
    }

    private void Substep(Strand s, ObstacleState[] states, double since, double h)
    {
        for (var i = 0; i < s.X.Length; i++)
        {
            if (s.Held[i].Body >= 0)
                continue;
            Kick(s, i, h / 2);
            s.X[i] += s.V[i] * h;
        }
        // 留まる端は、物体の点と一緒に動く。
        for (var i = 0; i < s.X.Length; i++)
        {
            var (b, local) = s.Held[i];
            if (b < 0)
                continue;
            var state = states[b];
            var arm = state.Pose.Rotation.Rotate(local);
            var turn = state.Angular * (since + h);
            if (turn.Length > 0)
                arm = QuaternionD.FromAxisAngle(turn, turn.Length).Rotate(arm);
            var next = state.Pose.Position + state.Velocity * (since + h) + arm;
            var velocity = (next - s.X[i]) * (1 / h);
            // 端の節点の運動量の変化と、ひもの力と重さの差を、物体が受け持つ。
            var change = (velocity - s.V[i]) * s.Mass[i];
            var pull = (s.F[i] + gravity * (s.Mass[i] * Weight(s))) * h - change;
            (s.X[i], s.V[i]) = (next, velocity);
            Take(gravity * (s.Mass[i] * Weight(s) * h), next);
            if (still[b])
                Take(-pull, next);
            else
                Give(b, states, pull, next);
        }
        Touch(s, states, since + h, h);
        Forces(s);
        for (var i = 0; i < s.X.Length; i++)
            if (s.Held[i].Body < 0)
                Kick(s, i, h / 2);
        Rub(s, states);
        Resist(s, h);
    }

    private void Kick(Strand s, int i, double h)
    {
        var weight = gravity * (s.Mass[i] * Weight(s));
        s.V[i] += (s.F[i] + weight) * (h / s.Mass[i]) + s.Added[i] * h;
        Take(weight * h + s.Added[i] * (s.Mass[i] * h), s.X[i]);
    }

    private static void Forces(Strand s)
    {
        Array.Clear(s.F);
        for (var i = 0; i < s.Rest.Length; i++)
        {
            var e = s.X[i + 1] - s.X[i];
            var length = e.Length;
            if (length == 0)
                continue;
            var pull = e * (s.Stretch * (length / s.Rest[i] - 1) / length);
            s.F[i] += pull;
            s.F[i + 1] -= pull;
        }
        for (var i = 1; i < s.Rest.Length; i++)
        {
            var (a, b) = (s.X[i] - s.X[i - 1], s.X[i + 1] - s.X[i]);
            var cross = Vector3D.Cross(a, b);
            var (sine, dot) = (cross.Length, Vector3D.Dot(a, b));
            var squared = Vector3D.Dot(a, a) * Vector3D.Dot(b, b);
            if (squared == 0 || sine == 0 && dot < 0)
                continue;
            // θ / |a × b|。まっすぐな時は 1 / (|a||b|) に近づく。
            var k = sine > 1e-9 * Math.Sqrt(squared) ? Math.Atan2(sine, dot) / sine : 1 / Math.Sqrt(squared);
            var stiffness = 2 * s.Bend / (s.Rest[i - 1] + s.Rest[i]) * k / squared;
            var byFirst = (Vector3D.Cross(b, cross) * dot - b * (sine * sine)) * stiffness;
            var bySecond = (Vector3D.Cross(cross, a) * dot - a * (sine * sine)) * stiffness;
            s.F[i - 1] += byFirst;
            s.F[i] += bySecond - byFirst;
            s.F[i + 1] -= bySecond;
        }
    }

    /// <summary>接触のばねの硬さ。節点の質量 × この値の2乗 ÷ 時間刻みの2乗。速度ベルレ法は、2 未満なら安定。</summary>
    private const double Firmness = 0.4;
    /// <summary>接触で失う速さの割合を決める、減衰比。</summary>
    private const double Damping = 0.3;

    /// <summary>
    /// 剛体に重なった所を、硬いばねで押し返し（近づく向きと離れる向きの減衰付き）、クーロン摩擦をかける。反対向きの力積は剛体が受ける。
    /// ばねに蓄えるエネルギーは、ひもの弾性エネルギーに含める。区間の中点でも調べ、角が節点の間をすり抜けないようにする。
    /// </summary>
    private void Touch(Strand s, ObstacleState[] states, double since, double h)
    {
        s.Squeezed = 0;
        for (var b = 0; b < states.Length; b++)
        {
            if (!obstacles!.Present(b))
                continue;
            var form = obstacles.Forms[b];
            var state = states[b] with { Pose = states[b].Pose with { Position = states[b].Pose.Position + states[b].Velocity * since } };
            var reach = form.Radius + s.Cord.Radius + s.Rest[0];
            for (var half = 0; half < 2 * s.X.Length - 1; half++)
            {
                var (i, j) = (half / 2, (half + 1) / 2);
                if (s.Held[i].Body == b || s.Held[j].Body == b || s.Leaving[i] == b || s.Leaving[j] == b)
                    continue;
                var p = (s.X[i] + s.X[j]) * 0.5;
                var from = p - state.Pose.Position;
                if (Vector3D.Dot(from, from) > reach * reach)
                    continue;
                var (distance, normal) = NodeContact.Surface(form, state, p);
                var depth = s.Cord.Radius - distance;
                if (!(depth > 0))
                    continue;
                var mass = (s.Mass[i] + s.Mass[j]) / 2;
                var rate = Firmness / h;
                var spring = mass * rate * rate * depth * h;
                s.Squeezed += mass * rate * rate * depth * depth / 2;
                var impulse = normal * spring;
                Spread(s, i, j, impulse);
                React(b, states, impulse, p);
                touches.Add(new(i, j, b, p, normal, state.Velocity + Vector3D.Cross(state.Angular, from), spring, Math.Sqrt(s.Cord.Friction * form.Contact.Friction)));
            }
        }
    }

    /// <summary>点 p で接触した区間の半分の番号、相手、面の向きと速さ、ばねの力積、摩擦係数。</summary>
    private readonly record struct Contact(int I, int J, int Body, Vector3D Point, Vector3D Normal, Vector3D Surface, double Spring, double Friction);

    private readonly List<Contact> touches = [];

    /// <summary>
    /// 接触の減衰と摩擦を働かせる。刻みの終わりの速さに働かせる。刻みの途中の速さには、ばねと張力の半分が入っておらず、
    /// それを打ち消そうとすると、エネルギーが増える。
    /// </summary>
    private void Rub(Strand s, ObstacleState[] states)
    {
        foreach (var t in touches)
        {
            var (i, j) = (t.I, t.J);
            var mass = (s.Mass[i] + s.Mass[j]) / 2;
            var velocity = (s.V[i] + s.V[j]) * 0.5 - t.Surface;
            var closing = Vector3D.Dot(velocity, t.Normal);
            var damp = Math.Max(-t.Spring, -2 * Damping * mass * Firmness * closing);
            var loss = t.Normal * damp;
            var sliding = velocity - t.Normal * closing;
            var speed = sliding.Length;
            if (speed > 0)
                loss -= sliding * (Math.Min(mass * speed, t.Friction * (t.Spring + damp)) / speed);
            // 減衰と摩擦で減った、物体から見た運動エネルギーを熱にする。
            var before = Kinetic();
            Spread(s, i, j, loss);
            Heat += before - Kinetic();
            React(t.Body, states, loss, t.Point);

            double Kinetic()
            {
                var sum = 0.0;
                for (var k = 0; k < 2; k++)
                {
                    var node = k == 0 ? i : j;
                    var v = s.V[node] - t.Surface;
                    if (s.Held[node].Body < 0)
                        sum += Vector3D.Dot(v, v) * s.Mass[node] / (i == j ? 4 : 2);
                }
                return sum;
            }
        }
        touches.Clear();
    }

    /// <summary>力積を、区間の半分の両側の節点に等しく分ける。</summary>
    private static void Spread(Strand s, int i, int j, Vector3D impulse)
    {
        for (var k = 0; k < 2; k++)
        {
            var node = k == 0 ? i : j;
            if (s.Held[node].Body < 0)
                s.V[node] += impulse * (0.5 / s.Mass[node]);
        }
    }

    /// <summary>節点が受けた力積の反対を、相手に返す。</summary>
    private void React(int body, ObstacleState[] states, Vector3D impulse, Vector3D at)
    {
        if (still[body])
            Take(impulse, at);
        else
            Give(body, states, -impulse, at);
    }

    /// <summary>周りの媒質の、ひもを横切る向きの抵抗。</summary>
    private void Resist(Strand s, double h)
    {
        if (air <= 0)
            return;
        for (var i = 0; i < s.Rest.Length; i++)
        {
            var along = s.X[i + 1] - s.X[i];
            if (along.Length == 0)
                continue;
            along = along.Normalized();
            var relative = (s.V[i] + s.V[i + 1]) * 0.5 - wind;
            var across = relative - along * Vector3D.Dot(relative, along);
            // 速度の2乗に比例する抵抗は、刻みの間を厳密に解くと、行き過ぎない。
            var rate = 0.5 * air * Drag * 2 * s.Cord.Radius * s.Rest[i] * across.Length / (s.Mass[i] + s.Mass[i + 1]);
            var change = across * -(rate * h / (1 + rate * h));
            for (var k = i; k <= i + 1; k++)
            {
                if (s.Held[k].Body >= 0)
                    continue;
                var before = Vector3D.Dot(s.V[k], s.V[k]);
                s.V[k] += change;
                Heat += s.Mass[k] * (before - Vector3D.Dot(s.V[k], s.V[k])) / 2;
                Take(change * s.Mass[k], s.X[k]);
            }
        }
    }

    public IReadOnlyList<MatterPiece> Read() =>
        [.. strands.SelectMany(s => s.X.Index().Select(p => new MatterPiece(p.Item, Math.Cbrt(s.Mass[p.Index] / s.Cord.Density), s.Mass[p.Index] / s.Cord.Density, s.Cord.Density, s.V[p.Index])))];

    public void Kick(IReadOnlyList<Vector3D> changes)
    {
        var k = 0;
        foreach (var s in strands)
            for (var i = 0; i < s.X.Length; i++, k++)
                if (s.Held[i].Body < 0)
                {
                    s.V[i] += changes[k];
                    Take(changes[k] * s.Mass[i], s.X[i]);
                }
    }

    public void Press(object from, Func<Vector3D, double, Vector3D> acceleration) => pressed[from] = acceleration;
}
