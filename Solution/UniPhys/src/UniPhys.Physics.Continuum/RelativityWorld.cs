using System.Collections.Immutable;
using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>
/// 光速に近い速さで動く物体のシーン。物体は、特殊相対論のとおりに運動量を保って進み、その時計は遅れて進む。
/// 物体の形は、物体と一緒に動く人から見て変わらない。止まっている人から見ると、動く向きに縮む。
/// </summary>
public sealed class RelativityWorld : IWorld
{
    /// <summary>これより速い物体があれば、ニュートン力学では正しく解けない（光速に対する割合）。</summary>
    public const double Bound = 0.01;
    /// <summary>最も薄い物体の厚さの半分を進む間の、ステップの数。</summary>
    private const int fineness = 8;
    /// <summary>加速する物体の過去を直線の動きに分ける時の、直線からのずれの上限（最も薄い所の厚さの半分に対する割合）と、分ける数の上限。</summary>
    private const double bend = 0.005;
    private const int most = 64;
    /// <summary>1ステップで解く衝突の上限。</summary>
    private const int busiest = 1000;
    private const double light = 299_792_458;

    private readonly Body[] bodies;
    private readonly double gravity;
    private readonly bool soft, warm, rough;
    private readonly Vector3D momentum;
    private readonly double energy;
    private long steps;
    private int collisions;
    private (long Step, WorldView View)? seen;

    public static bool Fits(Scene scene) => scene.Scale == SceneScale.Normal && scene.Nodes.Values.OfType<SceneObject>().Any(n => Moves(n) && (n.Trait(TraitKeys.Dynamics)!.Vector("velocity").Length > Bound * light || n.Trait(TraitKeys.Dynamics)!.Vector("thrust") != Vector3D.Zero));

    private static bool Moves(SceneObject node) => node.Trait(TraitKeys.Shape) is not null && node.Trait(TraitKeys.Dynamics) is { } d && d.Text("model") != "fixed";

    /// <exception cref="WorldException">速さが光速以上か、一緒に解けない物がある。</exception>
    public RelativityWorld(Scene scene, Func<string, Mesh?> meshes)
    {
        gravity = scene.Gravity.Length;
        bodies = [.. scene.InTreeOrder().OfType<SceneObject>().Select(n => (Node: n, Pose: scene.WorldPose(n.Id))).Select(n => (n.Node, n.Pose, Shape: BodyShape.Of(n.Node, n.Pose, meshes))).Where(n => n.Shape is not null && n.Node.Trait(TraitKeys.Dynamics) is not null).Select(n =>
        {
            var dynamics = n.Node.Trait(TraitKeys.Dynamics)!;
            WorldException Fail(string key, string ja, string en) => new(new(n.Node.Id, key, new($"「{n.Node.Name}」{ja}", $"\"{n.Node.Name}\" {en}")));
            var moves = Moves(n.Node);
            var (velocity, spin, thrust) = moves ? (dynamics.Vector("velocity"), dynamics.Vector("angularVelocity"), dynamics.Vector("thrust")) : default;
            if (velocity.Length >= light)
                throw Fail("dynamics.velocity", "の初速度を、光速（299,792,458 m/s）より小さくしてください", "must move below the speed of light (299,792,458 m/s)");
            if (dynamics.Text("model") == "fluid")
                throw Fail("dynamics.model", "を計算できません。光速に近い物体のあるシーンでは、流体はまだ動かせません", "cannot be computed; fluids cannot be combined with bodies near the speed of light yet");
            if (moves && scene.UnifiedRoot(n.Node.Id) is not null)
                throw Fail("dynamics.velocity", "を計算できません。光速に近い物体のあるシーンでは、「一体」のグループはまだ動かせません", "cannot be computed; unified groups cannot be combined with bodies near the speed of light yet");
            if (thrust != Vector3D.Zero && gravity > 1e-3 * thrust.Length)
                throw Fail("dynamics.thrust", "を計算できません。推力は重力を省いて解くので、重力の 1000 倍より大きくするか、重力を 0 にしてください", "cannot be computed; thrust is solved without gravity, so make it over 1000 times stronger or set gravity to 0");
            var reach = (n.Shape!.Max - n.Shape.Min).Length / 2;
            if (spin.Length * reach > Bound * light)
                throw Fail("dynamics.angularVelocity", "の回転が速すぎます。縁の速さが光速の 1% を超えると、形が変わらない物体として扱えません", "spins too fast; a rim above 1% of the speed of light cannot stay rigid");
            // 触れたかどうかは、表面の点が相手の中に入るかで調べる。
            var skin = BodySurface.Of(n.Node, n.Pose, meshes, n.Shape.HalfThickness);
            return new Body(n.Node, n.Pose, n.Shape, skin.Vertices, moves, dynamics.Real("density") * skin.Volume(), spin, dynamics.Real("restitution"), (1 - dynamics.Real("poisson") * dynamics.Real("poisson")) / dynamics.Real("young"), velocity * (1 / light), thrust * (1 / light));
        })];
        // 力を受けると速さが変わるが、それをまだ解けない。
        if (scene.InTreeOrder().OfType<SceneObject>().FirstOrDefault(n => n.Trait(TraitKeys.Gas) is not null || n.Trait(TraitKeys.Electromagnetism) is not null) is { } other)
            throw new WorldException(new(other.Id, null, new($"「{other.Name}」を計算できません。光速に近い物体のあるシーンでは、気体と電磁気はまだ扱えません", $"\"{other.Name}\" cannot be computed; gases and electromagnetism cannot be combined with bodies near the speed of light yet")));
        warm = bodies.Any(b => b.Node.Trait(TraitKeys.Heat) is not null);
        soft = bodies.Any(b => b.Moves && b.Node.Trait(TraitKeys.Dynamics)!.Text("model") is "elastic" or "auto");
        rough = bodies.Any(b => b.Moves && b.Node.Trait(TraitKeys.Dynamics)!.Real("friction") > 0);
        var fastest = bodies.Any(b => b.Last.Thrust != Vector3D.Zero) ? light : bodies.Max(b => b.Last.Beta(0).Length) * light;
        TimeStep = bodies.Min(b => b.Shape.HalfThickness / b.Last.Gamma(0)) / fastest / fineness;
        momentum = Momentum(0);
        energy = bodies.Sum(b => b.Kinetic(b.Last, 0));
        Halt = Touching(0);
    }

    public double TimeStep { get; }
    public LocalizedText? Halt { get; private set; }

    private double Time => steps * TimeStep;

    public void Dispose()
    {
    }

    public void Step()
    {
        if (Halt is not null)
            return;
        steps++;
        Collide(Time);
        Halt ??= Touching(Time);
    }

    /// <summary>時刻 t までに球が触れる衝突を、早い順に解く。</summary>
    private void Collide(double t)
    {
        for (var n = 0; n < busiest; n++)
        {
            Collision? first = null;
            for (var a = 0; a < bodies.Length; a++)
                for (var b = 0; b < bodies.Length; b++)
                    if (bodies[a].Ball is not null && bodies[a].Moves && (bodies[b].Ball is not null && bodies[b].Moves ? b > a : bodies[b].Wall)
                        && (bodies[b].Moves ? Collision.OfBalls(bodies[a], bodies[b], t) : Collision.WithWall(bodies[a], bodies[b], t, TimeStep)) is { } found && found.Time <= t && (first is null || found.Time < first.Time))
                        first = found;
            if (first is null)
                return;
            first.Solve();
            collisions++;
        }
        Halt = new("衝突の回数が多すぎて、計算を続けられません", "Too many collisions to continue");
    }

    /// <summary>時刻 t に触れた、球でない2つの物体があれば、続けられない理由を返す。</summary>
    private LocalizedText? Touching(double t)
    {
        for (var a = 0; a < bodies.Length; a++)
            for (var b = 0; b < a; b++)
            {
                var (x, y) = (bodies[a], bodies[b]);
                if (!x.Moves && !y.Moves || x.Ball is not null && (y.Ball is not null || y.Wall) || y.Ball is not null && x.Wall || (x.At(t) - y.At(t)).Length > ((x.Shape.Max - x.Shape.Min).Length + (y.Shape.Max - y.Shape.Min).Length) / 2)
                    continue;
                if (x.Skin.Any(p => y.Shape.Contains(y.ToRest(x.ToWorld(p, t), t))) || y.Skin.Any(p => x.Shape.Contains(x.ToRest(y.ToWorld(p, t), t))))
                    return new($"「{y.Node.Name}」と「{x.Node.Name}」がぶつかりました。光速に近い物体の衝突は、球どうしと、球と動かない物だけを計算できます", $"\"{y.Node.Name}\" and \"{x.Node.Name}\" collided; near the speed of light, only collisions between spheres and of spheres with fixed bodies can be computed");
            }
        return null;
    }

    /// <summary>運動量の和から、推力と動かない物が与えた分を引いたもの。最後の衝突の後の動きで数える。</summary>
    private Vector3D Momentum(double t) => bodies.Where(b => b.Moves).Aggregate(Vector3D.Zero, (sum, b) => sum + b.Last.Momentum(t) - b.Given - b.Last.Thrust * (b.Last.Mass * light * (t - b.Last.Start)));

    public WorldView Look()
    {
        if (seen is { } s && s.Step == steps)
            return s.View;
        var t = Time;
        var moving = bodies.Where(b => b.Moves).ToArray();
        var heat = moving.Sum(b => (b.Last.Mass - b.Mass) * light * light);
        var kinetic = moving.Sum(b => b.Kinetic(b.Last, t));
        var work = moving.Sum(b => b.Work + Body.Push(b.Last, t));
        var scale = Math.Max(energy, kinetic + heat);
        var size = moving.Sum(b => b.Last.Momentum(t).Length) + momentum.Length;
        var view = new WorldView(
            moving.ToImmutableDictionary(b => b.Node.Id, b => b.Place(t)),
            moving.ToImmutableDictionary(b => b.Node.Id, b =>
            {
                var leg = b.On(t);
                return new BodyReport(leg.Beta(t) * light, b.Spin * (1 / leg.Gamma(t)), leg.Mass, b.Kinetic(leg, t), 0) { Clock = (leg.Clock(t), leg.Gamma(t)), Past = b.Past(t) };
            }),
            new(kinetic, 0, 0, size > 0 ? (Momentum(t) - momentum).Length / size : 0, 0, scale > 0 ? Math.Abs(kinetic + heat - work - energy) / scale : 0, 0, Heat: heat))
        {
            Approximations = [.. Approximations(t)],
            Interval = TimeStep,
        };
        seen = (steps, view);
        return view;
    }

    private IEnumerable<Approximation> Approximations(double t)
    {
        var fastest = bodies.Max(b => b.On(t).Beta(t).Length);
        var pushed = bodies.Where(b => b.Last.Thrust != Vector3D.Zero).ToArray();
        yield return new(new("光速に近い物体", "Bodies near the speed of light"), new($"特殊相対論。最も速い物体は光速の {fastest:0.####} 倍", $"Special relativity; the fastest moves at {fastest:0.####} of the speed of light"), new("力が働かない間は厳密", "Exact while no force acts"));
        yield return new(new("見え方", "Appearance"), new("光が届くまでの遅れ、長さの縮み、ドップラー効果を含めて描く。照明の光は 6504 K の黒体、色は赤・緑・青の帯で表す", "Drawn with light delay, length contraction and the Doppler effect; lamps are 6504 K black bodies and colors are three bands"), new("目に見えない波長の色は分からない", "Colors outside the visible range are unknown"));
        yield return new(new("重力", "Gravity"), new("省く", "Neglected"), new("重力 ÷ 推力か、重力で変わる速さ ÷ 最も速い物体の速さ", "Gravity ÷ thrust, or speed gained from gravity ÷ fastest speed"), pushed.Length > 0 ? gravity / pushed.Min(b => b.Last.Thrust.Length * light) : gravity * t / (fastest * light), 1e-3);
        if (pushed.Length > 0)
            yield return new(new("推力で押される物体", "Bodies under thrust"), new("全体が同じ加速をし、押す向きの長さは速さに合わせて縮むとみなす", "The whole body accelerates alike and contracts with its speed"), new("推力による加速度 × 物体の大きさ ÷ 光速の2乗", "Acceleration × size ÷ speed of light squared"),
                pushed.Max(b => b.Last.Thrust.Length * (b.Shape.Max - b.Shape.Min).Length / light), 0.1);
        if (collisions > 0)
            yield return new(new("衝突", "Collisions"), new("触れた瞬間に、全体の速さが変わるとみなす。失った運動エネルギーは、重さに比例して熱（質量の増加）に分ける", "The whole body changes speed at the moment of contact; lost kinetic energy becomes heat (added mass) in proportion to mass"), new("運動量とエネルギーは厳密に保つ。実際には、変化は音速より速くは伝わらず、物体は砕ける", "Momentum and energy are conserved exactly; real bodies would shatter, since the change cannot spread faster than sound"));
        if (collisions > 0 && rough)
            yield return new(new("衝突の摩擦", "Friction in collisions"), new("省く。回転は変わらない", "Neglected; spins do not change"), new("摩擦のある速い衝突の法則は知られていない", "No friction law is known for such fast collisions"));
        if (soft)
            yield return new(new("物体の変形", "Deformation"), new("形は変わらないとみなす", "The shapes do not change"), new("ぶつかるまでは力が働かない", "No force acts before a collision"));
        if (warm)
            yield return new(new("熱", "Heat"), new("省く。温度は変わらないとみなす", "Neglected; temperatures stay the same"), new("物体が通り過ぎる間に、熱はほとんど伝わらない", "Heat hardly moves while a body passes by"));
    }

    /// <summary>衝突から次の衝突までの動き。推力があれば、一定の力で押され続ける。長さは、光が1秒に進む長さを1とする。</summary>
    /// <param name="Start">始まりの時刻。</param>
    /// <param name="From">その時の中心。</param>
    /// <param name="Rate">その時の γβ。</param>
    /// <param name="Thrust">力 ÷ 質量 ÷ 光速。</param>
    /// <param name="Aged">その時の、物体の時計。</param>
    private sealed record Leg(double Start, Vector3D From, Vector3D Rate, Vector3D Thrust, double Mass, double Aged)
    {
        private Vector3D RateAt(double t) => Rate + Thrust * (t - Start);
        public double Gamma(double t) => RateAt(t) is var u ? Math.Sqrt(1 + Vector3D.Dot(u, u)) : 0;
        public Vector3D Beta(double t) => RateAt(t) * (1 / Gamma(t));
        public Vector3D Momentum(double t) => RateAt(t) * (Mass * light);

        public double Clock(double t) => Aged + Split(t).Aged;

        public Vector3D At(double t)
        {
            var (aged, grown) = Split(t);
            if (Thrust == Vector3D.Zero)
                return From + Rate * aged;
            var push = Thrust.Length;
            var along = Thrust * (1 / push);
            return From + along * (grown / push) + (Rate - along * Vector3D.Dot(Rate, along)) * aged;
        }

        /// <summary>始まりからの、物体の時計の進みと、γ の増えた量。</summary>
        private (double Aged, double Grown) Split(double t)
        {
            var push = Thrust.Length;
            if (push == 0)
                return ((t - Start) / Gamma(Start), 0);
            var (first, change) = (Vector3D.Dot(Rate, Thrust) / push, push * (t - Start));
            var across = Math.Sqrt(Math.Max(1, 1 + Vector3D.Dot(Rate, Rate) - first * first));
            var (g, h) = (Gamma(Start), Gamma(t));
            // asinh の差を、桁落ちしない形にしたもの。
            var spread = (first + (first + change)) * change;
            var difference = first * (first + change) > 0 ? spread / ((first + change) * g + first * h) : ((first + change) * g - first * h) / (across * across);
            return (Math.Asinh(difference) / push, spread / (g + h));
        }
    }

    private sealed class Body(SceneObject node, Pose start, BodyShape shape, Vector3D[] skin, bool moves, double mass, Vector3D spin, double restitution, double give, Vector3D beta, Vector3D thrust)
    {
        private readonly List<Leg> legs = [new(0, shape.Center * (1 / light), beta * (1 / Math.Sqrt(1 - Vector3D.Dot(beta, beta))), thrust, mass, 0)];

        public SceneObject Node => node;
        public BodyShape Shape => shape;
        public Vector3D[] Skin => skin;
        public bool Moves => moves;
        /// <summary>始めの質量。衝突の熱で増える前のもの。</summary>
        public double Mass => mass;
        public Vector3D Spin => spin;
        public double Restitution => restitution;
        /// <summary>ぶつかった時のへこみやすさ。弾まない衝突で、どちらの反発係数を重く見るかに使う。</summary>
        public double Give => give;
        /// <summary>球なら、半径（光が1秒に進む長さを1とする）。</summary>
        public double? Ball { get; } = shape.Exact is { } e && e.Shape.Form.Kind == SolidKind.Sphere ? (shape.Max.X - shape.Min.X) / 2 / light : null;
        /// <summary>球がぶつかれる、動かない物か。</summary>
        public bool Wall => !moves && shape.Exact is not null;
        /// <summary>前の区間までに、推力と動かない物が与えた運動量と、推力がした仕事。</summary>
        public Vector3D Given { get; private set; }
        public double Work { get; private set; }
        public Leg Last => legs[^1];

        public Leg On(double t)
        {
            var i = legs.Count - 1;
            while (i > 0 && legs[i].Start > t)
                i--;
            return legs[i];
        }

        /// <summary>時刻 t の中心 [m]。</summary>
        public Vector3D At(double t) => On(t).At(t) * light;

        /// <summary>γ − 1 は、遅い物体で桁落ちしないように求める。</summary>
        public double Kinetic(Leg leg, double t) => leg.Gamma(t) is var g && leg.Beta(t) is var b ? leg.Mass * light * light * Vector3D.Dot(b, b) * g * g / (g + 1) : 0;

        /// <summary>区間の始めから時刻 t までに、推力がした仕事（力 × 進んだ長さ）。</summary>
        public static double Push(Leg leg, double t) => leg.Mass * light * light * Vector3D.Dot(leg.Thrust, leg.At(t) - leg.From);

        /// <summary>時刻 t に、速さを rate（γβ）、質量を mass に変える。</summary>
        /// <param name="push">動かない物が与えた運動量。</param>
        public void Turn(double t, Vector3D rate, double mass, Vector3D push)
        {
            var last = Last;
            t = Math.Max(t, last.Start);
            Given += last.Thrust * (last.Mass * light * (t - last.Start)) + push;
            Work += Push(last, t);
            // 力が同じなら、加速度は質量に反比例する。
            legs.Add(new(t, last.At(t), rate, last.Thrust * (last.Mass / mass), mass, last.Clock(t)));
        }

        /// <summary>時刻0の、物体に乗った人が見る形の座標へ、時刻 t の点 p を移す。</summary>
        public Vector3D ToRest(Vector3D p, double t)
        {
            var leg = On(t);
            var (beta, gamma) = (leg.Beta(t), leg.Gamma(t));
            var from = p - leg.At(t) * light;
            // 縮んで見えるものを、元の長さに伸ばす。
            var stretched = from + beta * (Vector3D.Dot(beta, from) * gamma * gamma / (gamma + 1));
            return shape.Center + Turned(-leg.Clock(t)).Rotate(stretched);
        }

        public Vector3D ToWorld(Vector3D p, double t)
        {
            var leg = On(t);
            var (beta, gamma) = (leg.Beta(t), leg.Gamma(t));
            var from = Turned(leg.Clock(t)).Rotate(p - shape.Center);
            return leg.At(t) * light + from - beta * (Vector3D.Dot(beta, from) * gamma / (gamma + 1));
        }

        /// <summary>物体の時計で time だけ経つ間の回転。</summary>
        private QuaternionD Turned(double time)
        {
            var angle = spin.Length * time;
            if (angle == 0)
                return QuaternionD.Identity;
            var axis = spin * (Math.Sin(angle / 2) / spin.Length);
            return new(axis.X, axis.Y, axis.Z, Math.Cos(angle / 2));
        }

        public Pose Place(double t) => Placed(On(t).At(t) * light, On(t).Clock(t));

        private Pose Placed(Vector3D center, double clock)
        {
            var turn = Turned(clock);
            return new Pose(center + turn.Rotate(start.Position - shape.Center), (turn * start.Rotation).Normalized());
        }

        /// <summary>時刻 t から見た、過去の動き。今の速さのまま来たのなら空。加速している間は、短い直線の動きに分ける。</summary>
        public ImmutableArray<Passage> Past(double t)
        {
            if (legs.Count == 1 && thrust == Vector3D.Zero)
                return [];
            var past = ImmutableArray.CreateBuilder<Passage>();
            var until = t;
            for (var i = legs.IndexOf(On(t)); i >= 0; i--)
            {
                var leg = legs[i];
                if (leg.Thrust != Vector3D.Zero)
                {
                    var span = Math.Sqrt(8 * bend * shape.HalfThickness / (leg.Thrust.Length * light));
                    while (until > leg.Start && past.Count < most)
                    {
                        // 残りが多すぎる時は、最後の1つにまとめる。
                        var from = past.Count == most - 1 ? leg.Start : Math.Max(leg.Start, until - span);
                        Add(leg, from, until, (leg.At(until) - leg.At(from)) * (1 / (until - from)));
                        until = from;
                    }
                }
                else if (until > leg.Start)
                {
                    Add(leg, leg.Start, until, leg.Beta(until));
                    until = leg.Start;
                }
            }
            // 時刻0より前は、初速度のまま進んできたとみなす。
            Add(legs[0] with { Thrust = Vector3D.Zero }, double.NegativeInfinity, until, legs[0].Beta(0));
            return past.ToImmutable();

            void Add(Leg leg, double from, double to, Vector3D beta)
            {
                if (to <= from)
                    return;
                var at = double.IsInfinity(from) ? to : (from + to) / 2;
                var center = double.IsInfinity(from) ? leg.At(to) : leg.At(from) + beta * (at - from);
                past.Add(new(Placed((center + beta * (t - at)) * light, leg.Clock(at)), beta * light, t - to, t - from));
            }
        }
    }

    /// <summary>1回の衝突。2つの運動量の和が 0 に見える人の見方で、触れた瞬間に解く。どの速さで動く人が解いても、同じ結果になる。</summary>
    private sealed record Collision(Body A, Body B, double Time, Action Solve)
    {
        /// <summary>時刻 now までの動きをまっすぐ延ばした時の、球どうしの衝突。無ければ null。</summary>
        public static Collision? OfBalls(Body a, Body b, double now)
        {
            var (p, q) = (a.Last, b.Last);
            var (ga, gb) = (p.Gamma(now), q.Gamma(now));
            var (ea, eb) = (p.Mass * ga, q.Mass * gb);
            var frame = (p.Beta(now) * ea + q.Beta(now) * eb) * (1 / (ea + eb));
            var (xa, xb) = (p.At(now), q.At(now));
            // 遠い組は、触れないことがすぐに分かる。
            var closing = q.Beta(now) - p.Beta(now);
            var start = Math.Min(p.Start, q.Start);
            var travel = closing.Length * Math.Max(now - start, 0);
            if ((xb - xa).Length > a.Ball!.Value + b.Ball!.Value + travel)
                return null;
            var pa = Boost(ea, p.Beta(now) * ea, frame);
            var pb = Boost(eb, q.Beta(now) * eb, frame);
            // この人の見る時刻と、2つの中心の位置。
            var (ta, ya) = Boost(now, xa, frame);
            var (tb, yb) = Boost(now, xb, frame);
            var (va, vb) = (pa.P * (1 / pa.E), pb.P * (1 / pb.E));
            var relative = vb - va;
            var speed = relative.Length;
            if (speed < 1e-14)
                return null;
            var along = relative * (1 / speed);
            var gap = yb - vb * tb - (ya - va * ta);
            var side = gap - along * Vector3D.Dot(gap, along);
            // どちらの球も同じ向きに縮むので、断面の楕円で考えればよい。
            var (ra, rb) = (a.Ball.Value, b.Ball.Value);
            var (ca, cb) = (Math.Sqrt(Math.Max(0, 1 - Vector3D.Dot(va, va))), Math.Sqrt(Math.Max(0, 1 - Vector3D.Dot(vb, vb))));
            var offset = side.Length;
            if (offset >= ra + rb)
                return null;
            // 触れる所の法線の傾き。楕円の点の、中心線からの離れ方が offset になるものを探す。
            static (double Along, double Side) Rim(double r, double c, double cos, double sin)
            {
                var scale = r / Math.Sqrt(c * c * cos * cos + sin * sin);
                return (c * c * cos * scale, sin * scale);
            }
            var (low, high) = (0.0, Math.PI / 2);
            for (var i = 0; i < 60 && offset > 0; i++)
            {
                var middle = (low + high) / 2;
                var (s, c) = Math.SinCos(middle);
                if (Rim(ra, ca, c, s).Side + Rim(rb, cb, c, s).Side < offset)
                    low = middle;
                else
                    high = middle;
            }
            var (sin, cos) = Math.SinCos(offset > 0 ? (low + high) / 2 : 0);
            var reach = Rim(ra, ca, cos, sin).Along + Rim(rb, cb, cos, sin).Along;
            var (enter, leave) = ((-reach - Vector3D.Dot(gap, along)) / speed, (reach - Vector3D.Dot(gap, along)) / speed);
            // 前の衝突より後でなければならない。重なったまま始まった時は、始まった所でぶつかる。
            var since = Math.Max(Boost(p.Start, p.At(p.Start), frame).E, Boost(q.Start, q.At(q.Start), frame).E);
            var time = Math.Max(enter, since);
            if (time >= leave)
                return null;
            var normal = offset > 0 ? along * -cos + side * (sin / offset) : along * -1;
            if (time > enter)
                normal = (yb + vb * (time - tb) - ya - va * (time - ta)).Normalized();
            var into = Vector3D.Dot(pa.P, normal);
            if (into <= 0)
                return null;
            var (ra1, ra2) = Rim(ra, ca, cos, sin);
            var touch = ya + va * (time - ta) + along * -ra1 + (offset > 0 ? side * (ra2 / offset) : Vector3D.Zero);
            var (at, _) = Boost(time, touch, frame * -1);
            return new(a, b, at, () =>
            {
                var share = a.Give / (a.Give + b.Give);
                var back = Math.Sqrt(share * a.Restitution * a.Restitution + (1 - share) * b.Restitution * b.Restitution);
                var change = normal * (-(1 + back) * into);
                var (na, nb) = (pa.P + change, pb.P - change);
                var (ma, mb) = Heated(p.Mass, q.Mass, Vector3D.Dot(na, na), Vector3D.Dot(nb, nb), pa.E + pb.E, back);
                foreach (var (body, m, k, y, v, t0) in new[] { (a, ma, na, ya, va, ta), (b, mb, nb, yb, vb, tb) })
                {
                    var (when, _) = Boost(time, y + v * (time - t0), frame * -1);
                    var (_, after) = Boost(Math.Sqrt(m * m + Vector3D.Dot(k, k)), k, frame * -1);
                    body.Turn(when, after * (1 / m), m, Vector3D.Zero);
                }
            });
        }

        /// <summary>弾まずに失った運動エネルギーを、質量に比例して分けた後の質量。2つの運動量の大きさの2乗と、エネルギーの和から求める。</summary>
        private static (double A, double B) Heated(double a, double b, double p, double q, double total, double back)
        {
            if (back >= 1)
                return (a, b);
            // 質量が s 倍になった時のエネルギーは s とともに増え、下に凸なので、ニュートン法が必ず収まる。
            var s = total / (a + b);
            for (var i = 0; i < 50; i++)
            {
                var (x, y) = (Math.Sqrt(s * s * a * a + p), Math.Sqrt(s * s * b * b + q));
                var step = (x + y - total) / (s * (a * a / x + b * b / y));
                s -= step;
                if (Math.Abs(step) < 1e-16)
                    break;
            }
            return (a * s, b * s);
        }

        /// <summary>時刻 now までの1ステップに、球 a が動かない物 b に触れる衝突。無ければ null。</summary>
        public static Collision? WithWall(Body a, Body b, double now, double step)
        {
            var (leg, r) = (a.Last, a.Ball!.Value * light);
            var (shape, pose) = b.Shape.Exact!.Value;
            var back = pose.Rotation.Conjugate();
            // 縮んだ球の表面のうち、b に最も近い点までの距離と、そこでの b の法線。
            (double Gap, Vector3D Normal, Vector3D Point) Near(double t)
            {
                var (center, beta, gamma) = (leg.At(t) * light, leg.Beta(t), leg.Gamma(t));
                Vector3D Point(Vector3D n)
                {
                    // 法線が n の所の点。縮んだ形の中心から見た位置。
                    var squeezed = n - beta * Vector3D.Dot(beta, n);
                    return squeezed * (r / Math.Sqrt(Vector3D.Dot(n, squeezed)));
                }
                (double Gap, Vector3D Normal) Look(Vector3D p)
                {
                    var (d, n) = shape.Look(back.Rotate(p - pose.Position));
                    return (d, pose.Rotation.Rotate(n));
                }
                var (_, normal) = Look(center);
                var best = (Gap: double.PositiveInfinity, Normal: normal, Point: center);
                for (var i = 0; i < 30; i++)
                {
                    var p = center - Point(normal);
                    var (d, n) = Look(p);
                    if (d < best.Gap)
                        best = (d, n, p);
                    // 角では法線が行き来するので、半分ずつ寄せる。
                    var next = (normal + n).Normalized();
                    if ((next - normal).Length < 1e-12)
                        break;
                    normal = next;
                }
                return best;
            }
            var from = Math.Max(leg.Start, now - step);
            if (from >= now || (leg.At(now) * light - b.Shape.Center).Length > r + (b.Shape.Max - b.Shape.Min).Length || Near(now) is not { Gap: < 0 } last)
                return null;
            var (low, high) = (from, now);
            if (Near(from).Gap >= 0)
                for (var i = 0; i < 50; i++)
                {
                    var middle = (low + high) / 2;
                    if (Near(middle).Gap >= 0)
                        low = middle;
                    else
                        (high, last) = (middle, Near(middle));
                }
            else
                (high, last) = (from, Near(from));
            var into = Vector3D.Dot(leg.Beta(high), last.Normal);
            if (into >= 0)
                return null;
            return new(a, b, high, () =>
            {
                var share = a.Give / (a.Give + b.Give);
                var rebound = Math.Sqrt(share * a.Restitution * a.Restitution + (1 - share) * b.Restitution * b.Restitution);
                var (gamma, before) = (leg.Gamma(high), leg.Beta(high) * leg.Gamma(high));
                var after = before - last.Normal * ((1 + rebound) * Vector3D.Dot(before, last.Normal));
                // 動かない物は、運動量だけを受け取る。エネルギーは変わらず、失った分は球の熱になる。
                var grown = rebound >= 1 ? 1 : Math.Sqrt(gamma * gamma - Vector3D.Dot(after, after));
                a.Turn(high, after * (1 / grown), leg.Mass * grown, (after - before) * (leg.Mass * light));
            });
        }

        /// <summary>時刻と位置、またはエネルギーと運動量を、速度 frame（光速を1とする）で動く人の見方に直す。</summary>
        private static (double E, Vector3D P) Boost(double e, Vector3D p, Vector3D frame)
        {
            var gamma = 1 / Math.Sqrt(1 - Vector3D.Dot(frame, frame));
            var along = Vector3D.Dot(frame, p);
            return (gamma * (e - along), p + frame * (gamma * (gamma * along / (gamma + 1) - e)));
        }
    }
}
