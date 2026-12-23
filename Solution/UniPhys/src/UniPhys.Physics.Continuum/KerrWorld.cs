using System.Collections.Immutable;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>
/// ブラックホールのあるシーン。物体は、曲がった時空をまっすぐ進む（測地線）。時刻は、遠くで止まっている人の時計で表す。
/// 落ちていく物体は、この時計では地平面に限りなく近づき、越えない。
/// </summary>
public sealed class KerrWorld : IWorld
{
    private const double light = 299_792_458;
    /// <summary>1ステップの長さの上限。画面の動きを滑らかにするため。もう1つの上限は、GM/c³ の割合。</summary>
    private const double longest = 1.0 / 240, share = 0.1;
    /// <summary>過去の動きを直線に分ける時の、道からのずれの上限（最も薄い所の厚さの半分に対する割合）と、分ける数の上限。</summary>
    private const double bend = 0.05;
    private const int most = 2000;
    /// <summary>過去の動きを持つ長さの余裕 [GM/c³]。ブラックホールを回り込んでくる光の遅れより長くする。</summary>
    private const double margin = 200;

    private readonly KerrSpace space;
    private readonly Pose hole;
    /// <summary>重力半径 GM/c² [m] と、質量 [kg]。</summary>
    private readonly double unit, mass;
    private readonly bool disk;
    private readonly Guid home;
    /// <summary>計算する気体。無ければ null。</summary>
    private readonly KerrGas? gas;
    private readonly Body[] bodies;
    private readonly double history;
    private long steps;
    private (long Step, WorldView View)? seen;

    public static bool Fits(Scene scene) => Holes(scene).Any();

    private static IEnumerable<SceneObject> Holes(Scene scene) => scene.InTreeOrder().OfType<SceneObject>().Where(n => n.Trait(TraitKeys.BlackHole) is not null);

    /// <param name="accelerator">気体の流れを計算するデバイス。</param>
    /// <exception cref="WorldException">一緒に解けない物があるか、物体が光より速く動くか、地平面の中にある。</exception>
    public KerrWorld(Scene scene, Func<string, Mesh?> meshes, Func<Accelerator> accelerator)
    {
        static WorldException Fail(SceneNode node, string? key, string ja, string en) => new(new(node.Id, key, new($"「{node.Name}」{ja}", $"\"{node.Name}\" {en}")));
        var nodes = Holes(scene).ToArray();
        if (nodes.Length > 1)
            throw Fail(nodes[1], null, "を計算できません。ブラックホールは、1つのシーンに1つだけ置けます", "cannot be computed; a scene can hold only one black hole");
        var trait = nodes[0].Trait(TraitKeys.BlackHole)!;
        if (scene.Gravity != Vector3D.Zero)
            throw Fail(nodes[0], null, "のあるシーンでは、シーン情報の重力を「なし」にしてください", "needs the scene gravity set to none");
        (hole, mass, space, disk) = (scene.WorldPose(nodes[0].Id), trait.Real("mass"), new(trait.Real("spin")), trait.Text("disk") == "thin");
        home = nodes[0].Id;
        unit = mass * Units.GravitationalRadius;
        var second = unit / light;
        // 大きなブラックホールのまわりでは時間がゆっくり進むので、時間倍率に合わせて1ステップを長くする。
        TimeStep = Math.Min(longest * scene.TimeScale, share * second);
        if (scene.InTreeOrder().OfType<SceneObject>().FirstOrDefault(n => n.Trait(TraitKeys.Gas) is not null || n.Trait(TraitKeys.Electromagnetism) is not null) is { } other)
            throw Fail(other, null, "を計算できません。ブラックホールのあるシーンでは、気体と電磁気はまだ扱えません", "cannot be computed; gases and electromagnetism cannot be combined with a black hole yet");
        // 光が届くまでの遅れを描けるよう、カメラまでの距離に合わせて過去を持つ。後で視点を2倍まで遠ざけてもよい。
        var eyes = scene.InTreeOrder().OfType<SceneObject>().Where(n => n.Trait(TraitKeys.Camera) is not null).Select(n => (scene.WorldPose(n.Id).Position - hole.Position).Length);
        var free = (scene.View.FreeCamera.Target - hole.Position).Length + scene.View.FreeCamera.Distance;
        history = 2 * eyes.Append(free).Max() / unit + margin;
        bodies = [.. scene.InTreeOrder().OfType<SceneObject>().Where(n => n.Trait(TraitKeys.Dynamics) is not null).Select(n => (Node: n, Pose: scene.WorldPose(n.Id))).Select(n => (n.Node, n.Pose, Shape: BodyShape.Of(n.Node, n.Pose, meshes))).Where(n => n.Shape is not null).Select(n =>
        {
            var (node, dynamics) = (n.Node, n.Node.Trait(TraitKeys.Dynamics)!);
            var moves = dynamics.Text("model") != "fixed";
            if (dynamics.Text("model") == "fluid")
                throw Fail(node, "dynamics.model", "を計算できません。ブラックホールのあるシーンでは、流体はまだ動かせません", "cannot be computed; fluids cannot be combined with a black hole yet");
            if (moves && scene.UnifiedRoot(node.Id) is not null)
                throw Fail(node, null, "を計算できません。ブラックホールのあるシーンでは、「一体」のグループはまだ動かせません", "cannot be computed; unified groups cannot be combined with a black hole yet");
            if (moves && dynamics.Vector("thrust") != Vector3D.Zero)
                throw Fail(node, "dynamics.thrust", "を計算できません。ブラックホールのあるシーンでは、推力はまだ使えません", "cannot be computed; thrust cannot be combined with a black hole yet");
            var from = ToHole(n.Shape!.Center);
            if (!(space.Radius(from) > space.Horizon + Body.Edge))
                throw Fail(node, "position", "が、ブラックホールの地平面の中にあります。外に出してください", "is inside the horizon; move it outside");
            var velocity = moves ? hole.Rotation.Conjugate().Rotate(dynamics.Vector("velocity")) * (1 / light) : Vector3D.Zero;
            if (moves && space.Rate(from, velocity) is null)
                throw Fail(node, "dynamics.velocity", "の初速度が、その場所での光の速さ以上です。遅くするか、遠くに置いてください", "moves at or above the speed of light there; slow it down or move it out");
            var volume = BodySurface.Of(node, n.Pose, meshes, n.Shape.HalfThickness).Volume();
            return new Body(space, node, n.Pose, n.Shape, moves, dynamics.Real("density") * volume, dynamics.Vector("angularVelocity") * second, from, velocity, unit, history);
        })];
        if (trait.Text("disk") == "gas")
            gas = new(trait, space, accelerator());
        Halt = Touching();
    }

    public double TimeStep { get; }
    public LocalizedText? Halt { get; private set; }
    /// <summary>今の時刻 [GM/c³]。</summary>
    private double Time => steps * TimeStep * light / unit;

    private Vector3D ToHole(Vector3D p) => hole.Rotation.Conjugate().Rotate(p - hole.Position) * (1 / unit);
    private Vector3D FromHole(Vector3D x) => hole.Position + hole.Rotation.Rotate(x) * unit;

    public void Dispose() => gas?.Dispose();

    public void Step()
    {
        if (Halt is not null)
            return;
        steps++;
        foreach (var b in bodies)
            b.Advance(Time);
        gas?.Advance(Time);
        Halt = Touching();
    }

    private LocalizedText? Touching()
    {
        for (var a = 0; a < bodies.Length; a++)
            for (var b = 0; b < a; b++)
                if ((bodies[a].Moves || bodies[b].Moves) && (bodies[a].At - bodies[b].At).Length < bodies[a].Reach + bodies[b].Reach)
                    return new($"「{bodies[b].Node.Name}」と「{bodies[a].Node.Name}」が触れるほど近づきました。ブラックホールのまわりの衝突は、まだ計算できません", $"\"{bodies[b].Node.Name}\" and \"{bodies[a].Node.Name}\" came into contact; collisions near a black hole cannot be computed yet");
        return null;
    }

    public WorldView Look()
    {
        if (seen is { } s && s.Step == steps)
            return s.View;
        var moving = bodies.Where(b => b.Moves).ToArray();
        var view = new WorldView(
            moving.ToImmutableDictionary(b => b.Node.Id, b => b.Place(b.At, b.Clock, FromHole)),
            moving.ToImmutableDictionary(b => b.Node.Id, b => new BodyReport(hole.Rotation.Rotate(b.Velocity) * light, b.Spin * (light / unit / b.Rate), b.Mass, b.Kinetic * b.Mass * light * light, 0)
            {
                Clock = (b.Clock * unit / light, b.Rate),
                Geodesic = (b.Radius * unit, b.Energy, b.Turn * unit * light),
                Past = b.Past(Time, history, unit, FromHole, v => hole.Rotation.Rotate(v) * light),
            }),
            new(moving.Sum(b => b.Kinetic * b.Mass) * light * light, 0, 0, 0, moving.Select(b => b.TurnError).DefaultIfEmpty().Max(), moving.Select(b => b.EnergyError).DefaultIfEmpty().Max(), 0,
                PotentialEnergy: moving.Sum(b => (b.Energy - 1 - b.Kinetic) * b.Mass) * light * light))
        {
            Surfaces = ImmutableDictionary<Guid, Surface>.Empty.Add(home, (gas?.Look() ?? new(new([], [], 0), [])) with { Age = Time }),
            Approximations = [.. Approximations(moving)],
            Interval = TimeStep,
        };
        seen = (steps, view);
        return view;
    }

    private IEnumerable<Approximation> Approximations(Body[] moving)
    {
        yield return new(new("時空", "Spacetime"), new($"回転するブラックホールの厳密解（Kerr 時空）。GM/c² = {unit:G4} m", $"The exact solution for a spinning black hole (Kerr); GM/c² = {unit:G4} m"), new("ほかの物体の重さで時空は変わらないとみなす。物体の質量の和 ÷ ブラックホールの質量", "Other bodies do not change it; their total mass ÷ mass of the hole"), bodies.Sum(b => b.Mass) / mass, 1e-3);
        if (disk)
        {
            yield return new(new("降着円盤", "Accretion disk"), new("各半径で出す光の量は、いつも同じ薄い円盤の解（Page–Thorne）。厚みは光の圧力と重力のつり合いから、光の伝わり方はガスの中を通る光を足し合わせて求める。物体は、抵抗を受けずに通り抜ける", "The light given off at each radius follows the steady thin disk (Page–Thorne); the thickness follows from light pressure against gravity, and light is added up along its way through the gas; bodies pass through it without drag"), new("円盤の最も熱い所の温度は、設定した値", "The hottest temperature is the one you set"));
            yield return new(new("見せ方の調整", "Adjustments for looks"), new("円盤の乱れの模様は乱数で作ったもので、流れの計算結果ではない。光のずれを 1 より小さくした円盤は、見やすさのための表現。画面の明るさは、フィルムのように、明るい所をなだらかに縮めて示す", "The turbulent pattern is random, not a computed flow. A light shift below 1 is for looks. Brightness is compressed on the screen as on film"), new("乱れの模様 0、円盤の濃さ 1000、円盤の明るさ 0、光のずれ 1、露出 0 で、厚みの無い円盤の理論どおりの明るさと色になる。物体の動きには影響しない", "Pattern 0, opacity 1000, luminosity 0, shift 1 and exposure 0 give the theoretical brightness and color; motion is not affected"));
        }
        if (gas is not null)
        {
            yield return new(new("気体の流れ", "Gas flow"), new("軸のまわりに一様で、電気抵抗が無く、光を出しても冷えない気体（一般相対論的な磁気流体）", "Axisymmetric, perfectly conducting gas that does not cool by radiating (general relativistic magnetohydrodynamics)"), new("気体の重さで時空は変わらないとみなす。気体の質量 ÷ ブラックホールの質量", "The gas does not change the spacetime; its mass ÷ mass of the hole"), gas.Weight(unit, mass), 1e-3);
            yield return new(new("気体が出す電波", "Radio waves from the gas"), new($"磁場の中で回る熱い電子が出す電波（シンクロトロン放射）。電子の温度は陽子の 1/{KerrGas.Colder:0} とする", $"Synchrotron waves from hot electrons in the magnetic field; electrons at 1/{KerrGas.Colder:0} of the proton temperature"), new("薄い気体では陽子と電子の温度が揃わない。この割合は観測でもよく分かっていない。色は、電波の強さを表す", "Protons and electrons do not share one temperature in thin gas and the ratio is poorly known; colors show radio strength"));
            yield return new(new("ジェットの電子", "Electrons in the jets"), new("磁場のエネルギーが気体の質量を超える所では、磁場が外へ運び出すエネルギーの一定の割合を、加速された電子が持つとみなす。割合は設定した値", "Where the field outweighs the gas, accelerated electrons are given a fixed share of the energy the field carries outward, set by you"), new("どう加速されるかは分かっていない。電波の明るさだけに影響し、流れは計算した結果のまま。ジェットの速さは、極の近くに足す薄い気体の量で変わる", "How they are accelerated is unknown; only the brightness depends on it, not the computed flow. The jet speed depends on the thin gas added near the poles"));
            yield return new(new("光が届くまでの気体の動き", "Gas motion while light travels"), new("省く。今の流れを、すべての場所で同時に見たように描く", "Neglected; the whole flow is drawn at one moment"), new("地平面のすぐ近くでは、光が横切る間に流れが進むので、模様の位置が少しずれる。明るさの平均にはほとんど影響しない", "Close to the horizon the flow moves on while light crosses it, so patterns shift slightly; the average brightness hardly changes"));
        }
        yield return new(new("光", "Light"), new("曲がった時空の光の道すじを、1画素ごとにたどる。物体を照らす光だけは、まっすぐ進むとみなす", "The bent path of light is traced for each pixel; only the light from lamps travels straight"), new("照明の位置は、見やすさのために選ぶもの", "Lamps are placed for visibility"));
        if (moving.Length == 0)
            yield break;
        yield return new(new("物体の大きさ", "Size of the bodies"), new("形は変わらず、中心の道すじだけで動く。潮汐力で引き伸ばされる効果は省く", "The bodies stay rigid and follow the path of their centers; tidal stretching is neglected"), new("物体の大きさ ÷ ブラックホールまでの距離", "Size ÷ distance to the hole"), moving.Max(b => b.Reach / b.Radius), 0.1);
        yield return new(new("向き", "Orientation"), new("回る軸は変わらないとみなす。時空の曲がりによる軸のずれは省く", "Spin axes stay fixed; their precession in curved spacetime is neglected"), new("軌道には影響しない", "It does not affect the orbits"));
        if (bodies.Length > 1)
            yield return new(new("物体どうしの重力", "Gravity between bodies"), new("省く", "Neglected"), new("物体どうしの重力 ÷ ブラックホールの重力", "Mutual gravity ÷ gravity of the hole"), moving.Max(b => bodies.Where(o => o != b).Max(o => o.Mass / mass * b.Radius * b.Radius / Vector3D.Dot(o.At - b.At, o.At - b.At))), 1e-3);
    }

    /// <summary>1つの物体。長さと時間は GM/c² と GM/c³ を1とし、ブラックホールの軸で表す。</summary>
    private sealed class Body
    {
        /// <summary>地平面にこれより近づいたら、一緒に回るだけとみなす。</summary>
        public const double Edge = 1e-6;
        /// <summary>1歩の誤差の上限。</summary>
        private const double precision = 1e-13;

        private readonly KerrSpace space;
        private readonly Pose start;
        private readonly BodyShape shape;
        private readonly double first;
        private readonly double thin;
        /// <summary>過去の道すじの折れ点。古い順。始まる前の分も、同じ道を逆にたどって入れる。</summary>
        private readonly List<(double Time, Vector3D At, double Clock)> knots = [];
        private readonly double kept;
        private double time, step = 0.01, gap;
        private State state;

        public Body(KerrSpace space, SceneObject node, Pose start, BodyShape shape, bool moves, double mass, Vector3D spin, Vector3D from, Vector3D velocity, double unit, double history)
        {
            (this.space, this.start, this.shape, Node, Moves, Mass, Spin) = (space, start, shape, node, moves, mass, spin);
            Reach = (shape.Exact is { } e && e.Shape.Form.Kind == SolidKind.Sphere ? shape.Max.X - shape.Min.X : (shape.Max - shape.Min).Length) / 2 / unit;
            thin = shape.HalfThickness / unit;
            At = from;
            Radius = space.Radius(from);
            kept = history;
            if (!moves)
                return;
            var rate = space.Rate(from, velocity)!.Value;
            var regular = space.ToRegular(from);
            var (t, move) = space.ToRegular(from, rate, velocity * rate);
            var (f, l) = space.Pull(regular, Radius);
            var s = t + Vector3D.Dot(l, move);
            Energy = t - f * s;
            state = new(regular, move + l * (f * s), 0);
            Turn = first = regular.X * state.P.Y - regular.Y * state.P.X;
            Refresh();
            var now = state;
            // 今までの道を、先に逆にたどる。
            var back = new List<(double, Vector3D, double)>();
            for (var span = Span(); time > -history && back.Count < most; span = Span())
            {
                Go(time - span);
                back.Add((time, At, Clock));
                if (Radius < space.Horizon + 1e-3)
                    break;
            }
            back.Reverse();
            knots.AddRange(back);
            (state, time, step) = (now, 0, 0.01);
            Refresh();
            // 逆にたどった分の誤差は、これからの計算に関わらない。
            (TurnError, EnergyError) = (0, 0);
            knots.Add((0, At, 0));
            gap = Span();
        }

        public SceneObject Node { get; }
        public bool Moves { get; }
        public double Mass { get; }
        public Vector3D Spin { get; }
        public double Reach { get; }
        /// <summary>質量1あたりの、変わらないエネルギー（静止エネルギーを含む）と、回転軸のまわりの角運動量。</summary>
        public double Energy { get; }
        public double Turn { get; private set; }
        public Vector3D At { get; private set; }
        public Vector3D Velocity { get; private set; }
        public double Radius { get; private set; }
        public double Clock => state.Clock;
        /// <summary>この物体の時計が1進む間の、遠くの人の時刻の進み。</summary>
        public double Rate { get; private set; }
        /// <summary>その場の、空間に対して回らない観測者から見た、γ − 1。</summary>
        public double Kinetic { get; private set; }
        public double TurnError { get; private set; }
        public double EnergyError { get; private set; }

        /// <summary>道からのずれが目立たない、直線の区間の長さ。</summary>
        private double Span()
        {
            // 加速度は、ニュートンの式の大きさで見積もる。
            var pull = Radius * Radius;
            return Math.Max(Math.Sqrt(8 * bend * thin * pull), kept / most);
        }

        public void Advance(double to)
        {
            if (!Moves)
                return;
            Go(to);
            if (time - knots[^1].Time < gap)
                return;
            knots.Add((time, At, Clock));
            gap = Span();
            while (knots[1].Time < time - kept)
                knots.RemoveAt(0);
        }

        /// <summary>遠くの人の時刻 to まで進める。過去へも進める。</summary>
        private void Go(double to)
        {
            while (time != to && Radius > space.Horizon + Edge)
            {
                var sign = Math.Sign(to - time);
                var h = sign * Math.Min(step, Math.Abs(to - time));
                var (next, error) = Try(state, h);
                var scale = Math.Pow(precision / Math.Max(error, 1e-30), 0.2);
                if (!(error <= precision) && Math.Abs(h) > 1e-9)
                {
                    step = Math.Abs(h) * (double.IsNaN(scale) ? 0.1 : Math.Clamp(0.9 * scale, 0.1, 0.9));
                    continue;
                }
                state = next;
                time = Math.Abs(h) == Math.Abs(to - time) ? to : time + h;
                if (Math.Abs(h) >= step || scale < 1)
                    step = Math.Abs(h) * Math.Clamp(0.9 * scale, 0.2, 5);
                Radius = space.Radius(state.X);
            }
            if (time != to)
            {
                // 地平面に張り付いた後は、地平面と一緒に回る。
                var (s, c) = Math.SinCos(space.Turning * (to - time));
                var turned = new Vector3D(At.X * c - At.Y * s, At.X * s + At.Y * c, At.Z);
                (At, Velocity, time) = (turned, Vector3D.Cross(Vector3D.UnitZ, turned) * space.Turning, to);
                return;
            }
            Refresh();
        }

        private void Refresh()
        {
            Radius = space.Radius(state.X);
            At = space.ToWorld(state.X);
            var (change, t) = Change(state);
            Rate = 1 / change.Clock;
            Velocity = space.FromRegular(state.X, 0, change.X).Move;
            var (lapse, shift, x, y, z) = space.Local(At);
            var moved = Velocity + shift;
            var speed = new Vector3D(Vector3D.Dot(x, moved), Vector3D.Dot(y, moved), Vector3D.Dot(z, moved)) * (1 / lapse);
            var v2 = Vector3D.Dot(speed, speed);
            var gamma = lapse * Rate;
            Kinetic = v2 * gamma * gamma / (gamma + 1);
            Turn = state.X.X * state.P.Y - state.X.Y * state.P.X;
            TurnError = Math.Max(TurnError, Math.Abs(Turn - first) / Math.Max(Math.Abs(first), 1));
            // 4元運動量の長さが 1 からずれた分を、エネルギーのずれとみなす。
            var (f, l) = space.Pull(state.X, Radius);
            var s = Energy + Vector3D.Dot(l, state.P);
            EnergyError = Math.Max(EnergyError, Math.Abs(Energy * Energy - Vector3D.Dot(state.P, state.P) + f * s * s - 1) / (2 * Energy * Energy * Math.Max(1, t)));
        }

        /// <summary>遠くの人の時刻1あたりの変わり方と、Kerr–Schild 座標の時刻の進み ÷ 遠くの人の時刻の進み。</summary>
        private (State Change, double Time) Change(State y)
        {
            var (x, p, a) = (y.X, y.P, space.Spin);
            var r = space.Radius(x);
            var (r2, a2) = (r * r, a * a);
            var (w, q) = (1 / (r2 + a2), 1 / (r2 * r2 + a2 * x.Z * x.Z));
            var (f, l) = space.Pull(x, r);
            var s = Energy + Vector3D.Dot(l, p);
            var slope = space.Slope(x, r);
            var depth = slope * (2 * r2 * (3 - 4 * r2 * r2 * q) * q) + new Vector3D(0, 0, -4 * r2 * r * a2 * x.Z * q * q);
            var turned = (r * x.X + a * x.Y) * p.X + (r * x.Y - a * x.X) * p.Y;
            var twist = new Vector3D((r * p.X - a * p.Y) * w, (a * p.X + r * p.Y) * w, p.Z / r) + slope * ((x.X * p.X + x.Y * p.Y) * w - 2 * r * turned * w * w - x.Z * p.Z / r2);
            var move = p - l * (f * s);
            var regular = Energy + f * s;
            // 物体の時計で測った変わり方を、遠くの人の時刻で測ったものに直す。
            var world = 1 / space.FromRegular(x, regular, move).Time;
            return (new(move * world, (depth * (s * s / 2) + twist * (f * s)) * world, world), regular * world);
        }

        /// <summary>5次の Runge–Kutta 法（Dormand–Prince）で h だけ進めた状態と、4次との差。</summary>
        private (State, double) Try(State y, double h)
        {
            var k1 = Change(y).Change;
            var k2 = Change(y + k1 * (h / 5)).Change;
            var k3 = Change(y + (k1 * (3.0 / 40) + k2 * (9.0 / 40)) * h).Change;
            var k4 = Change(y + (k1 * (44.0 / 45) + k2 * (-56.0 / 15) + k3 * (32.0 / 9)) * h).Change;
            var k5 = Change(y + (k1 * (19372.0 / 6561) + k2 * (-25360.0 / 2187) + k3 * (64448.0 / 6561) + k4 * (-212.0 / 729)) * h).Change;
            var k6 = Change(y + (k1 * (9017.0 / 3168) + k2 * (-355.0 / 33) + k3 * (46732.0 / 5247) + k4 * (49.0 / 176) + k5 * (-5103.0 / 18656)) * h).Change;
            var next = y + (k1 * (35.0 / 384) + k3 * (500.0 / 1113) + k4 * (125.0 / 192) + k5 * (-2187.0 / 6784) + k6 * (11.0 / 84)) * h;
            var k7 = Change(next).Change;
            var error = (k1 * (71.0 / 57600) + k3 * (-71.0 / 16695) + k4 * (71.0 / 1920) + k5 * (-17253.0 / 339200) + k6 * (22.0 / 525) + k7 * (-1.0 / 40)) * h;
            return (next, Math.Max(error.X.Length / Math.Max(1, y.X.Length), error.P.Length / Math.Max(1, y.P.Length)));
        }

        /// <summary>中心が at、時計が clock の時の姿勢。</summary>
        public Pose Place(Vector3D at, double clock, Func<Vector3D, Vector3D> toWorld)
        {
            var turn = Spin == Vector3D.Zero ? QuaternionD.Identity : QuaternionD.FromAxisAngle(Spin, Spin.Length * clock);
            return new(toWorld(at) + turn.Rotate(start.Position - shape.Center), (turn * start.Rotation).Normalized());
        }

        /// <summary>時刻 now から見た、過去の動き。新しい順の、短い直線。</summary>
        public ImmutableArray<Passage> Past(double now, double history, double unit, Func<Vector3D, Vector3D> toWorld, Func<Vector3D, Vector3D> toVelocity)
        {
            var past = ImmutableArray.CreateBuilder<Passage>(knots.Count + 1);
            var (until, end, clock) = (now, At, Clock);
            for (var i = knots.Count - 1; i >= 0; i--)
            {
                var (from, at, then) = knots[i];
                if (from == until)
                    continue;
                var velocity = (end - at) * (1 / (until - from));
                past.Add(new(Place(end + velocity * (now - until), (clock + then) / 2, toWorld), toVelocity(velocity), (now - until) * unit / light, i == 0 ? double.PositiveInfinity : (now - from) * unit / light));
                (until, end, clock) = (from, at, then);
                if (now - from > history)
                    break;
            }
            return past.ToImmutable();
        }

        /// <summary>Kerr–Schild 座標での位置と運動量、物体の時計。変わり方も同じ型で表す。</summary>
        private readonly record struct State(Vector3D X, Vector3D P, double Clock)
        {
            public static State operator +(State a, State b) => new(a.X + b.X, a.P + b.P, a.Clock + b.Clock);
            public static State operator *(State a, double s) => new(a.X * s, a.P * s, a.Clock * s);
        }
    }
}
