using System.Collections.Immutable;
using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>
/// 光速に近い速さで動く物体のシーン。物体は、特殊相対論のとおりに運動量を保ってまっすぐ進み、その時計は遅れて進む。
/// 物体の形は、物体と一緒に動く人から見て変わらない。止まっている人から見ると、動く向きに縮む。
/// </summary>
public sealed class RelativityWorld : IWorld
{
    /// <summary>これより速い物体があれば、ニュートン力学では正しく解けない（光速に対する割合）。</summary>
    public const double Bound = 0.01;
    /// <summary>最も薄い物体の厚さの半分を進む間の、ステップの数。</summary>
    private const int fineness = 8;
    private const double light = 299_792_458;

    private sealed record Item(SceneObject Node, Pose Start, Vector3D Beta, Vector3D Spin, double Mass, bool Moves, BodyShape Shape, Vector3D[] Skin, Vector3D Center)
    {
        public double Gamma { get; } = 1 / Math.Sqrt(1 - Vector3D.Dot(Beta, Beta));

        /// <summary>時刻0の、物体に乗った人が見る形の座標へ、時刻 t の点 p を移す。</summary>
        public Vector3D ToRest(Vector3D p, double t)
        {
            var from = p - Center - Beta * (light * t);
            // 縮んで見えるものを、元の長さに伸ばす。
            var stretched = from + Beta * (Vector3D.Dot(Beta, from) * Gamma * Gamma / (Gamma + 1));
            return Center + Turn(-t / Gamma).Rotate(stretched);
        }

        public Vector3D ToWorld(Vector3D p, double t)
        {
            var from = Turn(t / Gamma).Rotate(p - Center);
            return Center + from - Beta * (Vector3D.Dot(Beta, from) * Gamma / (Gamma + 1)) + Beta * (light * t);
        }

        /// <summary>物体の時計で time だけ経つ間の回転。</summary>
        public QuaternionD Turn(double time)
        {
            var angle = Spin.Length * time;
            if (angle == 0)
                return QuaternionD.Identity;
            var axis = Spin * (Math.Sin(angle / 2) / Spin.Length);
            return new(axis.X, axis.Y, axis.Z, Math.Cos(angle / 2));
        }
    }

    private readonly Item[] items;
    private readonly double gravity;
    private readonly bool soft, warm;
    private long steps;
    private (long Step, WorldView View)? seen;

    public static bool Fits(Scene scene) => scene.Scale == SceneScale.Normal && scene.Nodes.Values.OfType<SceneObject>().Any(n => Velocity(n).Length > Bound * light);

    private static Vector3D Velocity(SceneObject node) => node.Trait(TraitKeys.Shape) is not null && node.Trait(TraitKeys.Dynamics) is { } d && d.Text("model") != "fixed" ? d.Vector("velocity") : Vector3D.Zero;

    /// <exception cref="WorldException">速さが光速以上か、一緒に解けない物がある。</exception>
    public RelativityWorld(Scene scene, Func<string, Mesh?> meshes)
    {
        items = [.. scene.InTreeOrder().OfType<SceneObject>().Select(n => (Node: n, Pose: scene.WorldPose(n.Id))).Select(n => (n.Node, n.Pose, Shape: BodyShape.Of(n.Node, n.Pose, meshes))).Where(n => n.Shape is not null && n.Node.Trait(TraitKeys.Dynamics) is not null).Select(n =>
        {
            var dynamics = n.Node.Trait(TraitKeys.Dynamics)!;
            WorldException Fail(string key, string ja, string en) => new(new(n.Node.Id, key, new($"「{n.Node.Name}」{ja}", $"\"{n.Node.Name}\" {en}")));
            var moves = dynamics.Text("model") != "fixed";
            var (velocity, spin) = moves ? (dynamics.Vector("velocity"), dynamics.Vector("angularVelocity")) : default;
            if (velocity.Length >= light)
                throw Fail("dynamics.velocity", "の初速度を、光速（299,792,458 m/s）より小さくしてください", "must move below the speed of light (299,792,458 m/s)");
            if (dynamics.Text("model") == "fluid")
                throw Fail("dynamics.model", "を計算できません。光速に近い物体のあるシーンでは、流体はまだ動かせません", "cannot be computed; fluids cannot be combined with bodies near the speed of light yet");
            if (moves && scene.UnifiedRoot(n.Node.Id) is not null)
                throw Fail("dynamics.velocity", "を計算できません。光速に近い物体のあるシーンでは、「一体」のグループはまだ動かせません", "cannot be computed; unified groups cannot be combined with bodies near the speed of light yet");
            var reach = (n.Shape!.Max - n.Shape.Min).Length / 2;
            if (spin.Length * reach > Bound * light)
                throw Fail("dynamics.angularVelocity", "の回転が速すぎます。縁の速さが光速の 1% を超えると、形が変わらない物体として扱えません", "spins too fast; a rim above 1% of the speed of light cannot stay rigid");
            // 触れたかどうかは、表面の点が相手の中に入るかで調べる。
            var skin = BodySurface.Of(n.Node, n.Pose, meshes, n.Shape.HalfThickness);
            return new Item(n.Node, n.Pose, velocity * (1 / light), spin, dynamics.Real("density") * skin.Volume(), moves, n.Shape, skin.Vertices, n.Shape.Center);
        })];
        // 力を受けると速さが変わるが、それをまだ解けない。
        if (scene.InTreeOrder().OfType<SceneObject>().FirstOrDefault(n => n.Trait(TraitKeys.Gas) is not null || n.Trait(TraitKeys.Electromagnetism) is not null) is { } other)
            throw new WorldException(new(other.Id, null, new($"「{other.Name}」を計算できません。光速に近い物体のあるシーンでは、気体と電磁気はまだ扱えません", $"\"{other.Name}\" cannot be computed; gases and electromagnetism cannot be combined with bodies near the speed of light yet")));
        warm = items.Any(i => i.Node.Trait(TraitKeys.Heat) is not null);
        soft = items.Any(i => i.Moves && i.Node.Trait(TraitKeys.Dynamics)!.Text("model") is "elastic" or "auto");
        gravity = scene.Gravity.Length;
        var fastest = items.Max(i => i.Beta.Length) * light;
        TimeStep = items.Min(i => i.Shape.HalfThickness / i.Gamma) / fastest / fineness;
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
        Halt = Touching(Time);
    }

    /// <summary>時刻 t に触れた2つの物体があれば、続けられない理由を返す。</summary>
    private LocalizedText? Touching(double t)
    {
        for (var a = 0; a < items.Length; a++)
            for (var b = 0; b < a; b++)
            {
                var (x, y) = (items[a], items[b]);
                if (!x.Moves && !y.Moves || (x.ToWorld(x.Center, t) - y.ToWorld(y.Center, t)).Length > ((x.Shape.Max - x.Shape.Min).Length + (y.Shape.Max - y.Shape.Min).Length) / 2)
                    continue;
                if (x.Skin.Any(p => y.Shape.Contains(y.ToRest(x.ToWorld(p, t), t))) || y.Skin.Any(p => x.Shape.Contains(x.ToRest(y.ToWorld(p, t), t))))
                    return new($"「{y.Node.Name}」と「{x.Node.Name}」がぶつかりました。光速に近い物体の衝突は、まだ計算できません", $"\"{y.Node.Name}\" and \"{x.Node.Name}\" collided; collisions near the speed of light cannot be computed yet");
            }
        return null;
    }

    public WorldView Look()
    {
        if (seen is { } s && s.Step == steps)
            return s.View;
        var t = Time;
        var moving = items.Where(i => i.Moves).ToArray();
        // γ − 1 は、遅い物体で桁落ちしないように求める。
        static double Kinetic(Item i) => i.Mass * light * light * Vector3D.Dot(i.Beta, i.Beta) * i.Gamma * i.Gamma / (i.Gamma + 1);
        var view = new WorldView(
            moving.ToImmutableDictionary(i => i.Node.Id, i =>
            {
                var turn = i.Turn(t / i.Gamma);
                return new Pose(i.Center + i.Beta * (light * t) + turn.Rotate(i.Start.Position - i.Center), (turn * i.Start.Rotation).Normalized());
            }),
            moving.ToImmutableDictionary(i => i.Node.Id, i => new BodyReport(i.Beta * light, i.Spin * (1 / i.Gamma), i.Mass, Kinetic(i), 0) { Clock = (t / i.Gamma, i.Gamma) }),
            // 力が働かないので、運動量とエネルギーは変わらない。
            new(moving.Sum(Kinetic), 0, 0, 0, 0, 0, 0))
        {
            Approximations = [.. Approximations(t)],
        };
        seen = (steps, view);
        return view;
    }

    private IEnumerable<Approximation> Approximations(double t)
    {
        var fastest = items.Max(i => i.Beta.Length);
        yield return new(new("光速に近い物体", "Bodies near the speed of light"), new($"特殊相対論。最も速い物体は光速の {fastest:0.####} 倍", $"Special relativity; the fastest moves at {fastest:0.####} of the speed of light"), new("力が働かない間は厳密", "Exact while no force acts"));
        yield return new(new("見え方", "Appearance"), new("光が届くまでの遅れ、長さの縮み、ドップラー効果を含めて描く。照明の光は 6504 K の黒体、色は赤・緑・青の帯で表す", "Drawn with light delay, length contraction and the Doppler effect; lamps are 6504 K black bodies and colors are three bands"), new("目に見えない波長の色は分からない", "Colors outside the visible range are unknown"));
        yield return new(new("重力", "Gravity"), new("省く", "Neglected"), new("重力で変わる速さ ÷ 最も速い物体の速さ", "Speed gained from gravity ÷ fastest speed"), gravity * t / (fastest * light), 1e-3);
        if (soft)
            yield return new(new("物体の変形", "Deformation"), new("形は変わらないとみなす", "The shapes do not change"), new("ぶつかるまでは力が働かない", "No force acts before a collision"));
        if (warm)
            yield return new(new("熱", "Heat"), new("省く。温度は変わらないとみなす", "Neglected; temperatures stay the same"), new("物体が通り過ぎる間に、熱はほとんど伝わらない", "Heat hardly moves while a body passes by"));
    }
}
