using System.Collections.Immutable;
using ILGPU.Runtime;
using UniPhys.Core;
using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Continuum;

/// <summary>膨張する宇宙から切り取った球。物質が引き合い、わずかなむらから銀河の集まりと網目模様が育つ。</summary>
/// <remarks>
/// 一様な球の中では、外の物質の引力が打ち消し合う（Birkhoff の定理）。そのため、実際の距離で万有引力と暗黒エネルギーの反発を解くだけで、
/// 球は Friedmann 方程式のとおりに膨張する。膨張を外から与えないので、むらが育つ動きと同じ計算で確かめられる。
/// 計算は、今の半径、全質量、重力定数を1とする単位で行う。
/// </remarks>
public sealed class UniverseWorld : IWorld
{
    /// <summary>1回の計算の間に膨張する割合の上限（始まりの時）と、力を丸める長さ ÷ 点の間隔（どちらも膨張とともに伸びる）。</summary>
    private const double growth = 0.01, blur = 0.04;
    /// <summary>始めの1ステップを、いくつに分けて計算するか。</summary>
    private const int pieces = 4;
    private const double light = Electromagnetism.LightSpeed;

    private readonly SceneObject node;
    private readonly Pose pose;
    private readonly UniverseField field;
    private readonly StarSolver solver;
    private readonly double mass, speed, tick, begin, background, spread;
    private readonly bool pattern;
    private long steps;
    private (long Step, WorldView View)? seen;

    public static bool Fits(Scene scene) => Nodes(scene).Any();

    private static IEnumerable<SceneObject> Nodes(Scene scene) => scene.InTreeOrder().OfType<SceneObject>().Where(n => n.Trait(TraitKeys.Universe) is not null);

    /// <exception cref="WorldException">点が多すぎるか、一緒に計算できない物がある。</exception>
    public UniverseWorld(Scene scene, Accelerator accelerator)
    {
        node = Nodes(scene).First();
        if (scene.InTreeOrder().OfType<SceneObject>().FirstOrDefault(n => n.Id != node.Id && (n.Trait(TraitKeys.Universe) ?? n.Trait(TraitKeys.Stars) ?? n.Trait(TraitKeys.BlackHole) ?? n.Trait(TraitKeys.Dynamics)) is not null) is { } other)
            throw new WorldException(new(other.Id, null, new($"「{other.Name}」は、「膨張する宇宙」と同じシーンでは動かせません", $"\"{other.Name}\" cannot move in a scene with an expanding universe")));
        var trait = node.Trait(TraitKeys.Universe)!;
        var limit = accelerator.AcceleratorType == AcceleratorType.CPU ? 40_000 : 200_000;
        if (trait.Real("count") > limit)
            throw new WorldException(new(node.Id, "universe.count", new($"点が多すぎます。このデバイスでは {limit:N0} 個までです", $"Too many points; this device allows {limit:N0}")));
        field = UniverseField.Of(trait);
        var space = field.Space;
        if (!(space.Rate(field.Start) > 0 && Enumerable.Range(1, 200).All(i => space.Rate(field.Start + (1 - field.Start) * i / 200) > 0)))
            throw new WorldException(new(node.Id, "universe.darkEnergy", new("この割合では、宇宙が今の大きさまで膨張しません。暗黒エネルギーを減らすか、物質を変えてください", "A universe with these shares never reaches its present size; use less dark energy or change the matter")));
        (pose, pattern) = (scene.WorldPose(node.Id), trait.Text("display") == "pattern");
        mass = field.PointMass * field.Places.Length;
        speed = Math.Sqrt(StarField.Gravity * mass / field.Radius);
        var clock = field.Radius / speed;
        var (rate, grown, pace) = (space.Rate(field.Start) * clock, space.Growth(field.Start), space.GrowthRate(field.Start));
        begin = space.Age(field.Start);
        background = space.Dark * space.Rate(1) * space.Rate(1) * clock * clock;
        // 点の集まりは、自分自身を引かない分だけ、同じ重さの一様な物質より引力が弱い。初めのわずかな差は膨張の間に大きく育つので、むらの無い並びの全体の引力が、一様な物質の値になるよう合わせる。
        double pull, even;
        using (var plain = new StarSolver(accelerator, [.. field.Places.Select(p => new Star(1.0 / field.Places.Length, p * (1 / field.Radius), default))], softening: blur * field.Spacing / field.Radius))
            (pull, even) = (-plain.Totals().Potential, 4 * Math.PI / 3 / (field.Places.Length * Math.Pow(field.Spacing / field.Radius, 3)) * field.Places.Average(p => Vector3D.Dot(p, p)) / (field.Radius * field.Radius));
        // 膨張に乗って遠ざかる速さに、むらが育つ速さを足す。
        solver = new(accelerator, [.. field.Places.Select((p, i) =>
        {
            var (at, move) = (p * (field.Start / field.Radius), field.Moves[i] * (field.Start * grown / field.Radius));
            return new Star(1.0 / field.Places.Length, at + move, (at + move * (1 + pace)) * rate);
        })], even / pull, blur * field.Spacing * field.Start / field.Radius, background: background);
        tick = pieces * growth / rate;
        TimeStep = tick * clock;
        spread = Spread(solver.Read());
    }

    public double TimeStep { get; }
    public LocalizedText? Halt { get; private set; }

    public void Dispose() => solver.Dispose();

    public void Step()
    {
        if (Halt is not null)
            return;
        // 始まりの頃は膨張が速いので、細かく分ける。
        var parts = Math.Max(1, (int)Math.Ceiling(TimeStep * field.Space.Rate(field.Space.Scale(begin + steps * TimeStep)) / growth));
        for (var i = 1; i <= parts; i++)
        {
            solver.Soften(blur * field.Spacing * field.Space.Scale(begin + (steps + (double)i / parts) * TimeStep) / field.Radius);
            solver.Step(tick / parts);
        }
        steps++;
    }

    /// <summary>中心からの距離の、2乗の平均の平方根。</summary>
    private static double Spread(Star[] stars) => Math.Sqrt(stars.Average(s => Vector3D.Dot(s.Position, s.Position)));

    /// <summary>運動エネルギーと、引力と暗黒エネルギーの位置エネルギー。</summary>
    private (double Kinetic, double Potential) Energy(Star[] stars)
    {
        var (kinetic, potential, _) = solver.Totals();
        return (kinetic, potential - background / 2 * stars.Sum(s => s.Mass * Vector3D.Dot(s.Position, s.Position)));
    }

    public WorldView Look()
    {
        if (seen is { } s && s.Step == steps)
            return s.View;
        var (stars, space) = (solver.Read(), field.Space);
        var (kinetic, potential) = Energy(stars);
        if (!double.IsFinite(kinetic + potential))
            Halt = new("計算が不安定になり、続けられません", "The computation became unstable and cannot continue");
        var age = begin + steps * TimeStep;
        var a = space.Scale(age);
        // 膨張を除いて見る時は、今の大きさにそろえる。
        Vector3D[] spreadOut = [.. stars.Select(p => p.Position * (field.Radius / a))];
        var (unit, momentum) = (mass * speed * speed, stars.Aggregate(Vector3D.Zero, (sum, p) => sum + p.Velocity * p.Mass));
        // 力を丸める長さを膨張とともに伸ばすので、エネルギーは保存の確かめに使えない。代わりに、膨張の式との差を示す。
        var report = new UniverseReport(age, a, space.Rate(a), field.Radius * a * space.Rate(a), Spread(stars) / spread * field.Start / a - 1);
        var view = new WorldView(ImmutableDictionary<Guid, Pose>.Empty.Add(node.Id, pose),
            ImmutableDictionary<Guid, BodyReport>.Empty.Add(node.Id, new(Vector3D.Zero, Vector3D.Zero, mass, kinetic * unit, 0) { Universe = report }),
            new(kinetic * unit, 0, 0, momentum.Length / stars.Sum(p => p.Mass * p.Velocity.Length), double.NaN, double.NaN, 0, stars.Length, potential * unit))
        {
            Surfaces = ImmutableDictionary<Guid, Surface>.Empty.Add(node.Id, UniverseField.Draw(field, spreadOut, [.. spreadOut.Select(p => pose.Transform(pattern ? p : p * a))])),
            Approximations = [.. Approximations(a)],
        };
        seen = (steps, view);
        return view;
    }

    private IEnumerable<Approximation> Approximations(double a)
    {
        yield return new(new($"物質（{field.Places.Length:N0} 点）", $"Matter ({field.Places.Length:N0} points)"), new($"1つの点が、太陽 {field.PointMass / StarField.Sun:G3} 個分の物質（原子と暗黒物質）を表す", $"Each point stands for {field.PointMass / StarField.Sun:G3} suns of atoms and dark matter"),
            new("点の間隔より細かい模様は現れない", "Patterns finer than the spacing of the points do not appear"));
        yield return new(new("重力と膨張", "Gravity and expansion"), new("ニュートンの万有引力と、距離に比例する暗黒エネルギーの反発。一様な球では、一般相対論（Friedmann 方程式）と同じ膨張になる", "Newtonian gravity and the push of dark energy, proportional to distance; for a uniform sphere the expansion equals that of general relativity"),
            new("(端が遠ざかる速さ ÷ c)²", "(Speed of the edge ÷ c)²"), Math.Pow(field.Radius * a * field.Space.Rate(a) / light, 2), 0.01)
        {
            Advice = new("範囲が広く、端が光速に近い速さで遠ざかるため、ニュートンの重力では正しく扱えません。半径を小さくしてください", "The region is so large that its edge recedes near the speed of light; use a smaller radius"),
        };
        yield return new(new("球の外", "Outside the sphere"), new("一様な物質が続くとみなす。端の近くでは、外の銀河の集まりに引かれる効果が無い", "Taken as uniform; matter near the edge does not feel clusters outside"), new("一様な外側の引力は、球の中では打ち消し合う", "The pull of a uniform outside cancels within the sphere"));
        yield return new(new("光とニュートリノの重さ", "Weight of light and neutrinos"), new("省く", "Neglected"), new("光の重さ ÷ 物質の重さ（始まりの時）", "Light ÷ matter at the start"), 9.2e-5 / field.Space.Matter / field.Start, 0.02)
        {
            Advice = new("始まりが早すぎて、光の重さを無視できません。始まりの赤方偏移を小さくしてください", "The start is so early that the weight of light matters; use a smaller starting redshift"),
        };
        yield return new(new("ガス、星、銀河の誕生", "Gas, stars and birth of galaxies"), new("省く。物質の集まる所だけが分かる", "Neglected; only where matter gathers is shown"), new("大きな模様は、物質の8割以上を占める暗黒物質の引力で決まる", "The large pattern is set by the gravity of dark matter, over 80% of the matter"));
    }
}
