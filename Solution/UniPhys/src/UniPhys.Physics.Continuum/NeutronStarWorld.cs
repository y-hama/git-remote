using System.Collections.Immutable;
using ILGPU.Runtime;
using UniPhys.Core;
using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Continuum;

/// <summary>自分の重力と圧力が釣り合う、とても重く小さい星。気体の動きと、時空そのものの動きを、一緒に解く。</summary>
/// <remarks>計算は、G = c = 太陽の質量 = 1 の単位で行う。</remarks>
public sealed class NeutronStarWorld : IWorld
{
    /// <summary>切り口の絵の、1辺の点の数と、始めの半径の何倍までを描くか。</summary>
    private const int side = 160;
    private const double range = 1.6;
    /// <summary>表面とみなす密度 ÷ 始めの中心の密度。地平面を探し直す間隔。</summary>
    private const double skin = 0.01, search = 2;

    private readonly SceneObject node;
    private readonly Pose pose;
    private readonly NeutronStar setting;
    private readonly RelativisticStar star;
    private readonly SpacetimeSolver solver;
    private readonly double tick;
    private Horizon? hole;
    private double sought = double.NegativeInfinity;
    private long steps;
    private (long Step, WorldView View)? seen;

    public static bool Fits(Scene scene) => Nodes(scene).Any();

    private static IEnumerable<SceneObject> Nodes(Scene scene) => scene.InTreeOrder().OfType<SceneObject>().Where(n => n.Trait(TraitKeys.NeutronStar) is not null);

    /// <exception cref="WorldException">一緒に計算できない物がある。</exception>
    public NeutronStarWorld(Scene scene, Accelerator accelerator)
    {
        node = Nodes(scene).First();
        if (scene.InTreeOrder().OfType<SceneObject>().FirstOrDefault(n => n.Id != node.Id && (n.Trait(TraitKeys.NeutronStar) ?? n.Trait(TraitKeys.StarPair) ?? n.Trait(TraitKeys.Universe) ?? n.Trait(TraitKeys.Stars) ?? n.Trait(TraitKeys.BlackHole) ?? n.Trait(TraitKeys.Dynamics)) is not null) is { } other)
            throw new WorldException(new(other.Id, null, new($"「{other.Name}」は、「中性子星」と同じシーンでは動かせません", $"\"{other.Name}\" cannot move in a scene with a neutron star")));
        (pose, setting) = (scene.WorldPose(node.Id), NeutronStar.Of(node.Trait(TraitKeys.NeutronStar)!));
        star = setting.Star;
        solver = StarStart.Solve(accelerator, star, setting.Cells, setting.Push);
        tick = solver.LongestStep;
        TimeStep = tick * RelativisticStar.Second;
    }

    public double TimeStep { get; }
    public LocalizedText? Halt { get; private set; }

    public void Dispose() => solver.Dispose();

    public void Step()
    {
        if (Halt is not null)
            return;
        solver.Step(tick);
        steps++;
    }

    public WorldView Look()
    {
        if (seen is { } s && s.Step == steps)
            return s.View;
        var read = solver.Read();
        var middle = read(0, 0, 0);
        if (!double.IsFinite(middle.Lapse))
            Halt = new("計算が不安定になり、続けられません", "The computation became unstable and cannot continue");
        else if (middle.Lapse < 0.2 && solver.Time - sought >= search)
        {
            sought = solver.Time;
            hole = Horizon.Find(solver.Snapshot(), Vector3D.Zero, hole?.Shape ?? Horizon.Sphere(0.8 * star.Mass)) ?? hole;
        }
        var (even, radius) = Edge(read);
        var surface = hole is { } h ? Merger.Draw(pose, RelativisticStar.Meter, [(h.Center, h.Radius)]) : NeutronStar.Draw(pose, setting.Inside ? 0 : even);
        if (setting.Inside && Halt is null)
            surface = surface with { Slice = Cut(read) };
        var report = hole is null
            ? new NeutronStarReport(radius * RelativisticStar.Meter, middle.Gas!.Value.Density * RelativisticStar.Dense, middle.Lapse, null)
            : new NeutronStarReport(2 * hole.Mass * RelativisticStar.Meter, null, null, hole.Mass * StarField.Sun);
        var cells = (long)Math.Pow(solver.Grid.Count(true), 3);
        var view = new WorldView(ImmutableDictionary<Guid, Pose>.Empty.Add(node.Id, pose),
            ImmutableDictionary<Guid, BodyReport>.Empty.Add(node.Id, new(Vector3D.Zero, Vector3D.Zero, star.Mass * StarField.Sun, 0, 0) { NeutronStar = report }),
            new(0, 0, 0, double.NaN, double.NaN, double.NaN, (int)cells, 1, 0))
        {
            Surfaces = ImmutableDictionary<Guid, Surface>.Empty.Add(node.Id, surface),
            Approximations = [.. Approximations()],
        };
        seen = (steps, view);
        return view;
    }

    /// <summary>星の表面の、計算の座標での半径と、表面積から求めた半径。星は球のままなので、x 軸に最も近い格子の並びの上で探す。</summary>
    private (double Even, double Radius) Edge(Func<int, int, int, SpacetimePoint> read)
    {
        var level = skin * star.Density;
        var outer = 0.0;
        for (var i = solver.Grid.Count(true) - 4; i >= 0; i--)
        {
            var (p, place) = (read(i, 0, 0), solver.Center(i, 0, 0).Length);
            var density = p.Gas!.Value.Density;
            if (density >= level)
            {
                // 表面の近くの密度は、表面までの距離に比例して減る。内側の2点の傾きを延ばす。
                var inner = Math.Max(i - 1, 0);
                var fall = i == 0 ? 0 : (read(inner, 0, 0).Gas!.Value.Density - density) / (place - solver.Center(inner, 0, 0).Length);
                var even = fall > 0 ? Math.Min(place + (density - level) / fall, Math.Max(outer, place)) : place;
                // 線に垂直な向きの長さは、γ_yy。
                return (even, even * Math.Sqrt(p.Shape[3] / p.Shrink));
            }
            outer = place;
        }
        return (0, 0);
    }

    /// <summary>中心を通る面の密度。明るいほど濃い。薄い外側も見えるよう、平方根を色にする。</summary>
    private FieldSlice Cut(Func<int, int, int, SpacetimePoint> read)
    {
        var n = solver.Grid.Count(true);
        var values = new float[n * n];
        Parallel.For(0, n, j =>
        {
            for (var i = 0; i < n; i++)
                values[j * n + i] = (float)Math.Sqrt(read(i, j, 0).Gas!.Value.Density / star.Density);
        });
        var picture = PlanePicture.Spread(solver.Grid, values, range * star.Even, side);
        for (var i = 0; i < picture.Length; i++)
            picture[i] = Math.Clamp(picture[i], 0, 1);
        var size = 2 * range * star.Even * RelativisticStar.Meter;
        return new(pose, size, size, side, side, picture, star.Density * RelativisticStar.Dense, true);
    }

    private IEnumerable<Approximation> Approximations()
    {
        yield return new(new("時空と気体", "Spacetime and gas"), new("アインシュタイン方程式と、相対論的な流体の式を、一緒に格子の上で解く", "The Einstein equations and those of a relativistic fluid are solved together on a grid"),
            new("格子の幅 ÷ 星の半径", "Grid spacing ÷ radius of the star"), solver.Grid.Finest / star.Even, 0.1)
        {
            Advice = new("星の中の格子が粗すぎます。「計算の細かさ」を上げてください", "The grid inside the star is too coarse; use a finer one"),
        };
        yield return new(new("星の物質", "Matter of the star"), new("圧力 = 100 × 密度²（太陽の質量の単位）の気体とみなす。よく使われる目安の式で、本当の中性子星の物質は、まだよくわかっていない", "A gas whose pressure is 100 × density² (in solar units), a common model; the true matter of neutron stars is not yet well known"), new("支えられる最も重い星は、太陽の 1.64 倍になる", "The heaviest star it can hold up has 1.64 solar masses"));
        yield return new(new("対称", "Symmetry"), new("回らない星とし、上下、左右、前後に対称とみなして8分の1だけを解く", "The star does not rotate and only one eighth is solved, by symmetry"), new("重力波は出ない", "It gives off no gravitational waves"));
        yield return new(new("位置", "Positions"), new("計算の座標で描くので、星の大きさは、表面積から求めた半径とは違って見える", "Drawn in the coordinates of the computation, so the star looks different in size from the radius found from its area"), new("状態に出す半径は、座標によらない", "The radius listed in the state does not depend on the coordinates"));
    }
}
