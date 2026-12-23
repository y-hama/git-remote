using System.Collections.Immutable;
using ILGPU.Runtime;
using UniPhys.Core;
using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Continuum;

/// <summary>2つの中性子星が、重力波を出しながら近づいて、ぶつかる。気体の動きと、時空そのものの動きを、一緒に解く。</summary>
/// <remarks>計算は、G = c = 太陽の質量 = 1 の単位で行う。軌道の面の上下は対称。</remarks>
public sealed class StarPairWorld : IWorld
{
    /// <summary>絵の1辺の点の数と、星の位置と地平面を求め直す間隔。</summary>
    private const int side = 200;
    private const double follow = 3, search = 5;
    /// <summary>表面とみなす密度 ÷ 始めの最も濃い所の密度。</summary>
    private const double skin = 0.01;
    /// <summary>波を最も濃い色で描く、Ψ4 × 距離 × 全質量。</summary>
    private const double full = 0.005;

    private readonly SceneObject node;
    private readonly Pose pose;
    private readonly StarPair setting;
    private readonly Accelerator accelerator;
    private SpacetimeSolver solver;
    /// <summary>計算の格子を細かくした時刻。</summary>
    private double? refined;
    private readonly double tick, whole, dense;
    /// <summary>2つの星の、密度の重みを付けた中心。</summary>
    private readonly Vector3D[] centers;
    private bool joined;
    private Horizon? hole;
    private double followed;
    private long steps;
    private (long Step, WorldView View)? seen;

    public static bool Fits(Scene scene) => Nodes(scene).Any();

    private static IEnumerable<SceneObject> Nodes(Scene scene) => scene.InTreeOrder().OfType<SceneObject>().Where(n => n.Trait(TraitKeys.StarPair) is not null);

    /// <exception cref="WorldException">一緒に計算できない物がある。</exception>
    public StarPairWorld(Scene scene, Accelerator accelerator)
    {
        node = Nodes(scene).First();
        string[] others = [TraitKeys.StarPair, TraitKeys.Merger, TraitKeys.NeutronStar, TraitKeys.Universe, TraitKeys.Stars, TraitKeys.BlackHole, TraitKeys.Dynamics];
        if (scene.InTreeOrder().OfType<SceneObject>().FirstOrDefault(n => n.Id != node.Id && others.Any(o => n.Trait(o) is not null)) is { } other)
            throw new WorldException(new(other.Id, null, new($"「{other.Name}」は、「ぶつかる中性子星」と同じシーンでは動かせません", $"\"{other.Name}\" cannot move in a scene with colliding neutron stars")));
        (pose, setting) = (scene.WorldPose(node.Id), StarPair.Of(node.Trait(TraitKeys.StarPair)!));
        var data = new StarPairData([new(setting.First, setting.FirstPlace, setting.Push), new(setting.Second, setting.SecondPlace, setting.Push * -1)], 64);
        (whole, dense, centers) = (data.Mass, Math.Max(setting.First.Density, setting.Second.Density), [setting.FirstPlace, setting.SecondPlace]);
        this.accelerator = accelerator;
        solver = StarStart.Solve(accelerator, setting, data);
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
        var parts = (int)Math.Ceiling(tick / solver.LongestStep - 1e-9);
        for (var i = 0; i < parts; i++)
            solver.Step(tick / parts);
        steps++;
        if (Time - followed < (refined is null ? follow : search))
            return;
        followed = Time;
        var read = solver.Read();
        if (refined is not null)
            Search(read);
        else if (!joined)
            Follow(read);
        else if (Slowest(read) < 0.4)
        {
            var old = solver;
            (refined, solver) = (Time, StarStart.Finer(accelerator, setting, old.Snapshot()));
            old.Dispose();
        }
    }

    /// <summary>できたブラックホールの地平面を求め直す。</summary>
    private void Search(Func<int, int, int, SpacetimePoint> read)
    {
        if (!(Slowest(read) < 0.25))
            return;
        var now = solver.Snapshot();
        if (Horizon.Find(now, Vector3D.Zero, hole?.Shape ?? Horizon.Sphere(0.6 * whole), 1e-3, 150) is not { } found)
            return;
        hole = found;
        // 地平面の十分に内側の気体は、外へ影響しない。中心に積もると計算が壊れるので、取り除く。
        Vector3D[] ways = [Vector3D.UnitX, Vector3D.UnitY, Vector3D.UnitZ, Vector3D.UnitX * -1, Vector3D.UnitY * -1];
        solver.Still = Math.Max(0.05, 0.7 * ways.Min(w => now.Lapse(found.Center + w * found.Radius(w))));
    }

    private double Time => (refined ?? 0) + solver.Time;

    /// <summary>最も遅い時計の進み。</summary>
    private double Slowest(Func<int, int, int, SpacetimePoint> read)
    {
        var (n, least) = (solver.Grid.Cells, 1.0);
        for (var j = 0; j < n; j++)
            for (var i = 0; i < n; i++)
                least = Math.Min(least, read(i, j, 0).Lapse);
        return least;
    }

    /// <summary>気体のある所を、近い方の星に分けて、それぞれの中心を求め直す。</summary>
    private void Follow(Func<int, int, int, SpacetimePoint> read)
    {
        var n = solver.Grid.Cells;
        var (sums, weights) = (new Vector3D[] { default, default }, new double[2]);
        for (var j = 0; j < n; j++)
            for (var i = 0; i < n; i++)
            {
                var density = read(i, j, 0).Gas!.Value.Density;
                if (!(density > 0.1 * dense))
                    continue;
                var p = solver.Center(i, j, 0);
                var place = new Vector3D(p.X, p.Y, 0);
                var near = (place - centers[0]).Length < (place - centers[1]).Length ? 0 : 1;
                var weight = density * Area(i, j);
                (sums[near], weights[near]) = (sums[near] + place * weight, weights[near] + weight);
            }
        for (var s = 0; s < 2; s++)
            if (weights[s] > 0)
                centers[s] = sums[s] * (1 / weights[s]);
        // 間の気体が星の中ほど濃くなったら、1つになったとみなす。
        var middle = (centers[0] + centers[1]) * 0.5;
        joined = weights.Min() == 0 || Thick(read, middle) > 0.5 * Math.Min(Thick(read, centers[0]), Thick(read, centers[1]));
    }

    private double Area(int i, int j) => solver.Grid.Map(solver.Grid.Offset(i, false), 0).First * solver.Grid.Map(solver.Grid.Offset(j, false), 1).First;

    /// <summary>格子の間の密度。向きごとに直線でつなぐ。</summary>
    private double Thick(Func<int, int, int, SpacetimePoint> read, Vector3D p)
    {
        var grid = solver.Grid;
        double[] at = [grid.IndexOf(p.X, 0) - grid.Offset(0, false), grid.IndexOf(p.Y, 1) - grid.Offset(0, false), Math.Max(grid.IndexOf(Math.Abs(p.Z), 2) - grid.Offset(0, true), 0)];
        int[] most = [grid.Cells - 2, grid.Cells - 2, grid.Count(true) - 2];
        var (i, j, k) = (Math.Clamp((int)at[0], 0, most[0]), Math.Clamp((int)at[1], 0, most[1]), Math.Clamp((int)at[2], 0, most[2]));
        var sum = 0.0;
        for (var c = 0; c < 2; c++)
            for (var b = 0; b < 2; b++)
                for (var a = 0; a < 2; a++)
                    sum += (a == 0 ? 1 - at[0] + i : at[0] - i) * (b == 0 ? 1 - at[1] + j : at[1] - j) * (c == 0 ? 1 - at[2] + k : at[2] - k) * read(i + a, j + b, k + c).Gas!.Value.Density;
        return sum;
    }

    /// <summary>中心から外へ進み、密度が表面の値より薄くなる所までの距離。</summary>
    private double Edge(Func<int, int, int, SpacetimePoint> read, Vector3D center, Vector3D direction)
    {
        var (level, step) = (skin * dense, solver.Grid.Finest / 2);
        var (last, before) = (0.0, double.PositiveInfinity);
        for (var r = 0.0; r < setting.Range; r += step)
        {
            var density = Thick(read, center + direction * r);
            if (density < level)
                return r == 0 ? 0 : last + step * (before - level) / (before - density);
            (last, before) = (r, density);
        }
        return last;
    }

    public WorldView Look()
    {
        if (seen is { } s && s.Step == steps)
            return s.View;
        var read = solver.Read();
        var (top, slow, rest) = Survey(read);
        if (!double.IsFinite(slow))
            Halt = new("計算が不安定になり、続けられません", "The computation became unstable and cannot continue");
        Surface surface;
        if (hole is { } h)
            surface = Merger.Draw(pose, RelativisticStar.Meter, [(h.Center, h.Radius)]);
        else if (setting.View == "inside" || Halt is not null)
            // 切り口が隠れないように、表面は描かない。
            surface = Merger.Draw(pose, RelativisticStar.Meter, [(Vector3D.Zero, _ => 0)]);
        else if (joined)
            surface = Merger.Draw(pose, RelativisticStar.Meter, [(Vector3D.Zero, n => Edge(read, Vector3D.Zero, n))]);
        else
            surface = Merger.Draw(pose, RelativisticStar.Meter, [.. centers.Select(c => (c, (Func<Vector3D, double>)(n => Edge(read, c, n))))]);
        if (setting.View != "surface" && Halt is null)
            surface = surface with { Slice = Cut(read) };
        var report = new StarPairReport(joined ? 0 : (centers[0] - centers[1]).Length * RelativisticStar.Meter, top * RelativisticStar.Dense, slow, hole?.Mass * StarField.Sun, hole?.Turn, rest * StarField.Sun);
        var view = new WorldView(ImmutableDictionary<Guid, Pose>.Empty.Add(node.Id, pose),
            ImmutableDictionary<Guid, BodyReport>.Empty.Add(node.Id, new(Vector3D.Zero, Vector3D.Zero, whole * StarField.Sun, 0, 0) { StarPair = report }),
            new(0, 0, 0, double.NaN, double.NaN, double.NaN, solver.Grid.Cells * solver.Grid.Cells * solver.Grid.Count(true), 1, 0))
        {
            Surfaces = ImmutableDictionary<Guid, Surface>.Empty.Add(node.Id, surface),
            Approximations = [.. Approximations()],
        };
        seen = (steps, view);
        return view;
    }

    /// <summary>最も濃い所の密度、最も遅い時計の進み、粒子の質量の合計。ブラックホールの中は除く。</summary>
    private (double Top, double Slow, double Left) Survey(Func<int, int, int, SpacetimePoint> read)
    {
        var (grid, gate) = (solver.Grid, new Lock());
        var (top, slow, rest) = (0.0, 1.0, 0.0);
        Parallel.For(0, grid.Count(true), k =>
        {
            var (most, least, sum) = (0.0, 1.0, 0.0);
            var tall = 2 * grid.Map(grid.Offset(k, true), 2).First;
            for (var j = 0; j < grid.Cells; j++)
                for (var i = 0; i < grid.Cells; i++)
                {
                    var p = read(i, j, k);
                    // NaN も伝わるように、小さい方を選ぶ。
                    least = Math.Min(least, double.IsFinite(p.Bend) ? p.Lapse : double.NaN);
                    var (density, flow) = (p.Gas!.Value.Density, p.Gas.Value.Flow);
                    if (density < 1e-5 * dense)
                        continue;
                    var place = solver.Center(i, j, k) - (hole?.Center ?? default);
                    if (hole is not null && place.Length < hole.Radius(place * (1 / place.Length)))
                        continue;
                    var g = p.Shape;
                    var square = (g[0] * flow.X * flow.X + g[3] * flow.Y * flow.Y + g[5] * flow.Z * flow.Z + 2 * (g[1] * flow.X * flow.Y + g[2] * flow.X * flow.Z + g[4] * flow.Y * flow.Z)) / p.Shrink;
                    most = Math.Max(most, density);
                    sum += density * Math.Sqrt(1 + square) * Math.Pow(p.Shrink, -1.5) * Area(i, j) * tall;
                }
            lock (gate)
                (top, slow, rest) = (Math.Max(top, most), Math.Min(slow, least), rest + sum);
        });
        return (top, slow, rest);
    }

    /// <summary>軌道の面の絵。密度は、薄い尾も見えるように、3乗根を色にする。</summary>
    private FieldSlice Cut(Func<int, int, int, SpacetimePoint> read)
    {
        var (range, waves) = (setting.Range, setting.View == "waves");
        float[] picture;
        if (waves)
            picture = PlanePicture.Waves(solver, whole, 6 * whole, full, range, side);
        else
        {
            // これより薄い気体は、ほとんど見えなくする。
            const double thin = 1e-4;
            var n = solver.Grid.Cells;
            var values = new float[n * n];
            Parallel.For(0, n, j =>
            {
                for (var i = 0; i < n; i++)
                    values[j * n + i] = (float)(Math.Cbrt(read(i, j, 0).Gas!.Value.Density / dense + thin) - Math.Cbrt(thin));
            });
            picture = PlanePicture.Spread(solver.Grid, values, range, side);
            for (var i = 0; i < picture.Length; i++)
                picture[i] = Math.Clamp(picture[i], 0, 1);
        }
        var size = 2 * range * RelativisticStar.Meter;
        return new(pose, size, size, side, side, picture, waves ? full : dense * RelativisticStar.Dense, true);
    }

    private IEnumerable<Approximation> Approximations()
    {
        yield return new(new("時空と気体", "Spacetime and gas"), new("アインシュタイン方程式と、相対論的な流体の式を、一緒に格子の上で解く", "The Einstein equations and those of a relativistic fluid are solved together on a grid"),
            new("格子の幅 ÷ 小さい方の星の半径", "Grid spacing ÷ radius of the smaller star"), solver.Grid.Finest / Math.Min(setting.First.Even, setting.Second.Even), 0.17)
        {
            Advice = new("星の中の格子が粗すぎます。「計算の細かさ」を上げるか、始めの間隔を狭くしてください", "The grid inside the stars is too coarse; use a finer one or start the stars closer"),
        };
        yield return new(new("始めの時空", "Starting spacetime"), new("始めの星は、1つだけで釣り合っている形のまま置く。相手の引力でできるはずの細長いゆがみと、それまでに出たはずの重力波は含まない", "The stars start in the shape they have alone, without the tidal stretching by the partner and without the earlier waves"),
            new("(大きい方の星の半径 ÷ 始めの間隔)³", "(Radius of the larger star ÷ starting distance)³"), Math.Pow(Math.Max(setting.First.Even, setting.Second.Even) / setting.Apart, 3), 0.1);
        yield return new(new("星の物質", "Matter of the stars"), new("圧力 = 100 × 密度²（太陽の質量の単位）の気体とみなす。ぶつかって熱くなる分は、圧力 = 密度 × 内部エネルギーとする。本当の中性子星の物質は、まだよくわかっていない", "A gas whose pressure is 100 × density² (in solar units), heated by shocks as pressure = density × internal energy; the true matter of neutron stars is not yet well known"), new("支えられる最も重い星は、太陽の 1.64 倍になる", "The heaviest star it can hold up has 1.64 solar masses"));
        yield return new(new("省いたもの", "Left out"), new("磁場、ニュートリノ、原子核の反応、光", "Magnetic fields, neutrinos, nuclear reactions and light"), new("ぶつかるまでの動きと重力波には、ほとんど影響しない", "They hardly affect the motion and the waves up to the collision"));
    }
}
