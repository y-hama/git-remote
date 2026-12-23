using System.Collections.Immutable;
using ILGPU.Runtime;
using UniPhys.Core;
using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Continuum;

/// <summary>2つのブラックホールの合体。何も無い空間のアインシュタイン方程式を、時間を追って直接解く（数値相対論）。</summary>
/// <remarks>計算は、G = c = 全質量 = 1 の単位で行う。自転の軸は軌道の面に垂直なので、面の上下は対称。</remarks>
public sealed class MergerWorld : IWorld
{
    /// <summary>計算する範囲の端までの距離、地平面を探し直す間隔。</summary>
    private const double reach = 32, search = 1;
    /// <summary>外へ行くほど格子の幅を広げる割合。大きいほど中央を細かくできるが、遠くの波が粗くなる。</summary>
    private const double widening = 0.2;
    /// <summary>波を描く面の1辺の点の数。</summary>
    private const int side = 160;
    /// <summary>波を最も濃い色で描く、Ψ4 × 距離。これより近い所では、波ではなく、ブラックホールのまわりの曲がりそのものなので描かない。</summary>
    private const double full = 0.02, near = 6;

    private readonly SceneObject node;
    private readonly Pose pose;
    private readonly Merger merger;
    private readonly SpacetimeSolver solver;
    private readonly double tick, whole;
    private readonly double[] start = [0, 0];
    private readonly bool waves;
    private readonly Vector3D[] centers;
    private readonly Horizon?[] horizons = new Horizon?[2];
    private readonly double[] masses = [0, 0];
    private Horizon? merged;
    private double sought = double.NegativeInfinity;
    private long steps;
    private (long Step, WorldView View)? seen;

    public static bool Fits(Scene scene) => Nodes(scene).Any();

    private static IEnumerable<SceneObject> Nodes(Scene scene) => scene.InTreeOrder().OfType<SceneObject>().Where(n => n.Trait(TraitKeys.Merger) is not null);

    /// <exception cref="WorldException">一緒に計算できない物がある。</exception>
    public MergerWorld(Scene scene, Accelerator accelerator)
    {
        node = Nodes(scene).First();
        if (scene.InTreeOrder().OfType<SceneObject>().FirstOrDefault(n => n.Id != node.Id && (n.Trait(TraitKeys.Merger) ?? n.Trait(TraitKeys.Universe) ?? n.Trait(TraitKeys.Stars) ?? n.Trait(TraitKeys.BlackHole) ?? n.Trait(TraitKeys.Dynamics)) is not null) is { } other)
            throw new WorldException(new(other.Id, null, new($"「{other.Name}」は、「合体するブラックホール」と同じシーンでは動かせません", $"\"{other.Name}\" cannot move in a scene with merging black holes")));
        var trait = node.Trait(TraitKeys.Merger)!;
        (pose, merger, waves) = (scene.WorldPose(node.Id), Merger.Of(trait), trait.Text("display") == "waves");
        MergerHole[] pair = [merger.First, merger.Second];
        centers = [pair[0].Position, pair[1].Position];
        var data = Prepare(pair, merger.Momentum);
        whole = data.Mass;

        // 小さい方のブラックホールを解ける細かさで、2つとも入る範囲を等間隔にする。
        var still = merger.Momentum == Vector3D.Zero && pair.All(h => h.Spin == 0);
        solver = new(accelerator, SpacetimeGrid.Fitted(merger.Cells, reach, pair.Max(h => h.Position.Length) + 0.15, 0.2, widening, still), data.At);
        tick = solver.LongestStep;
        TimeStep = tick * merger.Unit / Electromagnetism.LightSpeed;
        for (var i = 0; i < 2; i++)
            start[i] = data.MassOf(i);
    }

    /// <summary>それぞれの質量が望みの値になる、始めの時空を求める。</summary>
    private static PunctureData Prepare(MergerHole[] pair, Vector3D push)
    {
        double[] bare = [pair[0].Mass, pair[1].Mass];
        for (var turn = 0; ; turn++)
        {
            var data = new PunctureData([.. pair.Select((h, i) => new Puncture(bare[i], h.Position, i == 0 ? push : push * -1, new(0, 0, h.Spin * h.Mass * h.Mass)))]);
            if (turn == 6 || Enumerable.Range(0, 2).All(i => Math.Abs(data.MassOf(i) / pair[i].Mass - 1) < 1e-3))
                return data;
            for (var i = 0; i < 2; i++)
                bare[i] *= pair[i].Mass / data.MassOf(i);
        }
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
        if (steps % 5 == 0)
            Follow(5 * tick);
    }

    /// <summary>ブラックホールの中心は、座標の流れに乗って動く。</summary>
    private void Follow(double time)
    {
        var space = solver.Snapshot();
        for (var i = 0; i < 2; i++)
        {
            var move = space.Shift(centers[i]);
            var middle = centers[i] - move * (time / 2);
            centers[i] -= space.Shift(middle) * time;
        }
    }

    /// <summary>地平面を探す。見つからない間は、前の形のまま。</summary>
    private void Seek(SpacetimeSnapshot space)
    {
        sought = space.Time;
        var apart = (centers[0] - centers[1]).Length;
        if (merged is not null || apart < 2)
            merged = Horizon.Find(space, Vector3D.Zero, merged?.Shape ?? Horizon.Sphere(Math.Max(1.2, apart * 0.8)), 1e-3, merged is null ? 100 : 200) ?? merged;
        if (merged is not null)
            return;
        Parallel.For(0, 2, i => horizons[i] = Horizon.Find(space, centers[i], horizons[i]?.Shape ?? Horizon.Sphere(0.9 * (i == 0 ? merger.First : merger.Second).Mass), 1e-3, 100) ?? horizons[i]);
    }

    public WorldView Look()
    {
        if (seen is { } s && s.Step == steps)
            return s.View;
        var space = solver.Snapshot();
        if (!double.IsFinite(space.Lapse(new(0.1, 0.1, 0.1))))
            Halt = new("計算が不安定になり、続けられません", "The computation became unstable and cannot continue");
        else if (space.Time - sought >= search)
            Seek(space);
        Surface surface;
        if (merged is { } m)
            surface = Merger.Draw(pose, merger.Unit, [(m.Center, m.Radius)]);
        else
            surface = Merger.Draw(pose, merger.Unit, [.. centers.Select((c, i) => (c, horizons[i] is { } h ? (Func<Vector3D, double>)h.Radius : _ => (i == 0 ? merger.First : merger.Second).Mass / 2))]);
        if (waves && Halt is null)
            surface = surface with { Slice = Waves() };
        var mass = merger.Mass;
        var report = new MergerReport(merged is null ? (centers[0] - centers[1]).Length * merger.Unit : 0,
            merged is null ? (horizons[0]?.Mass ?? start[0]) * mass : null, merged is null ? (horizons[1]?.Mass ?? start[1]) * mass : null,
            merged?.Mass * mass, merged?.Turn, merged is null ? null : whole * mass - merged.Mass * mass);
        var view = new WorldView(ImmutableDictionary<Guid, Pose>.Empty.Add(node.Id, pose),
            ImmutableDictionary<Guid, BodyReport>.Empty.Add(node.Id, new(Vector3D.Zero, Vector3D.Zero, whole * mass, 0, 0) { Merger = report }),
            new(0, 0, 0, double.NaN, double.NaN, double.NaN, solver.Grid.Cells * solver.Grid.Count(solver.Grid.MirrorY) * solver.Grid.Count(true), 2, 0))
        {
            Surfaces = ImmutableDictionary<Guid, Surface>.Empty.Add(node.Id, surface),
            Approximations = [.. Approximations()],
        };
        seen = (steps, view);
        return view;
    }

    /// <summary>軌道の面の上の、外へ出ていく重力波。離れても見えるよう、距離を掛けた値を色にする。</summary>
    private FieldSlice Waves()
    {
        var (at, grid) = (solver.Waves(), solver.Grid);
        var (n, rows) = (grid.Cells, grid.Count(grid.MirrorY));
        var values = new float[n * rows];
        Parallel.For(0, rows, j =>
        {
            for (var i = 0; i < n; i++)
            {
                var r = solver.Center(i, j, 0).Length;
                if (i is > 0 && i < n - 1 && j < rows - 1 && r > near / 2)
                    values[j * n + i] = (float)(at(i, j, 0).Plus * r / full * Math.Clamp((r - near / 2) / (near / 2), 0, 1));
            }
        });
        // 格子の間隔は場所で違うので、等間隔の点へ読み直す。
        var picture = new float[side * side];
        var places = Enumerable.Range(0, side).Select(i => ((i + 0.5) / side * 2 - 1) * merger.Range).ToArray();
        var across = places.Select(p => grid.IndexOf(p, 0) - grid.Offset(0, false)).ToArray();
        var along = places.Select(p => grid.IndexOf(grid.MirrorY ? Math.Abs(p) : p, 1) - grid.Offset(0, grid.MirrorY)).ToArray();
        Parallel.For(0, side, j =>
        {
            for (var i = 0; i < side; i++)
            {
                var (x, y) = (Weights(across[i], n), Weights(along[j], rows));
                var value = 0f;
                for (var b = 0; b < 4; b++)
                    for (var a = 0; a < 4; a++)
                        value += x.Share[a] * y.Share[b] * values[(y.First + b) * n + x.First + a];
                picture[j * side + i] = Math.Clamp(value, -1, 1);
            }
        });
        var size = 2 * merger.Range * merger.Unit;
        return new(pose, size, size, side, side, picture, full, true);
    }

    /// <summary>4つの点を滑らかにつなぐ重み（Catmull–Rom）。</summary>
    private static (int First, float[] Share) Weights(double at, int count)
    {
        var first = Math.Clamp((int)Math.Floor(at) - 1, 0, count - 4);
        var t = (float)Math.Clamp(at - first - 1, 0, 1);
        return (first, [t * (t * (2 - t) - 1) / 2, (t * t * (3 * t - 5) + 2) / 2, t * (t * (4 - 3 * t) + 1) / 2, t * t * (t - 1) / 2]);
    }

    private IEnumerable<Approximation> Approximations()
    {
        yield return new(new("時空", "Spacetime"), new("何も無い空間のアインシュタイン方程式を、近似せずに格子の上で解く（Z4c 法）", "The vacuum Einstein equations are solved on a grid without approximation (Z4c)"),
            new("格子の幅 ÷ 小さい方のブラックホールの質量（GM/c²）", "Grid spacing ÷ mass of the smaller hole (GM/c²)"), solver.Grid.Finest / Math.Min(merger.First.Mass, merger.Second.Mass), 0.25)
        {
            Advice = new("ブラックホールの大きさに対して、格子が粗すぎます。「計算の細かさ」を上げるか、始めの間隔を狭くするか、質量の差を小さくしてください", "The grid is too coarse for the black holes; use a finer grid, start them closer, or make their masses more alike"),
        };
        yield return new(new("始めの時空", "Starting spacetime"), new("始めの軌道は、ポスト・ニュートン近似で求めた円。それまでに出たはずの重力波は含まないので、始めに小さな偽の波が出る", "The starting orbit is a circle from the post-Newtonian approximation. Earlier waves are missing, so a small false burst comes out first"),
            new("GM/(c² × 始めの間隔)", "GM/(c² × starting distance)"), 1 / (merger.First.Position - merger.Second.Position).Length, 0.5)
        {
            Advice = new("始めの間隔が狭すぎて、円に近い軌道になりません。間隔を広げてください", "The holes start too close for a nearly circular orbit; start them farther apart"),
        };
        yield return new(new("位置", "Positions"), new("曲がった時空には決まった座標が無いので、計算に使う座標（1+log、Γ-driver）の位置に描く。遠くでは普通の距離になる", "Curved spacetime has no unique coordinates; positions are drawn in those of the computation and become ordinary distances far away"), new("地平面の面積と質量は、座標によらない", "Areas and masses of the horizons do not depend on the coordinates"));
        yield return new(new("見え方", "Appearance"), new("光の曲がりは描かない。地平面は光を出さず真っ黒だが、動きが見えるように、物体の色を付けて描く", "Bending of light is not drawn. The horizons give off no light and are truly black, but are painted in the object's color so that their motion can be seen"), new("重力波の色は、曲がりの強さ Ψ4 に距離を掛けたもの", "Wave colors show the curvature Ψ4 times distance"));
    }
}
