using System.Collections.Immutable;
using ILGPU.Runtime;
using UniPhys.Core;
using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Continuum;

/// <summary>アンテナから出て、物に当たって曲がり、跳ね返る電波。Maxwell 方程式をそのまま解く。物体は止まっているとみなす。</summary>
public sealed class RadioWorld : IWorld
{
    /// <summary>最も短い波長を分ける格子の数。</summary>
    private const double fineness = 24;
    /// <summary>これより粗いと、波の進み方が目に見えてずれる。</summary>
    private const double coarsest = 12;
    /// <summary>格子の数の上限。</summary>
    private const long most = 1_500_000;
    /// <summary>電流を流し始めてから、一定の振幅になるまでの周期の数。</summary>
    private const double rise = 2;
    private const double light = Electromagnetism.LightSpeed;
    /// <summary>真空の波動インピーダンス μ₀c [Ω]。</summary>
    private const double impedance = Electromagnetism.Permeability * light;

    private sealed record Item(SceneObject Node, BodyShape Shape, FieldMatter Matter);

    private readonly SceneObject[] antennas;
    private readonly MaxwellSolver solver;
    private readonly FieldSections sections;
    private readonly Vector3D corner;
    private readonly double wavelength, resolution, thinnest, longest;
    private readonly int steps, others;
    private double done, power, heat, energy, conducting;
    private (int Step, WorldView View)? seen;

    public static bool Fits(Scene scene) => scene.Nodes.Values.OfType<SceneObject>().Any(n => Role(n) == "antenna");

    private static string? Role(SceneObject node) => node.Trait(TraitKeys.Electromagnetism)?.Text("role");

    /// <exception cref="WorldException">波長に比べて場面が広すぎるか、一緒に解けない物がある。</exception>
    public RadioWorld(Scene scene, Accelerator accelerator, Func<string, Mesh?> meshes)
    {
        var objects = scene.InTreeOrder().OfType<SceneObject>().ToArray();
        antennas = [.. objects.Where(n => Role(n) == "antenna")];
        foreach (var n in objects.Where(n => Role(n) is "magnet" or "coil" or "particle"))
            throw new WorldException(new(n.Id, "electromagnetism.role", new($"アンテナのあるシーンでは、磁石、コイル、荷電粒子を一緒に計算できません。「{n.Name}」を別のシーンに移してください", $"Magnets, coils and charged particles cannot share a scene with an antenna; move \"{n.Name}\" to another scene")));
        var frequency = Setting(antennas[0], "frequency");
        foreach (var n in antennas)
        {
            if (n.Trait(TraitKeys.Shape)?.Text("kind") != "cylinder")
                throw new WorldException(new(n.Id, null, new($"「{n.Name}」をアンテナにするには、形状を「円柱」にしてください", $"\"{n.Name}\" must be a cylinder to be an antenna")));
            if (Math.Abs(Setting(n, "frequency") / frequency - 1) > 1e-9)
                throw new WorldException(new(n.Id, "electromagnetism.frequency", new($"「{n.Name}」の周波数を、「{antennas[0].Name}」と同じにしてください", $"\"{n.Name}\" must have the same frequency as \"{antennas[0].Name}\"")));
        }
        wavelength = light / frequency;
        var items = objects.Where(n => Role(n) == "matter").Select(n => (Node: n, Shape: BodyShape.Of(n, scene.WorldPose(n.Id), meshes))).Where(i => i.Shape is not null)
            .Select(i => new Item(i.Node, i.Shape!, new(Setting(i.Node, "permittivity"), 1, Setting(i.Node, "conductivity") * impedance))).ToArray();
        others = objects.Count(n => Role(n) is null && n.Trait(TraitKeys.Shape) is not null);
        conducting = items.Select(i => i.Matter.Conductivity).DefaultIfEmpty(0).Max();

        // 計算する範囲は、アンテナ、物体、断面をすべて含む直方体の外側に、波長の 1/4 ずつ足したもの。
        var ends = antennas.SelectMany(Ends).ToArray();
        var corners = ends.Concat(items.SelectMany(i => new[] { i.Shape.Min, i.Shape.Max })).Concat(FieldSections.Corners(scene)).ToArray();
        var margin = Vector3D.One * (wavelength / 4);
        var low = corners.Aggregate((a, b) => new(Math.Min(a.X, b.X), Math.Min(a.Y, b.Y), Math.Min(a.Z, b.Z))) - margin;
        var size = corners.Aggregate((a, b) => new(Math.Max(a.X, b.X), Math.Max(a.Y, b.Y), Math.Max(a.Z, b.Z))) + margin - low;
        // 電波が染み込んで消える導体の中では、波長を分ける必要がない。
        var slowest = items.Where(i => i.Matter.Conductivity * wavelength / (2 * Math.PI) < i.Matter.Permittivity).Select(i => i.Matter.Permittivity).DefaultIfEmpty(1).Max();
        var shortest = wavelength / Math.Sqrt(slowest);
        var spacing = shortest / fineness;
        FieldGrid Grid(double h) => new(Cells(size.X, h), Cells(size.Y, h), Cells(size.Z, h), h, (FieldEdge.Open, FieldEdge.Open, FieldEdge.Open));
        while (Grid(spacing) is var g && (long)g.X * g.Y * g.Z > most)
            spacing *= 1.02;
        resolution = shortest / spacing;
        if (resolution < coarsest)
            throw new WorldException(new(antennas[0].Id, "electromagnetism.frequency", new($"波長（{shortest * 100:G3} cm）に比べて、場面が広すぎて計算できません。物体や場の断面を小さくするか、周波数を下げてください", $"The scene is too large for the wavelength ({shortest * 100:G3} cm). Make the bodies or field sections smaller, or lower the frequency")));
        var grid = Grid(spacing);
        corner = low + (size - new Vector3D(grid.X, grid.Y, grid.Z) * spacing) * 0.5;
        thinnest = items.Select(i => 2 * i.Shape.HalfThickness / spacing).DefaultIfEmpty(double.PositiveInfinity).Min();
        longest = antennas.Zip(ends.Chunk(2)).Max(a => (a.Second[1] - a.Second[0]).Length) / wavelength;

        // 1周期がちょうど整数回の計算になる刻みにする。
        steps = (int)Math.Ceiling(wavelength / (0.95 * spacing / Math.Sqrt(3)));
        solver = new(accelerator, grid, items.Length == 0 ? null : p => Array.FindLast(items, i => i.Shape.Contains(p + corner))?.Matter ?? new(1), Currents(grid), courant: wavelength / steps / (spacing / Math.Sqrt(3)));
        TimeStep = 1 / frequency / steps;
        sections = new(scene, spacing, 256);

        static double Setting(SceneObject node, string key) => node.Trait(TraitKeys.Electromagnetism)!.Real(key);

        static int Cells(double length, double h) => (int)Math.Ceiling(length / h) + 2 * MaxwellSolver.Layer;

        Vector3D[] Ends(SceneObject n)
        {
            var (pose, half) = (scene.WorldPose(n.Id), n.Trait(TraitKeys.Shape)!.Real("height") * n.Scale.Z / 2);
            return [pose.Transform(new(0, 0, -half)), pose.Transform(new(0, 0, half))];
        }

        // 真ん中から電気を送る細い導線には、両端で 0 になる定在波の電流が流れる。
        FieldCurrent[] Currents(FieldGrid g)
        {
            var found = new Dictionary<(int Axis, int Cell), (double First, double Second)>();
            foreach (var (n, (a, b)) in antennas.Zip(ends.Chunk(2).Select(e => (e[0], e[1]))))
            {
                var (length, k) = ((b - a).Length, 2 * Math.PI / wavelength);
                var (along, count) = ((b - a) * (1 / length), Math.Max(8, (int)Math.Ceiling(8 * length / g.Spacing)));
                var largest = length < wavelength / 2 ? Math.Sin(k * length / 2) : 1;
                var phase = Setting(n, "phase");
                for (var i = 0; i < count; i++)
                {
                    var s = ((i + 0.5) / count - 0.5) * length;
                    var amount = Setting(n, "current") * Math.Sin(k * (length / 2 - Math.Abs(s))) / largest * (length / count) * impedance / Math.Pow(g.Spacing, 3);
                    var at = ((a + b) * 0.5 + along * s - corner) * (1 / g.Spacing);
                    Spread(0, along.X * amount, at - new Vector3D(0.5, 0, 0));
                    Spread(1, along.Y * amount, at - new Vector3D(0, 0.5, 0));
                    Spread(2, along.Z * amount, at - new Vector3D(0, 0, 0.5));
                }

                void Spread(int axis, double amount, Vector3D p)
                {
                    if (amount == 0)
                        return;
                    var (x, y, z) = ((int)Math.Floor(p.X), (int)Math.Floor(p.Y), (int)Math.Floor(p.Z));
                    for (var c = 0; c < 8; c++)
                    {
                        var (dx, dy, dz) = (c & 1, c >> 1 & 1, c >> 2);
                        var weight = (1 - Math.Abs(p.X - x - dx)) * (1 - Math.Abs(p.Y - y - dy)) * (1 - Math.Abs(p.Z - z - dz)) * amount;
                        var key = (axis, g.Index(x + dx, y + dy, z + dz));
                        var old = found.GetValueOrDefault(key);
                        found[key] = (old.First + weight * Math.Cos(phase), old.Second - weight * Math.Sin(phase));
                    }
                }
            }
            return [.. found.Select(f => new FieldCurrent(f.Key.Axis, f.Key.Cell, f.Value.First) { Second = f.Value.Second })];
        }
    }

    public double TimeStep { get; }
    public LocalizedText? Halt => null;

    public void Dispose() => solver.Dispose();

    public void Step()
    {
        solver.Step(1, t => Strength(t) * Math.Sin(2 * Math.PI * t / wavelength), t => Strength(t) * Math.Cos(2 * Math.PI * t / wavelength));
        if (solver.Steps % steps != 0)
            return;
        // エネルギーは格子全体を足すので、1周期に1回だけ求める。
        var (state, work) = (solver.Read(), solver.Work);
        (power, done) = (Electromagnetism.Permittivity * (work - done) * light / wavelength, work);
        (heat, energy) = (Electromagnetism.Permittivity * state.Heat, Electromagnetism.Permittivity * state.Energy);
    }

    /// <summary>なめらかに 0 から 1 へ上がる。急に始めると、別の振動数の電波が混ざる。</summary>
    private double Strength(double t) => t > rise * wavelength ? 1 : Math.Pow(Math.Sin(Math.PI / 2 * t / (rise * wavelength)), 2);

    /// <summary>場の値。電場は V/m、磁束密度は T。</summary>
    public Vector3D[] Field(Vector3D[] at, bool electric)
    {
        var scale = 1 / solver.Grid.Spacing;
        var found = solver.Probe(Array.ConvertAll(at, p => (p - corner) * scale is var q ? new FieldPoint((float)q.X, (float)q.Y, (float)q.Z) : default), electric);
        return Array.ConvertAll(found, v => new Vector3D(v.X, v.Y, v.Z) * (electric ? 1 : 1 / light));
    }

    public WorldView Look()
    {
        if (seen is { } s && s.Step == solver.Steps)
            return s.View;
        var view = new WorldView(ImmutableDictionary<Guid, Pose>.Empty,
            antennas.ToImmutableDictionary(a => a.Id, _ => new BodyReport(Vector3D.Zero, Vector3D.Zero, 0, 0, 0) { Radiated = power }),
            // 電波は計算する範囲の外へ出ていくので、合計は保存しない。
            new(0, 0, 0, double.NaN, double.NaN, double.NaN, solver.Grid.Count, PotentialEnergy: energy, Heat: heat))
        {
            Surfaces = sections.Look(Field),
            Approximations = [.. Approximations()],
        };
        seen = (solver.Steps, view);
        return view;
    }

    private IEnumerable<Approximation> Approximations()
    {
        yield return new(new("電波", "Radio waves"), new($"Maxwell 方程式を、幅 {solver.Grid.Spacing * 1000:G3} mm の格子で解く", $"Maxwell's equations on a grid of {solver.Grid.Spacing * 1000:G3} mm"), new("格子の幅 ÷ 最も短い波長", "Grid spacing ÷ shortest wavelength"), 1 / resolution, 0.05)
        {
            Advice = new("波長に比べて格子が粗く、電波の進む速さに 1% ほどのずれが出ます。場の断面を小さくするか、周波数を下げてください", "The grid is coarse for the wavelength; waves travel about 1% off. Make the field sections smaller or lower the frequency"),
        };
        yield return new(new("計算する範囲の端", "Edges of the computed region"), new("外へ出る電波は戻らないとみなす", "Outgoing waves never return"), new("場面の外側には何も無い", "Nothing lies outside the scene"));
        yield return new(new("アンテナの電流", "Antenna currents"), new("細い導線を流れる定在波とみなす。跳ね返った電波や、隣のアンテナでは変わらない", "A standing wave on a thin wire, unchanged by reflections and neighbours"), new("アンテナの長さ ÷ 波長", "Antenna length ÷ wavelength"), longest, 1)
        {
            Advice = new("アンテナが波長より長いため、実際の電流は、ここで仮定した分布からずれます", "The antennas are longer than the wavelength, so real currents differ from the assumed ones"),
        };
        if (double.IsFinite(thinnest))
        {
            yield return new(new("物体の形", "Shapes of the bodies"), new("格子の階段で表す", "Drawn as steps of the grid"), new("格子の幅 ÷ 最も薄い所の厚さ", "Grid spacing ÷ thinnest part"), 1 / thinnest, 0.5)
            {
                Advice = new("物体が格子に比べて薄すぎるため、電波が通り抜けることがあります。物体を厚くしてください", "A body is too thin for the grid and may let waves through; make it thicker"),
            };
            if (conducting * solver.Grid.Spacing > 1)
                yield return new(new("金属の表面", "Metal surfaces"), new("電波が染み込む薄い層は、格子1つの厚さで表す。反射は正しいが、金属に出る熱は大まかな値になる", "The thin layer that waves enter is one cell thick; reflection is right but the heat in metal is rough"), new("染み込む深さが格子より浅い", "The skin depth is below the grid spacing"));
        }
        yield return new(new("物体の動き", "Motion of the bodies"), new("止まっているとみなす。電波が押す力も省く", "Held still; the push of the waves is neglected"), new("電波が横切る時間は、物体が動くよりはるかに短い", "Waves cross the scene far faster than bodies move"));
        if (others > 0)
            yield return new(new($"「電磁気」の特性が無い物体（{others}個）", $"Bodies without the Electromagnetism trait ({others})"), new("電波は素通りする", "Waves pass through them"), new("材質が分からない", "Their material is unknown"));
    }
}
