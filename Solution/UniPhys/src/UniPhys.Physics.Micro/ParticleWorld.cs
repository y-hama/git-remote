using System.Collections.Immutable;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics.Micro;

/// <summary>シーンの粒子集団を、分子動力学で動かす。容器があれば、その中で跳ね返る。</summary>
/// <remarks>計算は、最初の粒子の σ、ε、質量を単位とし、容器の向きに沿った座標で行う。</remarks>
public sealed class ParticleWorld : IWorld
{
    /// <summary>圧力を平均する時間 ÷ 1ステップ。</summary>
    private const double smoothing = 1000;

    private sealed record Item(SceneObject Node, Substance Substance, int FirstKind, int First, int Count);

    private readonly Item[] items;
    private readonly ParticleKind[] kinds;
    private readonly ParticleSolver solver;
    private readonly SurfaceLayout layout = new([], [], 0);
    private readonly Pose frame;
    private readonly Vector3D size;
    private readonly bool walls;
    /// <summary>計算の単位の、SI での値。</summary>
    private readonly double length, mass, energy, speed;
    private readonly Vector3D[] offsets;
    private readonly QuaternionD[] origins;
    private readonly ParticleTotals first;
    private readonly Vector3D firstTurn;
    private readonly double firstSpin;
    private long steps, pressedAt;
    private double pressed, pressure;
    private (long Step, WorldView View)? seen;

    /// <exception cref="WorldException">計算できない置き方。</exception>
    public ParticleWorld(Scene scene, Accelerator accelerator, Func<string, Mesh?> meshes)
    {
        var limit = accelerator.AcceleratorType == AcceleratorType.CPU ? 20_000 : 500_000;
        var containers = scene.InTreeOrder().OfType<SceneObject>().Where(n => n.Trait(TraitKeys.Container) is not null).ToArray();
        if (containers.Length > 1)
            throw Fail(containers[1], "を使えません。容器は、1つのシーンに1つだけ置けます", "cannot be used; a scene can contain only one container");
        walls = containers.Length == 1;
        frame = walls ? scene.WorldPose(containers[0].Id) : Pose.Identity;
        var inner = walls ? containers[0].Trait(TraitKeys.Container)!.Vector("size") : Vector3D.Zero;

        var found = new List<Item>();
        var particles = new List<Particle>();
        var types = new List<ParticleKind>();
        var random = new Random(1);
        foreach (var node in scene.InTreeOrder().OfType<SceneObject>())
        {
            if (node.Trait(TraitKeys.Particles) is not { } trait)
                continue;
            var pose = scene.WorldPose(node.Id);
            if (BodyShape.Of(node, pose, meshes) is not { } shape)
                throw Fail(node, "に「形状」がありません。粒子は、形状の中に詰めます", "has no shape to fill with particles");
            var name = trait.Text("substance");
            var substance = Substance.All[name];
            var place = found.FirstOrDefault(i => ReferenceEquals(i.Substance, substance))?.FirstKind ?? types.Count;
            if (place == types.Count)
                types.AddRange(substance.Kinds);
            var cell = trait.Text("packing") == "solid" ? substance.Cell : Math.Cbrt(substance.CellMass / trait.Real("density"));
            var expected = substance.Sites.Length * Volume(shape) / (cell * cell * cell);
            if (particles.Count + expected > 8.0 * limit)
                throw TooMany(node, expected);
            var start = particles.Count;
            particles.AddRange(Fill(shape, pose, substance, cell, place));
            if (particles.Count > limit)
                throw TooMany(node, particles.Count);
            if (particles.Count == start)
                throw Fail(node, "は小さすぎて、粒子が1つも入りません", "is too small to contain any particle");
            var temperature = trait.Real("temperature");
            Warm(particles, start, types, substance, cell, temperature, trait.Vector("velocity"), random);
            if (walls && particles.Skip(start).Any(p => Outside(frame.Inverse().Transform(p.Position), inner)))
                throw Fail(node, "が、容器からはみ出しています", "extends outside the container");
            found.Add(new(node, substance, place, start, particles.Count - start));
        }
        items = [.. found];
        CheckGaps(particles, types, items);

        var unit = types[0];
        (length, mass, energy) = (types.Max(k => k.Size), unit.Mass, unit.Well);
        speed = Math.Sqrt(energy / mass);
        // 電荷は、距離 r でのエネルギーが q₁q₂/r になる単位に直す。
        var charge = Substance.ElectronVolt * Math.Sqrt(8.9875517923e9 / (length * energy));
        kinds = [.. types.Select(k => new ParticleKind(k.Mass / mass, k.Size / length, k.Well / energy, k.Charge * charge))];
        if (!walls)
        {
            // 囲いの無い時の箱は、近くの粒子を探すためだけに使う。
            var (low, high) = (particles.Aggregate(particles[0].Position, (a, p) => Min(a, p.Position)), particles.Aggregate(particles[0].Position, (a, p) => -Min(-a, -p.Position)));
            frame = new((low + high) * 0.5, QuaternionD.Identity);
            inner = (high - low) * 1.5 + Vector3D.One * (6 * length);
        }
        size = inner * (1 / length);
        var back = frame.Inverse();
        Particle[] reduced = [.. particles.Select(p => new Particle(back.Transform(p.Position) * (1 / length) + size * 0.5, back.Rotation.Rotate(p.Velocity) * (1 / speed), p.Kind))];
        // 軽くて結び付きの強い粒子ほど、短い刻みが要る。電気の力は近くで急に強くなるので、さらに短くする。
        // 熱く速い粒子は、ぶつかった時に深く食い込んで強く跳ね返るので、速さに反比例して短くする。
        var hot = reduced.Average(p => kinds[p.Kind].Mass * Vector3D.Dot(p.Velocity, p.Velocity)) / 3 / kinds.Min(k => k.Well);
        var quickest = kinds.Min(k => k.Size * Math.Sqrt(k.Mass / k.Well)) / Math.Sqrt(Math.Max(1, kinds.Any(k => k.Charge != 0) ? 0 : hot / 2));
        solver = new(accelerator, kinds, reduced, size, walls ? ParticleBoundary.Walls : ParticleBoundary.Open, (kinds.Any(k => k.Charge != 0) ? 0.002 : 0.004) * quickest);
        TimeStep = solver.TimeStep * length / speed;

        first = solver.Totals();
        (firstTurn, firstSpin) = Turning(reduced);
        origins = [.. items.Select(i => scene.WorldPose(i.Node.Id).Rotation)];
        offsets = [.. items.Select(i => scene.WorldPose(i.Node.Id).Position - Middle(reduced, i))];
    }

    public double TimeStep { get; }
    public LocalizedText? Halt { get; private set; }

    public void Dispose() => solver.Dispose();

    public void Step()
    {
        if (Halt is not null)
            return;
        solver.Step();
        steps++;
    }

    public WorldView Look()
    {
        if (seen is { } s && s.Step == steps)
            return s.View;
        var (all, totals) = (solver.Read(), solver.Totals());
        if (!double.IsFinite(totals.Energy))
            Halt = new("計算が不安定になり、続けられません。粒子が近すぎるか、速すぎる可能性があります", "The computation became unstable and cannot continue; particles may be too close or too fast");
        var poses = ImmutableDictionary.CreateBuilder<Guid, Pose>();
        var bodies = ImmutableDictionary.CreateBuilder<Guid, BodyReport>();
        var clouds = ImmutableDictionary.CreateBuilder<Guid, Surface>();
        // 物体ごとの流れを除いた運動エネルギーから温度を求める。
        var (heat, freedom) = (0.0, 0);
        for (var k = 0; k < items.Length; k++)
        {
            var i = items[k];
            var part = all.AsSpan(i.First, i.Count);
            var (weight, momentum, kinetic) = (0.0, Vector3D.Zero, 0.0);
            foreach (var p in part)
            {
                var m = kinds[p.Kind].Mass;
                (weight, momentum, kinetic) = (weight + m, momentum + p.Velocity * m, kinetic + m * Vector3D.Dot(p.Velocity, p.Velocity) / 2);
            }
            if (i.Count > 1)
                (heat, freedom) = (heat + kinetic - Vector3D.Dot(momentum, momentum) / (2 * weight), freedom + 3 * (i.Count - 1));
            bodies[i.Node.Id] = new(frame.Rotation.Rotate(momentum * (speed / weight)), Vector3D.Zero, weight * mass, kinetic * energy, 0);
            poses[i.Node.Id] = new(Middle(all, i) + offsets[k], origins[k]);
            clouds[i.Node.Id] = new(layout, [.. i.Substance.Kinds.SelectMany((_, kind) => all.Skip(i.First).Take(i.Count).Where(p => p.Kind == i.FirstKind + kind)).Select(World)])
            {
                Balls = [.. i.Substance.Kinds.Select((_, kind) => new BallKind(all.Skip(i.First).Take(i.Count).Count(p => p.Kind == i.FirstKind + kind), i.Substance.Radii[kind], i.Substance.Colors[kind]))],
            };
        }
        var temperature = freedom > 0 ? 2 * heat / freedom * energy / Substance.Boltzmann : (double?)null;
        var view = new WorldView(poses.ToImmutable(), bodies.ToImmutable(), Report(all, totals, temperature)) { Surfaces = clouds.ToImmutable(), Approximations = [.. Approximations(all, temperature)] };
        seen = (steps, view);
        return view;
    }

    private Vector3D World(Particle p) => frame.Transform((p.Position - size * 0.5) * length);

    /// <summary>物体の粒子の重心（ワールド座標）。</summary>
    private Vector3D Middle(Particle[] all, Item i)
    {
        var (sum, weight) = (Vector3D.Zero, 0.0);
        foreach (var p in all.AsSpan(i.First, i.Count))
            (sum, weight) = (sum + p.Position * kinds[p.Kind].Mass, weight + kinds[p.Kind].Mass);
        return World(new(sum * (1 / weight), default));
    }

    /// <summary>箱の角のまわりの角運動量と、粒子ごとの大きさの和。</summary>
    private (Vector3D Sum, double Size) Turning(Particle[] all)
    {
        var (sum, whole) = (Vector3D.Zero, 0.0);
        foreach (var p in all)
        {
            var part = Vector3D.Cross(p.Position, p.Velocity) * kinds[p.Kind].Mass;
            (sum, whole) = (sum + part, whole + part.Length);
        }
        return (sum, whole);
    }

    private WorldReport Report(Particle[] all, ParticleTotals now, double? temperature)
    {
        var (pushed, turned, push) = solver.Outside();
        var (turn, spin) = Turning(all);
        if (steps > pressedAt)
        {
            var area = 2 * (size.X * size.Y + size.Y * size.Z + size.Z * size.X);
            var recent = (push - pressed) / ((steps - pressedAt) * solver.TimeStep * area);
            // 壁に当たる粒子は少なく、ばらつくので、しばらくの平均をとる。
            pressure += (recent - pressure) * (pressedAt == 0 ? 1 : 1 - Math.Exp(-(steps - pressedAt) / smoothing));
            (pressed, pressedAt) = (push, steps);
        }
        var size1 = all.Sum(p => p.Velocity.Length * kinds[p.Kind].Mass);
        double Ratio(double change, double scale) => scale > 0 ? change / scale : 0;
        return new(now.Kinetic * energy, 0, 0, Ratio((now.Momentum - first.Momentum - pushed).Length, size1), Ratio((turn - firstTurn - turned).Length, Math.Max(spin, firstSpin)),
            Ratio(now.Energy - first.Energy, Math.Max(now.Kinetic, first.Kinetic)), 0, all.Length, now.Potential * energy)
        {
            Temperature = temperature, Pressure = walls && steps > 0 ? pressure * energy / (length * length * length) : null,
        };
    }

    private IEnumerable<Approximation> Approximations(Particle[] all, double? temperature)
    {
        var salt = items.Any(i => i.Substance.Kinds.Any(k => k.Charge != 0));
        yield return new(new($"粒子（{all.Length:N0}個）", $"Particles ({all.Length:N0})"),
            salt ? new("電子を解かず、Lennard-Jones と電気の力で表す。化学反応は起きない", "Electrons are not solved; Lennard-Jones and electric forces. No chemical reactions") : new("電子を解かず、Lennard-Jones の力で表す", "Electrons are not solved; Lennard-Jones forces"),
            new("実測に合わせた係数", "Coefficients fitted to experiments"));
        yield return new(new("Lennard-Jones の力", "Lennard-Jones forces"), new($"{solver.Cutoff * length * 1e9:G3} nm で打ち切る。融ける温度は、全部を足した時より約 6% 低い", $"Cut off at {solver.Cutoff * length * 1e9:G3} nm, which lowers the melting temperature by about 6%"),
            new("検証の結果（M3-T02）", "Measured (M3-T02)"));
        if (temperature is { } t and > 0)
        {
            // 熱的ド・ブロイ波長が最も長い物体で判断する。
            var (worst, ratio) = items.Select(i => (i.Node.Name, Ratio: Substance.Planck / Math.Sqrt(2 * Math.PI * i.Substance.Kinds.Min(k => k.Mass) * Substance.Boltzmann * t) / (i.Substance.Cell / Math.Cbrt(i.Substance.Sites.Length)))).MaxBy(x => x.Ratio);
            yield return new(new("原子核の動き", "Motion of the nuclei"), new("古典力学（ħ → 0）", "Classical mechanics (ħ → 0)"),
                new($"熱的ド・ブロイ波長 ÷ 粒子の間隔。最大は「{worst}」", $"Thermal de Broglie wavelength ÷ particle spacing; largest for \"{worst}\""), ratio, 0.1)
            {
                Advice = new($"「{worst}」では、量子的なゆらぎを無視できません。運動エネルギーや融ける温度が実際と 10% 以上違うことがあります。温度を上げるか、重い原子を選んでください", $"Quantum fluctuations are not negligible in \"{worst}\"; use a higher temperature or heavier atoms"),
            };
        }
        const double light = 299_792_458;
        yield return new(new("粒子の速さ", "Particle speeds"), new("ニュートン力学（低速の極限）", "Newtonian mechanics (low speed)"), new("最も速い粒子の速さ ÷ 光速", "Fastest particle ÷ speed of light"), all.Max(p => p.Velocity.Length) * speed / light, 0.01);
    }

    /// <summary>形の中を結晶の並びで満たす。並びの向きは物体の向きに合わせ、中心は粒子の間に置く。</summary>
    private static List<Particle> Fill(BodyShape shape, Pose pose, Substance substance, double cell, int firstKind)
    {
        var result = new List<Particle>();
        var reach = (int)Math.Ceiling((shape.Max - shape.Min).Length / 2 / cell) + 1;
        var middle = (shape.Min + shape.Max) * 0.5;
        for (var z = -reach; z < reach; z++)
        for (var y = -reach; y < reach; y++)
        for (var x = -reach; x < reach; x++)
            foreach (var (at, kind) in substance.Sites)
            {
                var p = middle + pose.Rotation.Rotate((at + new Vector3D(x + 0.25, y + 0.25, z + 0.25)) * cell);
                if (shape.Contains(p))
                    result.Add(new(p, default, firstKind + kind));
            }
        // 正と負のイオンの数が違う時は、多い方を中心から遠い順に取り除いて、全体の電荷を 0 にする。
        if (substance.Kinds.Length == 2)
        {
            var extra = result.Count(p => p.Kind == firstKind) - result.Count(p => p.Kind == firstKind + 1);
            var remove = result.Where(p => p.Kind == firstKind + (extra > 0 ? 0 : 1)).OrderByDescending(p => (p.Position - middle).Length).Take(Math.Abs(extra)).ToHashSet();
            result.RemoveAll(remove.Contains);
        }
        return result;
    }

    /// <summary>温度 temperature のつり合いに近い速度と、並びからのずれを与える。</summary>
    private static void Warm(List<Particle> particles, int start, List<ParticleKind> types, Substance substance, double cell, double temperature, Vector3D flow, Random random)
    {
        double Gauss() => Math.Sqrt(-2 * Math.Log(1 - random.NextDouble())) * Math.Cos(2 * Math.PI * random.NextDouble());
        Vector3D Any() => new(Gauss(), Gauss(), Gauss());
        var heat = Substance.Boltzmann * temperature;
        // 並びの中の位置にも、運動と同じだけの熱のエネルギーを配る。ばねの強さは、まわりの粒子の力の変わり方から求める（電気の力の分は 0 になる）。
        var spring = substance.Kinds.Select((_, kind) =>
        {
            var (own, sum) = (substance.Sites.First(s => s.Kind == kind), 0.0);
            for (var z = -2; z <= 2; z++)
            for (var y = -2; y <= 2; y++)
            for (var x = -2; x <= 2; x++)
                foreach (var (at, other) in substance.Sites)
                {
                    var r = (at + new Vector3D(x, y, z) - own.At).Length * cell;
                    if (r < 1e-3 * cell)
                        continue;
                    var (a, b) = (substance.Kinds[kind], substance.Kinds[other]);
                    var q6 = Math.Pow((a.Size + b.Size) / 2 / r, 6);
                    sum += 4 * Math.Sqrt(a.Well * b.Well) * (132 * q6 * q6 - 30 * q6) / (r * r) / 3;
                }
            return sum;
        }).ToArray();
        // 低い密度では並びが安定でないので、隣との間隔の 5% までにとどめる。
        var most = 0.05 * cell / Math.Cbrt(substance.Sites.Length);
        var (drift, whole) = (Vector3D.Zero, 0.0);
        var firstKind = particles[start..].Min(p => p.Kind);
        for (var i = start; i < particles.Count; i++)
        {
            var (p, m) = (particles[i], types[particles[i].Kind].Mass);
            var k = spring[p.Kind - firstKind];
            var shift = Any() * (k > 0 ? Math.Min(most, Math.Sqrt(heat / k)) : temperature > 0 ? most : 0);
            particles[i] = p with { Position = p.Position + shift, Velocity = Any() * Math.Sqrt(heat / m) };
            (drift, whole) = (drift + particles[i].Velocity * m, whole + m);
        }
        for (var i = start; i < particles.Count; i++)
            particles[i] = particles[i] with { Velocity = particles[i].Velocity - drift * (1 / whole) + flow };
    }

    /// <summary>違う物体の粒子が近すぎると、始めた瞬間に強くはじき飛ばされる。</summary>
    private static void CheckGaps(List<Particle> particles, List<ParticleKind> types, Item[] items)
    {
        if (items.Length < 2)
            return;
        var width = types.Max(k => k.Size);
        (long, long, long) Cell(Vector3D p) => ((long)Math.Floor(p.X / width), (long)Math.Floor(p.Y / width), (long)Math.Floor(p.Z / width));
        var cells = new Dictionary<(long, long, long), List<(int Item, int Index)>>();
        for (var k = 0; k < items.Length; k++)
            for (var i = items[k].First; i < items[k].First + items[k].Count; i++)
            {
                var (p, (x, y, z)) = (particles[i], Cell(particles[i].Position));
                for (var c = 0; c < 27; c++)
                    foreach (var (item, j) in cells.GetValueOrDefault((x + c % 3 - 1, y + c / 3 % 3 - 1, z + c / 9 - 1)) ?? [])
                        if (item != k && (particles[j].Position - p.Position).Length < 0.8 * (types[p.Kind].Size + types[particles[j].Kind].Size) / 2)
                            throw new WorldException(new(items[k].Node.Id, null, new($"「{items[item].Node.Name}」と「{items[k].Node.Name}」の粒子が近すぎるため、動かせません。離して置いてください",
                                $"Particles of \"{items[item].Node.Name}\" and \"{items[k].Node.Name}\" are too close; move them apart")));
                if (!cells.TryGetValue((x, y, z), out var list))
                    cells[(x, y, z)] = list = [];
                list.Add((k, i));
            }
    }

    private static bool Outside(Vector3D p, Vector3D size) => Math.Abs(p.X) > size.X / 2 || Math.Abs(p.Y) > size.Y / 2 || Math.Abs(p.Z) > size.Z / 2;
    private static Vector3D Min(Vector3D a, Vector3D b) => new(Math.Min(a.X, b.X), Math.Min(a.Y, b.Y), Math.Min(a.Z, b.Z));
    private static double Volume(BodyShape s) => (s.Max.X - s.Min.X) * (s.Max.Y - s.Min.Y) * (s.Max.Z - s.Min.Z);

    private static WorldException TooMany(SceneObject node, double count) =>
        Fail(node, $"の粒子が多すぎます（約 {count:N0} 個）。形状を小さくしてください", $"has too many particles (about {count:N0}); use a smaller shape");

    internal static WorldException Fail(SceneObject node, string ja, string en) => new(new(node.Id, null, new($"「{node.Name}」{ja}", $"\"{node.Name}\" {en}")));
}
