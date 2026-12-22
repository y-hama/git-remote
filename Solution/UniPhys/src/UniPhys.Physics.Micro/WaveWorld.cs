using System.Collections.Immutable;
using System.Numerics;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics.Micro;

/// <summary>シーンの「物質の波」を、容器の中と力の場の中で動かす。</summary>
/// <remarks>計算は ħ = m = 1 とし、容器の向きに沿った座標で行う。原点は容器の中心。</remarks>
public sealed class WaveWorld : IWorld
{
    private const double hbar = Substance.Planck / (2 * Math.PI);
    /// <summary>容器の外側に、壁として置く格子の数（片側）。</summary>
    private const int margin = 4;
    /// <summary>粒子の数を調べる間隔 [ステップ]。</summary>
    private const int balance = 16;
    /// <summary>動かないとみなす向きの、波のエネルギー ÷ その向きに動き出すのに要るエネルギー の上限。</summary>
    private const double frozenBelow = 0.1;

    /// <summary>波ごとの物体。2つなら、2成分の凝縮体。</summary>
    private readonly SceneObject[] nodes;
    private readonly WaveSolver solver;
    private readonly SurfaceLayout layout = new([], [], 0);
    private readonly Pose frame;
    /// <summary>計算の単位の、SI での値。</summary>
    private readonly double length, mass, energy, time;
    private readonly Vector3D size;
    private readonly float[] walls;
    private readonly WaveTotals first;
    private readonly double temperature, damping, spin, dt;
    private readonly double excess;
    /// <summary>成分ごとの、時刻0の粒子の数、周りの化学ポテンシャル、前に調べた粒子の数。</summary>
    private readonly double[] numbers, levels;
    private double[] counted;
    private readonly string kind;
    private readonly ImmutableArray<Approximation> approximations;
    private readonly QuaternionD[] origins;
    private long steps;
    private (long Step, WorldView View)? seen;

    /// <summary>ばねのような力の場。中心、角振動数、回る速さ。SI 単位。</summary>
    private sealed record Trap(SceneObject Node, Vector3D Center, Vector3D Frequency, double Spin);

    /// <summary>範囲の中だけ高さの変わる場。SI 単位。縁の位置は、容器の座標で表す。</summary>
    private sealed record Region(Func<Vector3D, bool> Contains, double Height, double Thinnest, Vector3D[] Edges)
    {
        /// <summary>軸の向きの厚さ。斜めに置いた時は、最も薄い所の厚さ。</summary>
        public double Across(int axis) => Edges.Length > 0 ? Math.Abs(Part(Edges[1], axis) - Part(Edges[0], axis)) : Thinnest;
    }

    /// <exception cref="WorldException">計算できない置き方。</exception>
    public WaveWorld(Scene scene, Accelerator accelerator, Func<string, Mesh?> meshes)
    {
        var objects = scene.InTreeOrder().OfType<SceneObject>().ToArray();
        var waves = objects.Where(n => n.Trait(TraitKeys.Wave) is not null).ToArray();
        if (waves.Length > 2 || waves.Length == 2 && waves.Any(w => w.Trait(TraitKeys.Wave)!.Text("kind") != "condensate"))
            throw ParticleWorld.Fail(waves[^1], "を動かせません。物質の波は1つのシーンに1つ、ボース凝縮体だけは2つまで置けます", "cannot be simulated; a scene can contain one matter wave, or two condensates");
        nodes = waves;
        var node = waves[0];
        var containers = objects.Where(n => n.Trait(TraitKeys.Container) is not null).ToArray();
        if (containers.Length != 1)
            throw ParticleWorld.Fail(node, "を動かすには、「容器」を1つ置いてください。波は容器の中だけで計算します", "needs exactly one container; the wave is computed only inside it");
        frame = scene.WorldPose(containers[0].Id);
        var back = frame.Inverse();
        var inner = containers[0].Trait(TraitKeys.Container)!.Vector("size");

        var trait = node.Trait(TraitKeys.Wave)!;
        kind = trait.Text("kind");
        mass = Substance.WaveMass[trait.Text("particle")];
        var many = kind == "condensate";
        Trait[] traits = [.. nodes.Select(n => n.Trait(TraitKeys.Wave)!)];
        // 2成分は、同じ原子の2つの状態とする。質量と、周りとのやり取りは共通になる。
        foreach (var (key, ja, en) in ((string, string, string)[])[("particle", "粒子", "particle"), ("between", "別の凝縮体との散乱長", "scattering length between condensates"), ("damping", "周りとのやり取り", "exchange with surroundings"), ("temperature", "周りの温度", "temperature")])
            if (traits.Length == 2 && !traits[0].Values[key].Equals(traits[1].Values[key]))
                throw ParticleWorld.Fail(nodes[1], $"の「{ja}」を、「{node.Name}」と同じにしてください", $"must have the same {en} as \"{node.Name}\"");
        double[] parts = [.. traits.Select(t => many ? t.Real("count") : 1)];
        var number = parts.Sum();
        var center = back.Transform(scene.WorldPose(node.Id).Position);
        origins = [.. nodes.Select(n => scene.WorldPose(n.Id).Rotation)];
        if (Outside(center, inner))
            throw ParticleWorld.Fail(node, "の中心が、容器の外にあります", "has its center outside the container");
        Vector3D[] numbers0 = [.. traits.Select(t => back.Rotation.Rotate(t.Vector("velocity")) * (mass / hbar))];
        var number0 = numbers0.MaxBy(k => k.Length);
        var width = trait.Vector("width");

        var (traps, blocks) = Fields(scene, objects, back, inner, meshes);
        spin = traps.Sum(t => t.Spin);
        // 力の場の強さ [J]。容器の座標での位置から求める。
        double Potential(Vector3D p)
        {
            var sum = 0.0;
            foreach (var t in traps)
            {
                var d = p - t.Center;
                sum += mass / 2 * (Square(t.Frequency.X * d.X) + Square(t.Frequency.Y * d.Y) + Square(t.Frequency.Z * d.Z));
            }
            return sum + Block(p);
        }
        double Block(Vector3D p) => blocks.Sum(b => b.Contains(frame.Transform(p)) ? b.Height : 0);
        // 相互作用の強さ。混ざった時の平均と、最も強い組み合わせ。
        double Strength(double length) => 4 * Math.PI * hbar * hbar * length / mass;
        var (own, other, between) = many ? (Strength(trait.Real("scattering")), Strength(traits[^1].Real("scattering")), traits.Length == 2 ? Strength(trait.Real("between")) : 0) : (0, 0, 0);
        var share = parts[0] / number;
        var strength = traits.Length == 1 ? own : share * share * own + (1 - share) * (1 - share) * other + 2 * share * (1 - share) * between;
        var strongest = Math.Max(own, Math.Max(other, between));

        // 薄い向きから順に、波がその向きには動けないとみなせるかを調べる。
        double[] sides = [inner.X, inner.Y, inner.Z];
        double Frequency(int axis) => Math.Sqrt(traps.Sum(t => Square(Part(t.Frequency, axis))));
        double BoxGap(int axis) => 3 * Square(Math.PI * hbar / sides[axis]) / (2 * mass);
        double Gap(int axis) => Math.Max(BoxGap(axis), hbar * Frequency(axis));
        var order = Enumerable.Range(0, 3).OrderByDescending(Gap).ToArray();
        int[] frozen = [];
        double needed = 0, chemical = 0, ratio = 0, coupling = 0;
        for (var n = 2; n >= 0; n--)
        {
            frozen = order[..n];
            // 動かない向きには最も低い状態の形で広がるので、相互作用はその密度で平均した強さになる。
            coupling = strongest * frozen.Aggregate(1.0, (f, a) => f * (hbar * Frequency(a) > BoxGap(a) ? Math.Sqrt(mass * Frequency(a) / (2 * Math.PI * hbar)) : 1.5 / sides[a]));
            double typical;
            if (many)
            {
                chemical = Fill(Potential, coupling, number, sides, frozen);
                typical = chemical + Enumerable.Range(0, 3).Except(frozen).Sum(a => hbar * Frequency(a) / 2) + Square(hbar * number0.Length) / (2 * mass);
                needed = 2 * Math.Sqrt(2 * mass * typical) / hbar + number0.Length;
            }
            else
            {
                // 平均の波数に、広がりの4倍を足した所までを表す。力の場で速くなる分も加える。
                var spread = Enumerable.Range(0, 3).Except(frozen).Max(a => 2 / Part(width, a));
                var low = blocks.Select(b => b.Height).Append(0).Min();
                var fall = Math.Max(0, Potential(Middle(center, frozen)) - low);
                needed = Math.Sqrt(Square(number0.Length + spread) + 2 * mass * fall / (hbar * hbar));
                typical = hbar * hbar / (2 * mass) * (Square(number0.Length) + Enumerable.Range(0, 3).Except(frozen).Sum(a => 1 / Square(2 * Part(width, a)))) + fall;
            }
            ratio = n == 0 ? 0 : frozen.Max(a => typical / Gap(a));
            // 最も低い状態より狭い波束は、その向きにも動く。
            var loose = many || frozen.All(a => Part(width, a) > 0.15 * sides[a]);
            if (loose && ratio < frozenBelow && frozen.All(a => Math.Abs(Part(number0, a)) < 1e-6 * number0.Length || number0.Length == 0))
                break;
        }

        if (many && strongest > 0)
        {
            coupling *= strength / strongest;
            chemical = Fill(Potential, coupling, number, sides, frozen);
        }

        // 最も短い波を1波長あたり5点以上で、壁の厚さを6点以上で表す。容器の外の壁の分を足して、2の累乗にする。
        double Fine(int axis) => blocks.Select(b => b.Across(axis) / 6).Append(1.2 / needed).Min();
        int Count(int axis) => frozen.Contains(axis) ? 1 : Math.Max(16, (int)BitOperations.RoundUpToPowerOf2((uint)Math.Min(1 << 20, Math.Ceiling(sides[axis] / Fine(axis)) + 2 * margin)));
        var (nx, ny, nz) = (Count(0), Count(1), Count(2));
        var limit = accelerator.AcceleratorType == AcceleratorType.CPU ? 1 << 18 : 1 << 24;
        if ((double)nx * ny * nz > limit)
            throw ParticleWorld.Fail(node, $"を解くには格子が細かくなりすぎます（{nx} × {ny} × {nz}）。容器を小さくするか、速さを下げるか、容器を薄くして平らにしてください",
                $"needs too fine a grid ({nx} × {ny} × {nz}); use a smaller or thinner container or a lower speed");
        // 余った格子は、容器の外の壁に使う。幅を細かくすると、1ステップを短くしなければならないため。
        double Spacing(int axis, int count) => count == 1 ? 1 : Fit(Fine(axis), sides[axis] / (count - 2 * margin), [.. blocks.SelectMany(b => b.Edges).Select(e => Part(e, axis)).Where(e => Math.Abs(e) < sides[axis] / 2)]);
        Vector3D spacing = new(Spacing(0, nx), Spacing(1, ny), Spacing(2, nz));
        var moving = 3 - frozen.Length;
        length = 8 * Enumerable.Range(0, 3).Except(frozen).Min(a => Part(spacing, a));
        (energy, time) = (hbar * hbar / (mass * length * length), mass * length * length / hbar);
        Vector3D unit = new(nx == 1 ? 1 : spacing.X / length, ny == 1 ? 1 : spacing.Y / length, nz == 1 ? 1 : spacing.Z / length);
        var grid = new WaveGrid(nx, ny, nz, unit);
        size = new(nx == 1 ? Thickness(0) : nx * spacing.X, ny == 1 ? Thickness(1) : ny * spacing.Y, nz == 1 ? Thickness(2) : nz * spacing.Z);
        double Thickness(int axis) => Math.Min(sides[axis], Frequency(axis) > 0 ? 4 * Math.Sqrt(hbar / (mass * Frequency(axis))) : double.PositiveInfinity);

        // 壁は、波の持つエネルギーの4倍の高さにする。
        var wall = 4 * Square(hbar * needed) / (2 * mass);
        Vector3D At(Vector3D p) => Middle(p * length, frozen);
        var outer = new Vector3D(frozen.Contains(0) ? double.PositiveInfinity : inner.X, frozen.Contains(1) ? double.PositiveInfinity : inner.Y, frozen.Contains(2) ? double.PositiveInfinity : inner.Z);
        Vector3D[] Offsets(int count, bool ends) => [.. Within(frozen, count, ends).Select(o => new Vector3D(o.X * spacing.X, o.Y * spacing.Y, o.Z * spacing.Z))];
        var (rough, close) = (Offsets(4, true), Offsets(moving == 3 ? 8 : 32, false));
        // 壁の縁が格子の途中にある時は、格子の1マスの中の平均を使う。
        double Inside(Vector3D p)
        {
            if (Outside(At(p), outer))
                return 0;
            var center = At(p);
            var level = Block(center + rough[0]);
            return rough.All(o => Block(center + o) == level) ? level : close.Average(o => Block(center + o));
        }
        double Whole(Vector3D p) => (Outside(At(p), outer) ? wall : 0) + Potential(At(p)) - Block(At(p)) + (blocks.Count > 0 ? Inside(p) : 0);
        var highest = blocks.Count > 0 ? blocks.Max(b => Math.Abs(b.Height)) : 0;
        walls = highest > 0 ? [.. Enumerable.Range(0, grid.Count).Select(i => (float)(Inside(grid.Position(i)) / highest))] : [];

        // 格子で最も短い波の位相が、1ステップで π 以上進むと、相互作用と共鳴して不安定になる。軸の数を合わせて、その手前に抑える。
        dt = Math.Min(0.6 / Enumerable.Range(0, 3).Except(frozen).Sum(a => Square(length / Part(spacing, a))), highest > 0 ? 0.3 / (highest / energy) : double.PositiveInfinity);
        TimeStep = dt * time;
        damping = many ? trait.Real("damping") : 0;
        temperature = many ? trait.Real("temperature") * Substance.Boltzmann / energy : 0;

        var (move, middle) = (number0 * length, center * (1 / length));
        Vector3D sigma = width * (1 / length);
        var volume = coupling / (energy * Enumerable.Range(0, 3).Except(frozen).Aggregate(1.0, (v, _) => v * length));
        var still = Enumerable.Range(0, 3).Except(frozen).Sum(a => hbar * Frequency(a) / 2);
        Complex Start(Vector3D p)
        {
            if (Outside(At(p), outer))
                return 0;
            double log = 0;
            if (!many)
            {
                foreach (var a in Enumerable.Range(0, 3).Except(frozen))
                    log -= Square((Part(p, a) - Part(middle, a)) / Part(sigma, a)) / 4;
                return Complex.FromPolarCoordinates(Math.Exp(log), Vector3D.Dot(move, p));
            }
            if (chemical > still || Enumerable.Range(0, 3).Except(frozen).Any(a => Frequency(a) == 0))
                return coupling > 0 ? Math.Sqrt(Math.Max(0, chemical - Potential(At(p))) / energy / volume) : 1;
            return Math.Exp(-Math.Min(700, traps.Sum(t => Enumerable.Range(0, 3).Except(frozen).Sum(a => mass * Part(t.Frequency, a) * Square(Part(At(p), a) - Part(t.Center, a)) / (2 * hbar)))));
        }
        var rotation = spin * time;
        double Held(Vector3D p) => Whole(p) / energy;
        if (many)
        {
            // 止まった場の中の、最も落ち着いた状態から始める。回転と初速度は、その後に加える。
            using var rest = new WaveSolver(accelerator, grid, Start, Held, volume);
            for (var (k, last) = (0, double.PositiveInfinity); k < 60; k++)
            {
                rest.Relax(2 / 3.0 * dt, 100, number);
                var reached = rest.Totals().Energy;
                if (Math.Abs(last - reached) < 1e-6 * Math.Abs(reached))
                    break;
                last = reached;
            }
            var ground = rest.Read();
            // 2成分は、1つの凝縮体の原子の一部を別の状態に移した直後とする。どちらも同じ形で重なっている。
            var scaling = strength > 0 ? volume / strength : 0;
            solver = new(accelerator, grid, [.. nodes.Select(_ => (Func<Vector3D, Complex>)(_ => 0))], Held, nodes.Length == 1 ? new(volume) : new(own * scaling, other * scaling, between * scaling), rotation);
            solver.Write([.. nodes.SelectMany((_, c) => ground.Select((v, i) => v * Complex.FromPolarCoordinates(Math.Sqrt(parts[c] / number), Vector3D.Dot(numbers0[c] * length, grid.Position(i)))))]);
        }
        else
        {
            solver = new(accelerator, grid, Start, Held, 0, rotation);
            var norm = Math.Sqrt(solver.Totals().Norm);
            solver.Write([.. solver.Read().Select(v => v / norm)]);
        }
        first = solver.Totals();
        numbers = counted = solver.Norms();
        levels = [.. nodes.Select(_ => first.Chemical)];
        // 温度より高いエネルギーの波にも k_B T ずつ配られる分（本来はほとんど配られない）が、粒子の数に占める割合。
        if (temperature > 0)
            for (var i = 0; i < grid.Count; i++)
            {
                var k = solver.Number(i);
                var each = Vector3D.Dot(k, k) / 2;
                excess += each > temperature ? temperature / each / number : 0;
            }
        approximations = [.. Approximations(traits, grid, frozen, ratio, number, needed)];
    }

    public double TimeStep { get; }
    public LocalizedText? Halt { get; private set; }

    public void Dispose() => solver.Dispose();

    public void Step()
    {
        if (Halt is not null)
            return;
        if (damping > 0)
        {
            solver.Thermalize(temperature, levels[0], damping, dt, 1, second: levels[^1]);
            if ((steps + 1) % balance == 0)
                Balance();
        }
        else
            solver.Step(dt);
        steps++;
    }

    /// <summary>粒子の数が時刻0のまま変わらないように、周りの化学ポテンシャルを合わせる。</summary>
    private void Balance()
    {
        var now = solver.Norms();
        // 数の変わり方 dN/dt = 2γ(μ − ⟨H⟩)N から ⟨H⟩ を求め、しばらくかけて元の数に戻る値にする。
        var span = 2 * damping * dt * balance;
        for (var c = 0; c < now.Length; c++)
            levels[c] -= (Math.Log(now[c] / counted[c]) + Math.Log(now[c] / numbers[c]) / 4) / span;
        counted = now;
    }

    public WorldView Look()
    {
        if (seen is { } s && s.Step == steps)
            return s.View;
        var (wave, now, grid) = (solver.Read(), solver.Totals(), solver.Grid);
        if (!double.IsFinite(now.Energy))
            Halt = new("計算が不安定になり、続けられません", "The computation became unstable and cannot continue");
        // 回る場とともに回る見方で解いているので、見る時に回して戻す。
        var turned = new Pose(frame.Position, frame.Rotation * QuaternionD.FromAxisAngle(new(0, 0, 1), Math.IEEERemainder(spin * steps * TimeStep, 2 * Math.PI)));
        // 成分どうしの濃さを比べられるように、全部の成分の最大で割る。
        var most = wave.Max(v => v.Real * v.Real + v.Imaginary * v.Imaginary);
        var scale = most > 0 ? 1 / Math.Sqrt(most) : 0;
        var poses = ImmutableDictionary.CreateBuilder<Guid, Pose>();
        var bodies = ImmutableDictionary.CreateBuilder<Guid, BodyReport>();
        var surfaces = ImmutableDictionary.CreateBuilder<Guid, Surface>();
        for (var c = 0; c < nodes.Length; c++)
        {
            var part = wave[(c * grid.Count)..((c + 1) * grid.Count)];
            var (middle, sum) = (Vector3D.Zero, 0.0);
            for (var i = 0; i < part.Length; i++)
            {
                var density = part[i].Real * part[i].Real + part[i].Imaginary * part[i].Imaginary;
                (middle, sum) = (middle + Middle(grid.Position(i)) * density, sum + density);
            }
            var own = now.Parts[c];
            poses[nodes[c].Id] = new(turned.Transform(middle * (length / sum)), origins[c]);
            bodies[nodes[c].Id] = new(turned.Rotation.Rotate(Middle(own.Momentum)) * (length / time / own.Norm), Vector3D.Zero, mass * own.Norm, own.Kinetic * energy, 0);
            surfaces[nodes[c].Id] = new(layout, []) { Wave = new(turned, size, grid.X, grid.Y, grid.Z, Array.ConvertAll(part, v => ((float)(v.Real * scale), (float)(v.Imaginary * scale))), walls) };
        }
        var closed = damping == 0;
        // 力の場や壁から力積を受けるので、運動量と角運動量は保存しない。周りとやり取りする時は、粒子の数とエネルギーも変わる。
        var report = new WorldReport(now.Kinetic * energy, 0, closed ? now.Norm / first.Norm - 1 : double.NaN, double.NaN, double.NaN,
            closed ? (now.Energy - first.Energy) / Math.Max(Math.Abs(first.Energy), Math.Abs(now.Kinetic)) : double.NaN, grid.Count, (long)Math.Round(now.Norm), (now.Potential + now.Interaction) * energy);
        var view = new WorldView(poses.ToImmutable(), bodies.ToImmutable(), report) { Surfaces = surfaces.ToImmutable(), Approximations = approximations };
        seen = (steps, view);
        return view;

        // 格子が1つの向きの位置と波数は 0 とする。
        Vector3D Middle(Vector3D p) => new(grid.X == 1 ? 0 : p.X, grid.Y == 1 ? 0 : p.Y, grid.Z == 1 ? 0 : p.Z);
    }

    private (List<Trap> Traps, List<Region> Blocks) Fields(Scene scene, SceneObject[] objects, Pose back, Vector3D inner, Func<string, Mesh?> meshes)
    {
        var (traps, blocks) = (new List<Trap>(), new List<Region>());
        foreach (var n in objects)
        {
            if (n.Trait(TraitKeys.Potential) is not { } field)
                continue;
            var pose = scene.WorldPose(n.Id);
            if (field.Text("kind") == "block")
            {
                if (BodyShape.Of(n, pose, meshes) is not { } shape)
                    throw ParticleWorld.Fail(n, "に「形状」がありません。力の場の範囲を、形状で決めてください", "has no shape to define the region of the field");
                // 向きが容器と同じ時は、囲む直方体の角が、壁の縁になる。
                var straight = Math.Abs((back.Rotation * pose.Rotation).W) > 1 - 1e-9;
                blocks.Add(new(shape.Contains, field.Real("height"), 2 * shape.HalfThickness, straight ? [back.Transform(shape.Min), back.Transform(shape.Max)] : []));
                continue;
            }
            var turn = back.Rotation * pose.Rotation;
            if (Math.Abs(turn.W) < 1 - 1e-9)
                throw ParticleWorld.Fail(n, "の向きを、容器の向きに合わせてください", "must have the same orientation as the container");
            var trap = new Trap(n, back.Transform(pose.Position), field.Vector("frequency"), field.Real("spin"));
            if (trap.Spin != 0)
            {
                if (Math.Sqrt(Square(trap.Center.X) + Square(trap.Center.Y)) > 1e-6 * inner.X)
                    throw ParticleWorld.Fail(n, "を回すには、中心を容器の中心の軸（Z）に合わせてください", "must be centered on the Z axis of the container to rotate");
                if (Math.Abs(trap.Spin) >= Math.Min(trap.Frequency.X, trap.Frequency.Y))
                    throw ParticleWorld.Fail(n, "の回る速さが、X と Y の向きの角振動数以上です。遠心力がばねを上回り、閉じ込められません", "rotates faster than its X or Y frequency, so the centrifugal force overcomes the trap");
            }
            traps.Add(trap);
        }
        return (traps, blocks);
    }

    /// <summary>相互作用が強い極限（Thomas–Fermi）で number 個を容れた時の化学ポテンシャル [J]。</summary>
    private static double Fill(Func<Vector3D, double> potential, double coupling, double number, double[] sides, int[] frozen)
    {
        if (coupling == 0)
            return 0;
        const int count = 64;
        int Of(int axis) => frozen.Contains(axis) ? 1 : count;
        double At(int i, int axis) => frozen.Contains(axis) ? 0 : ((i + 0.5) / count - 0.5) * sides[axis];
        var cell = Enumerable.Range(0, 3).Except(frozen).Aggregate(1.0, (v, a) => v * sides[a] / count);
        var values = new List<double>();
        for (var z = 0; z < Of(2); z++)
        for (var y = 0; y < Of(1); y++)
        for (var x = 0; x < Of(0); x++)
            values.Add(potential(new(At(x, 0), At(y, 1), At(z, 2))));
        values.Sort();
        // 低い所から順に満たしていく。
        var (sum, wanted) = (0.0, number * coupling / cell);
        for (var i = 0; i < values.Count; i++)
        {
            sum += values[i];
            var level = (wanted + sum) / (i + 1);
            if (i + 1 == values.Count || level <= values[i + 1])
                return level - values[0];
        }
        return 0;
    }

    private IEnumerable<Approximation> Approximations(Trait[] traits, WaveGrid grid, int[] frozen, double ratio, double number, double needed)
    {
        if (kind == "condensate")
        {
            var a = traits.Max(t => t.Real("scattering"));
            // 動かない向きの厚さで割って、体積あたりの密度に直す。
            var cell = grid.Cell * Math.Pow(length, 3 - frozen.Length) * frozen.Aggregate(1.0, (v, axis) => v * Part(size, axis));
            var density = solver.Read().Max(v => v.Real * v.Real + v.Imaginary * v.Imaginary) * traits.Length * grid.Cell / cell;
            yield return new(new($"ボース凝縮体（{number:N0}個）", $"Condensate ({number:N0} atoms)"), traits.Length == 1 ? new("全部の粒子が1つの波を共有する（平均場、GPE）", "All particles share one wave (mean field, GPE)") : new("成分ごとに1つの波を共有する（平均場、GPE）。成分は入れ替わらない", "Particles of each component share one wave (mean field, GPE); atoms do not change component"),
                new("希薄さ n a³（n は時刻0の密度の最大、a は散乱長）", "Diluteness n a³ at the initial peak density"), density * a * a * a, 1e-3);
            if (damping > 0)
                yield return new(new("周りとのやり取り", "Exchange with the surroundings"), new("温度が一定で、場とともに回る気体と、熱と粒子をやり取りする（確率的 GPE）。粒子の数はほぼ保つ", "Exchanges heat and particles with a gas of fixed temperature that rotates with the field (stochastic GPE); the number of particles is kept nearly constant"),
                    new("減衰の強さは入力した値。つり合った後の状態は、この値によらない", "The damping is the given value; the final equilibrium does not depend on it"));
            if (damping > 0 && temperature > 0)
                yield return new(new("熱のゆらぎ", "Thermal fluctuations"), new("どの波にも同じエネルギーを配る（古典的な波の極限）", "Every wave receives the same energy (classical field)"),
                    new("温度より高いエネルギーの波に配りすぎた粒子の数 ÷ 全体", "Particles wrongly placed in waves above the temperature ÷ total"), excess, 0.1) { Advice = new("波に加わる熱のゆらぎが大きすぎます。「周りの温度」を下げてください", "Thermal fluctuations are overestimated; lower the temperature of the surroundings") };
        }
        else
            yield return new(new("1個の粒子", "One particle"), new("Schrödinger 方程式。スピンと電磁場は扱わない", "Schrödinger equation without spin or electromagnetic fields"),
                new("ニュートン力学の極限も相対論も使わない。最も速い成分の速さ ÷ 光速", "Fastest component ÷ speed of light"), hbar * needed / mass / 299_792_458, 0.1);
        if (frozen.Length > 0)
        {
            var names = string.Join("、", frozen.Order().Select(a => "XYZ"[a]));
            yield return new(new($"{names} の向き", $"Along {names}"), new("最も低いエネルギーの状態に固定し、その向きには動かないとする", "Fixed in the lowest state; no motion in this direction"),
                new("波のエネルギー ÷ その向きに動き出すのに要るエネルギー", "Energy of the wave ÷ energy needed to excite this direction"), ratio, frozenBelow);
        }
        yield return new(new("容器の壁", "Container walls"), new("無限に高い壁の代わりに、波のエネルギーの4倍の高さの壁で跳ね返す", "Reflecting walls four times as high as the energy of the wave instead of infinitely high"), new("波の染み込みは、格子1つ分より浅い", "The wave penetrates less than one cell"));
    }

    /// <summary>most 以下で、least 以上の格子の幅のうち、場の縁が格子の点と点の中間に最も近くなるもの。縁がずれると、通り抜ける割合の誤差が大きくなる。</summary>
    private static double Fit(double most, double least, double[] edges)
    {
        if (edges.Length == 0)
            return most;
        double Off(double h) => edges.Max(e => Math.Abs(e / h - Math.Floor(e / h) - 0.5)) * h;
        var low = Math.Max(least, 0.7 * most);
        return Enumerable.Range(0, 1000).Select(i => most - (most - low) * i / 999).MinBy(h => Math.Round(Off(h) / most, 3));
    }

    /// <summary>1マスの中を、軸ごとに count 個に等しく分けた点。ends なら、マスの端も含める。マスの幅を1とする。</summary>
    private static IEnumerable<Vector3D> Within(int[] frozen, int count, bool ends)
    {
        double[] Of(int axis) => frozen.Contains(axis) ? [0] : ends ? [.. Enumerable.Range(0, count + 1).Select(i => (double)i / count - 0.5)] : [.. Enumerable.Range(0, count).Select(i => (i + 0.5) / count - 0.5)];
        return from x in Of(0) from y in Of(1) from z in Of(2) select new Vector3D(x, y, z);
    }

    /// <summary>動かない向きの成分を 0 にする。</summary>
    private static Vector3D Middle(Vector3D p, int[] frozen) => new(frozen.Contains(0) ? 0 : p.X, frozen.Contains(1) ? 0 : p.Y, frozen.Contains(2) ? 0 : p.Z);
    private static double Part(Vector3D v, int axis) => axis == 0 ? v.X : axis == 1 ? v.Y : v.Z;
    private static double Square(double v) => v * v;
    private static bool Outside(Vector3D p, Vector3D size) => Math.Abs(p.X) > size.X / 2 || Math.Abs(p.Y) > size.Y / 2 || Math.Abs(p.Z) > size.Z / 2;
}
