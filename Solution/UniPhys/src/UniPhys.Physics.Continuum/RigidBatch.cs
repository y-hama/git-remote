using System.Numerics;
using UniPhys.Compute;
using ILGPU;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>同時に動かす計算では、まだ扱えない物がある。</summary>
public sealed class BatchException(string message) : Exception(message);

/// <summary>世界ごとに変えられる性質。Mass と Grip は倍率、JointFriction は加えるトルク [N·m]、Speed は無負荷の速さ [rad/s]。</summary>
public enum ScaledProperty { Mass, Grip, JointFriction, Speed }

/// <summary>同じ剛体と関節の世界を、たくさん同時に動かす。物理の法則は RigidSolver と同じ（仕様08「たくさんの世界を同時に動かす」）。</summary>
/// <remarks>
/// 物体の形、重さ、つなぎ方はすべての世界で同じ。位置、速さ、モーターは世界ごとに変えられる。
/// GPU では1つの処理が1つの世界を受け持つ。CPU では、スレッドで分けて同じ計算を直接呼ぶ。
/// </remarks>
public sealed class RigidBatch<T, TReal> : IDisposable where T : unmanaged, INumber<T> where TReal : struct, IReal<T>
{
    private readonly record struct Member(RigidGeometry Shape, ContinuumBody Body, int Group, (Vector3D Mass, Vector3D Inertia) Added);

    /// <summary>まとまって動く物。</summary>
    private sealed class Group
    {
        public required double Mass { get; init; }
        public required Vector3D Origin { get; init; }
        public required Matrix Inertia { get; init; }
        public required double Radius { get; init; }
        public required bool Still { get; init; }
        public required Vector3D[] Pivots { get; init; }
        public required Vector3D Momentum { get; init; }
        public required Vector3D Spin { get; init; }
    }

    /// <summary>関節。A と B は、まとまりの番号。動かない側は −1。</summary>
    private sealed record Link(RigidJoint Setup, int A, int B, int Number);

    private readonly Accelerator accelerator;
    private BatchData<T> data;
    private readonly BatchLayout at;
    /// <summary>計算の中の物体の番号から、渡された物体の番号を引く。</summary>
    private readonly int[] sorted;
    private readonly Vector3D gravity;
    private readonly MemoryBuffer1D<T, Stride1D.Dense> constants, state, orders, work;
    private readonly MemoryBuffer1D<int, Stride1D.Dense> wholes, stateWholes, workWholes;
    private readonly Action<Index1D, BatchData<T>, Vec3<T>, T>? step;
    /// <summary>物体が属するまとまりの、計算での番号（動かない物は at.Bodies）と、時刻0の中心。</summary>
    private readonly (int Body, Vector3D Origin, Vector3D Center)[] parts;
    /// <summary>関節の番号から、計算での番号へ。</summary>
    private readonly int[] joints;
    private readonly (RigidJoint Setup, Vector3D Axis, Vector3D Mate)[] axes;
    private readonly double[] masses, reach;
    /// <summary>関節か支点で、動きが限られる物があるか。</summary>
    private readonly bool linked;
    private readonly Matrix[] inertias;
    private readonly T[] mirror;
    private readonly int[] mirrorWhole;
    private readonly T[] first, firstOrders, mirrorOrders;
    private readonly int[] firstWhole;
    /// <summary>手元の写しが、デバイスの状態と同じか。Edited は、手元で変えて、まだ送っていないか。</summary>
    private bool current = true, edited, ordered = true;
    /// <summary>指示を、デバイスの中だけで変えたか。手元の写しの方が古い。</summary>
    private bool commanded;
    private readonly List<MemoryBuffer> kept = [];
    private Action<Index1D, BatchData<T>, ArrayView<int>, ArrayView<T>, ArrayView<int>, ArrayView<T>>? restore;
    private (ArrayView<T> State, ArrayView<int> Whole, ArrayView<T> Orders) origin;

    private Action<Index1D, BatchData<T>>? settle;
    /// <summary>きまりのある物体の番号。</summary>
    private readonly int[] ruled;
    public int Worlds { get; }
    /// <summary>1つの世界で同時に触れる点の数の上限。</summary>
    public int ContactLimit { get; }
    /// <summary>世界1つが使うメモリ [バイト]。</summary>
    public long BytesPerWorld { get; }

    /// <param name="group">物体ごとの、「一体として扱う」グループの番号（0 から）。省くと、物体は別々に動く。</param>
    /// <param name="contacts">1つの世界で同時に触れる点の数の上限。0 なら、物の数から決める。</param>
    /// <param name="kernel">CPU でも、GPU と同じデータの並べ方とカーネルを使う。遅いので、確認だけに使う。</param>
    /// <param name="together">GPU でも、世界ごとにまとめて並べる。速さの原因を調べる時に使う。</param>
    /// <param name="groupSize">GPU で一度に組にするスレッドの数。0 なら ILGPU に任せる。-1 なら、NVIDIA の GPU では 32。</param>
    /// <param name="rounds">1ステップを分けて実行する回の数。1 なら分けない。0 なら、カーネルを使う時は 4。</param>
    /// <exception cref="BatchException">まだ扱えない形やつなぎ方がある。</exception>
    public RigidBatch(Accelerator accelerator, int worlds, IReadOnlyList<ContinuumBody> bodies, IReadOnlyList<int>? group = null, Vector3D gravity = default, IReadOnlyList<RigidJoint>? joints = null, int contacts = 0, bool kernel = false, bool together = false, int groupSize = -1, int rounds = 0, BatchWater? water = null, IReadOnlyList<BodyRule>? rules = null, Medium? medium = null, (Vector3D Low, Vector3D High) gridded = default, bool heated = false)
    {
        ArgumentOutOfRangeException.ThrowIfLessThan(worlds, 1);
        (this.accelerator, this.gravity, Worlds) = (accelerator, gravity, worlds);
        foreach (var b in bodies)
            if (b.Exact is null)
                throw new BatchException("球、直方体、円柱、円錐、トーラスのほかの形は、まだ同時に動かせません");
        // 水の中で加速する物は、周りの水も動かす分だけ重い。解く質量には、向きの中で最も大きい値を足しておき、
        // 向きや水に浸かる割合で足し過ぎた分は、式の水の力（Soak）で戻す。
        // 同じ組の直方体の内側にある部品（中の重りなど）は、水に触れない。
        var inside = bodies.Select((b, i) => group is not null && Enumerable.Range(0, bodies.Count).Any(j => j != i && group[j] == group[i] && bodies[j].Encloses(b) && (!b.Encloses(bodies[j]) || j < i))).ToArray();
        Member[] members = [.. bodies.Select((b, i) => new Member(RigidGeometry.Of(b, 1), b, group?[i] ?? i, water is null || inside[i] || b.Fixed || b.Exact is not { } exact
            ? default : AddedMass.Of(exact.Shape.Form.Kind, exact.Shape.Form.Size, exact.Shape.Volume, water.Density)))];
        Group[] groups = [.. Enumerable.Range(0, members.Select(m => m.Group).DefaultIfEmpty(-1).Max() + 1).Select(g => MakeGroup([.. members.Where(m => m.Group == g)]))];
        var links = MakeLinks(groups, members, joints ?? []);
        var (order, parent) = Arrange(groups, links);
        var place = new int[groups.Length];
        Array.Fill(place, order.Length);
        for (var i = 0; i < order.Length; i++)
            place[order[i]] = i;
        int Place(int g) => g < 0 ? order.Length : place[g];

        // 組の始まりと終わり。
        var (start, end) = (new int[order.Length], new int[order.Length]);
        for (var i = 0; i < order.Length; i++)
            start[i] = parent[i] is { } p && Other(p, order[i]) is >= 0 and var other && place[other] < order.Length ? start[place[other]] : i;
        for (var i = order.Length - 1; i >= 0; i--)
            end[i] = i + 1 < order.Length && start[i + 1] == start[i] ? end[i + 1] : i + 1;

        // 物体を、まとまりごとに続けて並べる。
        int[] sorted = [.. Enumerable.Range(0, members.Length).OrderBy(i => members[i].Group)];
        (int From, int To) Range(int g) => (Array.FindIndex(sorted, i => members[i].Group == g), Array.FindLastIndex(sorted, i => members[i].Group == g) + 1);
        rules ??= [];
        var ghosts = rules.Where(r => r.Ghost).Select(r => members[r.Body].Group).ToHashSet();
        var apart = links.Where(l => !l.Setup.Collides).SelectMany(l => new[] { (l.A, l.B), (l.B, l.A) }).ToHashSet();
        var pairs = new List<int[]>();
        // 自由度を、根から順に数える。
        int Ways(int i) => parent[i] is not { } j ? 6 : j.Setup.Kind == JointKind.Ball ? 3 : 1;
        var way = new int[order.Length + 1];
        for (var i = 0; i < order.Length; i++)
            way[i + 1] = way[i] + Ways(i);
        int Tree(int g) => place[g] < order.Length ? way[end[place[g]]] - way[start[place[g]]] : 0;
        var span = order.Select(Tree).DefaultIfEmpty(1).Max();
        var rowSpan = span;
        for (var a = 0; a < groups.Length; a++)
            for (var b = a + 1; b < groups.Length; b++)
            {
                if (groups[a].Still && groups[b].Still || apart.Contains((a, b)) || ghosts.Contains(a) || ghosts.Contains(b))
                    continue;
                // 1つ目は、必ず動く物にする。
                var (p, q) = groups[a].Still ? (b, a) : (a, b);
                var ((p0, p1), (q0, q1)) = (Range(p), Range(q));
                pairs.Add([place[p], place[q], p0, p1, q0, q1]);
                rowSpan = Math.Max(rowSpan, place[q] < order.Length && start[place[p]] == start[place[q]] ? Tree(p) : Tree(p) + Tree(q));
            }

        var n = order.Length;
        // 円の面は、平らに触れると輪郭に沿って多くの点で支える。
        bool Round(int g) => members.Any(m => m.Group == g && m.Body.Exact!.Value.Shape.Form.Kind is SolidKind.Cylinder or SolidKind.Cone or SolidKind.Torus);
        var most = contacts > 0 ? contacts : pairs.Count == 0 ? 1 : 32 + order.Sum(g => Round(g) ? 20 : 8);
        var drives = Enumerable.Range(0, n).Sum(i => parent[i] is not { } j ? 0 : j.Setup.Kind == JointKind.Ball ? j.Setup.Range is null ? 0 : 1 : 4);
        ContactLimit = most;
        // 物の組ごとに、調べる物体の組の番号の先頭を持つ。
        var near = 0;
        foreach (var k in Enumerable.Range(0, pairs.Count))
        {
            pairs[k] = [.. pairs[k], near];
            near += (pairs[k][3] - pairs[k][2]) * (pairs[k][5] - pairs[k][4]);
        }
        // 物体ごとの表面の点。
        var surfaces = sorted.Select(i => water is null || inside[i] ? [] : BatchWater.Surface(members[i].Body.Exact!.Value.Shape.Form.Kind, members[i].Body.Exact!.Value.Shape.Form.Size).ToArray()).ToArray();
        var airs = medium is null || medium.Kind == MediumKind.Vacuum ? [] : sorted.Select(i => AirShape.Of(members[i].Shape)).ToArray();
        at = Lay(n, sorted.Length, pairs.Count, most, drives, way[n], span, rowSpan, near, surfaces.Sum(s => s.Length), rules.Count, airs.Sum(a => a.Panels.Length), airs.Length, heated ? Math.Max(1024, 8 * most) : 0);
        this.sorted = sorted;
        at.Air = airs.Length == 0 ? 0 : (int)medium!.Kind;
        at.Plates = airs.Count(a => Aerodynamics<double, Fp64>.IsPlate(a.Shape));
        (at.Parts, at.Water) = (sorted.Length, water is null ? 0 : 1);
        at.Charged = water is not null || airs.Length > 0 || bodies.Any(b => b.Charge != 0) ? 1 : 0;
        // カーネルの中では、データの番号を 32 ビットの整数で数える。
        if ((long)Math.Max(at.WorkSize, at.StateSize) * worlds > int.MaxValue)
            throw new BatchException($"世界の数が多すぎます。{int.MaxValue / Math.Max(at.WorkSize, at.StateSize)} 個までにしてください");

        var constant = new double[at.PanelAt + airs.Sum(a => a.Panels.Length) * BatchSize.Sample + 1];
        var whole = new int[at.PairWhole + pairs.Count * BatchSize.PairWhole + 1];
        if (water is not null)
            Put(constant, at.WaterAt, [.. Values(water.Low), .. Values(water.High), water.Density]);
        var sample = 0;
        if (airs.Length > 0)
        {
            var (low, high) = water is null ? gridded : (water.Low, water.High);
            Put(constant, at.AirAt, [medium!.Temperature, medium.Pressure, medium.Density, medium.Viscosity, medium.Roughness, .. Values(medium.Flow), .. Values(low), .. Values(high)]);
        }
        var panel = 0;
        var own = new double[at.StateSize];
        var command = new double[n * BatchSize.Order];
        (firstWhole, this.joints) = (new int[at.StateWholeSize], new int[joints?.Count ?? 0]);
        Array.Fill(this.joints, -1);
        axes = new (RigidJoint, Vector3D, Vector3D)[this.joints.Length];
        for (var i = 0; i < n; i++)
        {
            var g = groups[order[i]];
            var j = parent[i];
            // 関節のまわりの揺れの速さを決める長さ。
            var swing = links.Where(l => l.A == order[i] || l.B == order[i]).Select(l => (l.Setup.Point - g.Origin).Length)
                .Select(d => d + 0.15 * g.Radius * g.Radius / Math.Max(d, 1e-3 * g.Radius)).DefaultIfEmpty(g.Radius).Max();
            Put(constant, at.BodyAt + i * BatchSize.Body, [1 / g.Mass, g.Mass, .. Values(g.Inertia.Inverse()), .. Values(g.Inertia), g.Radius, swing]);
            var root = j is null ? n : Place(Other(j, order[i]));
            int[] about = [root, j is null ? -1 : (int)j.Setup.Kind, j is null ? n : Place(j.A), j is null ? n : Place(j.B), start[i], end[i], j?.Setup.Range is null ? 0 : 1, j?.Number ?? -1, way[i], Ways(i), way[start[i]], way[end[i]]];
            for (var k = way[i]; k < way[i + 1]; k++)
                (whole[at.WayWhole + k * 2], whole[at.WayWhole + k * 2 + 1]) = (k > way[i] ? k - 1 : root < n ? way[root + 1] - 1 : -1, way[start[i]]);
            about.CopyTo(whole, at.BodyWhole + i * BatchSize.BodyWhole);
            Put(own, at.MotionAt + i * BatchSize.Motion, [.. Values(g.Origin), 0, 0, 0, 0, 0, 0, 1, .. Values(g.Momentum), .. Values(g.Spin)]);
            if (j is null)
                continue;
            if (j.Number >= 0)
                this.joints[j.Number] = i;
            var (axis, mate, u, v) = Axes(j.Setup);
            if (j.Number >= 0)
                axes[j.Number] = (j.Setup, axis, mate);
            Vector3D From(int side) => side >= 0 && place[side] < n ? groups[side].Origin : Vector3D.Zero;
            double Size(int side) => side >= 0 && place[side] < n ? (j.Setup.Point - groups[side].Origin).Length + groups[side].Radius : double.PositiveInfinity;
            var range = j.Setup.Range ?? default;
            Put(constant, at.JointAt + i * BatchSize.Joint, [.. Values(j.Setup.Point - From(j.A)), .. Values(j.Setup.Point - From(j.B)), .. Values(axis), .. Values(u), .. Values(v), .. Values(mate),
                j.Setup.Start, range.Low, range.High, j.Setup.Damping, Math.Min(Size(j.A), Size(j.B)), j.Setup.Friction, j.Setup.NoLoadSpeed]);
            own[at.DriveAt + i * BatchSize.Drive + 10] = 1;
            own[at.DriveAt + i * BatchSize.Drive] = j.Setup.Kind == JointKind.Ball ? Math.Atan2(Vector3D.Cross(axis, mate).Length, Vector3D.Dot(axis, mate)) : j.Setup.Start;
            Describe(j.Setup.Motor, j.Setup.Brake).CopyTo(command, i * BatchSize.Order);
        }
        for (var p = 0; p < sorted.Length; p++)
            for (var q = 0; q < sorted.Length; q++)
                {
                var (one, two) = (members[sorted[p]].Body.Contact, members[sorted[q]].Body.Contact);
                constant[at.FrictionAt + p * sorted.Length + q] = one.FrictionWith(two);
                constant[at.FrictionAt + (sorted.Length + p) * sorted.Length + q] = one.StaticWith(two);
            }
        parts = new (int, Vector3D, Vector3D)[members.Length];
        for (var k = 0; k < sorted.Length; k++)
        {
            var (shape, body, g, added) = members[sorted[k]];
            var (solid, pose) = body.Exact!.Value;
            var moving = place[g] < n;
            parts[sorted[k]] = (place[g], moving ? groups[g].Origin : Vector3D.Zero, shape.MassCenter);
            var q = pose.Rotation.Normalized();
            Put(constant, at.PartAt + k * BatchSize.Part, [.. Values(pose.Position - parts[sorted[k]].Origin), q.X, q.Y, q.Z, q.W, .. Values(solid.Form.Size), solid.Scale, solid.Radius,
                body.Material.Young / (1 - body.Material.Poisson * body.Material.Poisson), body.Contact.Friction, body.Contact.Restitution, body.Charge]);
            (whole[at.PartWhole + k * 2], whole[at.PartWhole + k * 2 + 1]) = ((int)solid.Form.Kind, place[g]);
            if (airs.Length > 0)
            {
                var air = airs[k];
                Put(constant, at.AirPartAt + k * BatchSize.AirPart, [.. Values(air.Center), air.Shape.Volume, air.Shape.Area, panel, air.Panels.Length, shape.Mass]);
                foreach (var (arm, area) in air.Panels)
                    Put(constant, at.PanelAt + panel++ * BatchSize.Sample, [.. Values(arm), .. Values(area)]);
            }
            if (water is null)
                continue;
            Put(constant, at.WetAt + k * BatchSize.Wet, [sample, surfaces[k].Length, Most(added.Mass), Most(added.Inertia),
                .. Values(added.Mass), .. Values(added.Inertia), surfaces[k].Length == 0 ? 1 : surfaces[k].Sum(s => s.Area.Length)]);
            foreach (var (point, area) in surfaces[k])
                Put(constant, at.SampleAt + sample++ * BatchSize.Sample, [.. Values(point), .. Values(area)]);
        }
        for (var i = 0; i < rules.Count; i++)
        {
            var rule = rules[i];
            var b = parts[rule.Body].Body;
            if (b >= at.Bodies || parent[b] is not null || end[b] - start[b] != 1)
                throw new BatchException("条件で動かせるのは、関節の無い物だけです");
            var (seen, moved) = (rule.Presence?.Condition, rule.Motion?.Condition);
            int Of(RuleCondition? condition) => condition is { Target: >= 0 } t ? parts[t.Target].Body : -1;
            // 動かない相手は、置いた位置を使う。
            Vector3D Point(RuleCondition? condition) => condition is not { } t ? default : t.Target >= 0 && parts[t.Target].Body >= at.Bodies ? members[t.Target].Shape.MassCenter : t.Point;
            var motion = rule.Motion;
            Put(constant, at.RuleAt + i * BatchSize.Rule, [.. Values(Point(seen)), seen?.Distance ?? 0, seen?.Time ?? 0, moved?.Distance ?? 0, moved?.Time ?? 0, motion?.Gap ?? 0,
                .. Values(motion?.Point ?? default), motion?.Smooth ?? 0, motion?.Speed ?? 0, 0, .. Values(Point(moved)),
                rule.Life?.Appears ?? 0, rule.Life is { Vanishes: var vanish } && double.IsFinite(vanish) ? vanish : 1e30]);
            int[] flags = [b, Of(seen), Of(moved), seen is { } a ? (int)a.When : -1, rule.Presence?.Disappears == true ? 1 : 0, rule.Presence?.Once == true ? 1 : 0,
                moved is { } m ? (int)m.When : -1, (int)(motion?.Action ?? 0), (int)(motion?.Side ?? 0), motion?.Face == true ? 1 : 0, rule.Hold ? 1 : 0, rule.Life is null ? 0 : 1];
            flags.CopyTo(whole, at.RuleWhole + i * BatchSize.RuleWhole);
        }
        ruled = [.. rules.Select(r => r.Body)];
        for (var k = 0; k < pairs.Count; k++)
            pairs[k].CopyTo(whole, at.PairWhole + k * BatchSize.PairWhole);
        own[at.SumAt + BatchStep<T, TReal, KernelMemory>.SupportTime] = 1;
        for (var i = 0; i <= n; i++)
            (own[at.ScaleAt + i * BatchSize.Scale], own[at.ScaleAt + i * BatchSize.Scale + 1]) = (1, 1);
        own[at.ScaleAt + (n + 1) * BatchSize.Scale] = 1;
        firstWhole[at.CountWhole + BatchStep<T, TReal, KernelMemory>.Fresh] = 1;
        (first, firstOrders) = ([.. own.Select(TReal.From)], [.. command.Select(TReal.From)]);
        linked = (joints?.Count ?? 0) > 0 || bodies.Any(b => b.Pivot is not null);
        (masses, reach) = ([.. order.Select(g => groups[g].Mass)], [.. order.Select(g => groups[g].Radius)]);
        inertias = [.. order.Select(g => groups[g].Inertia)];

        var direct = accelerator.AcceleratorType == AcceleratorType.CPU && !kernel;
        mirrorOrders = new T[Math.Max(1, (long)firstOrders.Length * worlds)];
        (mirror, mirrorWhole) = (new T[(long)at.StateSize * worlds], new int[(long)at.StateWholeSize * worlds]);
        constants = accelerator.Allocate1D(constant.Select(TReal.From).ToArray());
        wholes = accelerator.Allocate1D(whole);
        state = accelerator.AllocateZeroed<T>(mirror.LongLength);
        orders = accelerator.AllocateZeroed<T>(mirrorOrders.LongLength);
        stateWholes = accelerator.AllocateZeroed<int>(mirrorWhole.LongLength);
        work = accelerator.AllocateZeroed<T>((long)at.WorkSize * worlds);
        workWholes = accelerator.AllocateZeroed<int>((long)at.WorkWholeSize * worlds);
        BytesPerWorld = (long)(at.StateSize + firstOrders.Length + at.WorkSize) * Interop.SizeOf<T>() + (at.StateWholeSize + at.WorkWholeSize) * sizeof(int);
        data = new()
        {
            Fixed = constants.View, FixedWhole = wholes.View, State = state.View, StateWhole = stateWholes.View, Orders = orders.View, Work = work.View, WorkWhole = workWholes.View,
            At = at, Worlds = worlds, Mixed = direct || together ? 0 : 1,
            FixedPointer = Pointer(constants), StatePointer = Pointer(state), OrderPointer = Pointer(orders), WorkPointer = Pointer(work),
            FixedWholePointer = Pointer(wholes), StateWholePointer = Pointer(stateWholes), WorkWholePointer = Pointer(workWholes),
        };
        data.At.Rounds = direct ? 1 : rounds > 0 ? rounds : 4;
        // 組が大きいと、速い世界が遅い世界を待つ。ノート用の GPU で、32 個ずつは自動の約 1.7 倍速かった。
        if (groupSize < 0)
            groupSize = accelerator.AcceleratorType == AcceleratorType.Cuda ? 32 : 0;
        if (!direct)
            step = groupSize > 0
                ? accelerator.LoadImplicitlyGroupedStreamKernel<Index1D, BatchData<T>, Vec3<T>, T>(BatchStep<T, TReal, KernelMemory>.Kernel, groupSize)
                : accelerator.LoadKernel<BatchData<T>, Vec3<T>, T>(BatchStep<T, TReal, KernelMemory>.Kernel);
        for (var w = 0; w < worlds; w++)
            Reset(w);
    }

    /// <summary>条件で現れる・動く物を、今の状態に合わせて置く。時間は進めない。</summary>
    public void Settle() => Apply(0);

    /// <summary>きまりだけを time [s] の分進め、力学の計算はしない。time が 0 でなければ、CPU だけで使う。</summary>
    internal void Apply(double time)
    {
        if (at.Rules == 0)
            return;
        Send();
        current = false;
        if (step is null)
        {
            Parallel.For(0, Worlds, w => BatchStep<T, TReal, DirectMemory>.Rules(BatchCell<T, DirectMemory>.Of(data, w), TReal.From(time)));
            return;
        }
        settle ??= accelerator.LoadKernel<BatchData<T>>(BatchStep<T, TReal, KernelMemory>.RuleKernel);
        settle(Worlds, data);
    }

    /// <summary>物体が、今あるか。</summary>
    public bool Present(int world, int body)
    {
        var i = Array.IndexOf(ruled, body);
        return i < 0 || Get(world, at.RuleStateAt + i * BatchSize.RuleState + 3) == 0;
    }

    public void Dispose()
    {
        foreach (var buffer in kept.Concat([constants, state, orders, work, wholes, stateWholes, workWholes]))
            buffer.Dispose();
    }

    /// <summary>すべての世界を time [s] だけ進める。GPU では、終わるのを待たない。</summary>
    public void Step(double time)
    {
        Advance(time);
        if (WorkMeter.Current is not { } meter)
            return;
        // 刻み1回に物体を1回ずつ、衝突の繰り返し1回に触れた点を1回ずつ更新する。数は、進んだ後の状態から読む。
        Wait();
        long steps = 0, sweeps = 0, contacts = 0;
        for (var w = 0; w < Worlds; w++)
        {
            var (sub, _, swept) = Tally(w);
            (steps, sweeps, contacts) = (steps + sub, sweeps + swept, Math.Max(contacts, MostContacts(w)));
        }
        var bytes = (double)BatchSize.Motion * System.Runtime.CompilerServices.Unsafe.SizeOf<T>();
        meter.Add("RigidBatch.bodies", Math.Max(0, steps - counted.Steps) * (double)at.Bodies, bytes);
        meter.Add("RigidBatch.contacts", Math.Max(0, sweeps - counted.Sweeps) * (double)contacts, bytes);
        counted = (steps, sweeps);
    }

    /// <summary>計算量を数えた所までの、刻みと衝突の繰り返しの数。</summary>
    private (long Steps, long Sweeps) counted;

    private void Advance(double time)
    {
        Send();
        current = false;
        var pull = new Vec3<T>(TReal.From(gravity.X), TReal.From(gravity.Y), TReal.From(gravity.Z));
        if (step is not null)
        {
            for (var round = 0; round < data.At.Rounds; round++)
            {
                data.At.Round = round;
                step(Worlds, data, pull, TReal.From(time));
            }
            data.At.Round = 0;
        }
        else
            Parallel.For(0, Worlds, w => BatchStep<T, TReal, DirectMemory>.Take(BatchCell<T, DirectMemory>.Of(data, w), pull, TReal.From(time)));
    }

    /// <summary>頼んだ計算がすべて終わるまで待つ。</summary>
    public void Wait() => accelerator.Synchronize();

    /// <summary>速さの内訳を測る時に、1ステップを途中で止める（<see cref="BatchLayout.Stage"/>）。</summary>
    public int Stage { set => data.At.Stage = value; }

    /// <summary>世界を時刻0の状態に戻す。</summary>
    public void Reset(int world)
    {
        Edit();
        for (var i = 0; i < at.StateSize; i++)
            mirror[Index(world, i, at.StateSize)] = first[i];
        for (var i = 0; i < at.StateWholeSize; i++)
            mirrorWhole[Index(world, i, at.StateWholeSize)] = firstWhole[i];
        FetchOrders();
        for (var i = 0; i < firstOrders.Length; i++)
            mirrorOrders[Index(world, i, firstOrders.Length)] = firstOrders[i];
        ordered = true;
    }

    /// <summary>物体が属するまとまりを、今の位置から動かし、速度を変える。関節でつないだ物は、すべて同じだけ動かすこと。</summary>
    /// <param name="move">今の位置に続けて行う移動と回転。</param>
    public void Move(int world, int body, Pose move, Vector3D velocity, Vector3D angular)
    {
        var b = parts[body].Body;
        if (b >= at.Bodies)
            throw new ArgumentException("動かない物体は動かせない");
        Edit();
        var from = at.MotionAt + b * BatchSize.Motion;
        var pose = move * Motion(world, b);
        Forget(world);
        Put(world, from, [.. Values(pose.Position), 0, 0, 0, pose.Rotation.X, pose.Rotation.Y, pose.Rotation.Z, pose.Rotation.W, .. Values(velocity * MassOf(world, b)), .. Values(inertias[b].Turned(pose.Rotation) * angular * MassScale(world, b))]);
        mirrorWhole[Index(world, at.CountWhole + BatchStep<T, TReal, KernelMemory>.Fresh, at.StateWholeSize)] = 1;
    }

    /// <summary>外から速さを書き換えた時は、付加質量の運動量を次の刻みで求め直す。その変化は力にしない。</summary>
    private void Forget(int world)
    {
        if (at.Water == 0)
            return;
        for (var p = 0; p < at.Parts; p++)
            Put(world, at.CarriedAt + p * BatchSize.Carried + 6, [0]);
    }

    /// <summary>関節の無い、動く物体の、位置、向き、速度を決める。回転の速さは 0 にする。</summary>
    /// <param name="placement">初めの位置からの移動と回転。</param>
    internal void Place(int world, int body, Pose placement, Vector3D velocity)
    {
        var (b, origin, _) = parts[body];
        Edit();
        var q = placement.Rotation;
        Forget(world);
        Put(world, at.MotionAt + b * BatchSize.Motion, [.. Values(placement.Transform(origin)), 0, 0, 0, q.X, q.Y, q.Z, q.W, .. Values(velocity * MassOf(world, b)), 0, 0, 0]);
    }

    /// <summary>関節のモーターとブレーキを変える。次の Step から効く。物の状態は送り直さないので、毎ステップ変えてもよい。</summary>
    public void SetMotor(int world, int joint, JointMotor? motor, double brake)
    {
        var values = Describe(motor, brake);
        FetchOrders();
        for (var i = 0; i < values.Length; i++)
            mirrorOrders[Index(world, joints[joint] * BatchSize.Order + i, firstOrders.Length)] = TReal.From(values[i]);
        ordered = true;
    }

    /// <summary>
    /// 物体（の属するまとまり）に、外から働かせ続ける力（重心にかかる）とトルクを決める。次に決め直すまで働く。動かない物には何もしない。
    /// </summary>
    public void SetLoad(int world, int body, Vector3D push, Vector3D torque)
    {
        var b = parts[body].Body;
        if (b >= at.Bodies)
            return;
        FetchOrders();
        double[] values = [push.X, push.Y, push.Z, torque.X, torque.Y, torque.Z];
        for (var i = 0; i < values.Length; i++)
            mirrorOrders[Index(world, b * BatchSize.Order + BatchSize.Push + i, firstOrders.Length)] = TReal.From(values[i]);
        (data.At.Pushed, data.At.Charged) = (1, 1);
        ordered = true;
    }

    /// <summary>他のソルバが求めた力積と、点 point のまわりの角力積を加える。動かない物には何もしない。</summary>
    /// <remarks>
    /// 運動量を書き換える。関節のある世界では、すぐに関節が許す速さに直す（CPU だけ）。関節の無い世界では、次の Step の初めに速さを求め直す。
    /// どちらも、<see cref="Speed"/> にすぐ表れる。
    /// </remarks>
    public void Push(int world, int body, Vector3D impulse, Vector3D point, Vector3D turn)
    {
        var b = parts[body].Body;
        if (b >= at.Bodies)
            return;
        Edit();
        var from = at.MotionAt + b * BatchSize.Motion;
        var spin = turn + Vector3D.Cross(point - Motion(world, b).Position, impulse);
        Put(world, from + 10, [.. Values(Vector(world, from + 10) + impulse), .. Values(Vector(world, from + 13) + spin)]);
        mirrorWhole[Index(world, at.CountWhole + BatchStep<T, TReal, KernelMemory>.Fresh, at.StateWholeSize)] = 1;
        if (!linked || step is not null)
            return;
        Send();
        BatchStep<T, TReal, DirectMemory>.Refresh(BatchCell<T, DirectMemory>.Of(data, world));
        current = false;
    }

    /// <summary>関節か支点でつながった物があるか。</summary>
    public bool Linked => linked;

    /// <summary>
    /// 物体の属するまとまりの重心に、力積と角力積を同時に加えた時の、速度と角速度の変化を、関節で伝わる分まで含めて求める。物は動かさない。CPU の1つの世界で使う。
    /// </summary>
    /// <param name="bodies">力積を受けるまとまりの中の、物体の番号。まとまりごとに1つ。</param>
    public void Respond(int world, IReadOnlyList<int> bodies, ReadOnlySpan<Vector3D> impulses, ReadOnlySpan<Vector3D> turns, Span<Vector3D> velocity, Span<Vector3D> angular, double time)
    {
        if (step is not null)
            throw new InvalidOperationException("関節で伝わる応答は、CPU でだけ求められます");
        Span<(Vec3<T> Linear, Vec3<T> Angular)> values = new (Vec3<T>, Vec3<T>)[at.Bodies];
        static Vec3<T> To(Vector3D v) => new(TReal.From(v.X), TReal.From(v.Y), TReal.From(v.Z));
        static Vector3D From(Vec3<T> v) => new(TReal.ToDouble(v.X), TReal.ToDouble(v.Y), TReal.ToDouble(v.Z));
        for (var i = 0; i < bodies.Count; i++)
            if (parts[bodies[i]].Body is var b && b < at.Bodies)
                values[b] = (To(impulses[i]), To(turns[i]));
        Send();
        BatchStep<T, TReal, DirectMemory>.Respond(BatchCell<T, DirectMemory>.Of(data, world), TReal.From(time), values);
        current = false;
        for (var i = 0; i < bodies.Count; i++)
        {
            var b = parts[bodies[i]].Body;
            (velocity[i], angular[i]) = b < at.Bodies ? (From(values[b].Linear), From(values[b].Angular)) : default;
        }
    }

    /// <summary>物体の、初めの位置から今の位置への移動と回転。</summary>
    public Pose Placement(int world, int body)
    {
        var (b, origin, _) = parts[body];
        if (b >= at.Bodies)
            return Pose.Identity;
        var pose = Motion(world, b);
        return new(pose.Position - pose.Rotation.Rotate(origin), pose.Rotation);
    }

    /// <summary>物体が属するまとまりの、時刻0での重心。</summary>
    public Vector3D Center(int body) => parts[body].Origin;

    /// <summary>固定した物から受けた力積の、初めからの積み上げを数え始める。</summary>
    public void KeepTally() => data.At.Tally = 1;

    /// <summary>
    /// 物体（の属するまとまり）が固定した物から受けた力積の、数え始めからの積み上げ [N·s]: 面に垂直な向き、摩擦の大きさ、
    /// 垂直な力積で重み付けした滑りの速さ [N·s·m/s]。
    /// </summary>
    public (double Normal, double Friction, double Slip) Tally(int world, int body)
    {
        var b = parts[body].Body;
        return b >= at.Bodies ? default : (Get(world, at.TallyAt + b * 3), Get(world, at.TallyAt + b * 3 + 1), Get(world, at.TallyAt + b * 3 + 2));
    }

    /// <summary>直前の刻みで支えていた点の、位置（まとまりの重心から）と、支える力 [N]。荷重の配分を確かめる時に使う。</summary>
    public IReadOnlyList<(Vector3D Arm, double Force)> Supports(int world)
    {
        var time = Get(world, at.SumAt + BatchStep<T, TReal, KernelMemory>.SupportTime);
        return [.. Enumerable.Range(0, Count(world, BatchStep<T, TReal, KernelMemory>.OldCount)).Select(k =>
            (Vector(world, at.OldAt + k * BatchSize.Old), Get(world, at.OldAt + k * BatchSize.Old + 3) / time))];
    }

    /// <summary>物体が属する、動くまとまりの、引力の源としての今の状態。</summary>
    public Attractor Attractor(int world, int body)
    {
        var b = parts[body].Body;
        var pose = Motion(world, b);
        var (velocity, angular) = Speeds(world, b);
        return new(body, masses[b], pose.Position, velocity, inertias[b].Turned(pose.Rotation), reach[b]) { Angular = angular };
    }

    /// <summary>物体の重心の速度と、属するまとまりの角速度。</summary>
    public (Vector3D Velocity, Vector3D Angular) Speed(int world, int body)
    {
        var (b, origin, center) = parts[body];
        if (b >= at.Bodies)
            return default;
        var (velocity, angular) = Speeds(world, b);
        return (velocity + Vector3D.Cross(angular, Motion(world, b).Rotation.Rotate(center - origin)), angular);
    }

    public JointState JointAt(int world, int joint)
    {
        var from = at.DriveAt + joints[joint] * BatchSize.Drive;
        var load = at.LoadAt + joints[joint] * 2;
        return new(Get(world, from), Get(world, load), Get(world, load + 1)) { Effort = Get(world, from + 2), Speed = SpeedOf(world, joint) };
    }

    /// <summary>Second の、First から見た速さ。Ball では、軸が傾く速さ。</summary>
    private double SpeedOf(int world, int joint)
    {
        var (setup, axis, mate) = axes[joint];
        (QuaternionD Turn, Vector3D Velocity, Vector3D Angular, Vector3D Center) Of(int b)
        {
            if (b < 0)
                return (QuaternionD.Identity, default, default, default);
            var (velocity, angular) = Speed(world, b);
            var placed = Placement(world, b);
            return (placed.Rotation, velocity, angular, placed.Transform(parts[b].Center));
        }
        var (first, second) = (Of(setup.First), Of(setup.Second));
        var along = first.Turn.Rotate(axis);
        if (setup.Kind == JointKind.Slide)
        {
            var point = setup.Second < 0 ? setup.Point : Placement(world, setup.Second).Transform(setup.Point);
            Vector3D At((QuaternionD Turn, Vector3D Velocity, Vector3D Angular, Vector3D Center) s) => s.Velocity + Vector3D.Cross(s.Angular, point - s.Center);
            return Vector3D.Dot(along, At(second) - At(first));
        }
        if (setup.Kind == JointKind.Ball)
        {
            var tilt = Vector3D.Cross(along, second.Turn.Rotate(mate));
            if (tilt.Length < 1e-9)
                return 0;
            along = tilt.Normalized();
        }
        return Vector3D.Dot(along, second.Angular - first.Angular);
    }

    /// <summary>物体が今までにぶつかった、最も速い速さ（面に垂直な向き）。</summary>
    public double StrongestImpact(int world, int body) => parts[body].Body < at.Bodies ? Get(world, at.ImpactAt + parts[body].Body) : 0;

    public double Time(int world) => Get(world, at.SumAt + BatchStep<T, TReal, KernelMemory>.Time);
    /// <summary>摩擦と衝突、関節の抵抗と範囲の端で失われ、熱になった運動エネルギー。</summary>
    /// <summary>前に呼んだ後に、2つの物体が触れた所で出た熱。熱を覚える時だけ。</summary>
    public IReadOnlyList<(int First, int Second, Vector3D Point, double Heat)> TakeHeat(int world)
    {
        if (at.HeatMost == 0)
            return [];
        var count = Count(world, at.HeatWhole - at.CountWhole);
        var taken = new (int, int, Vector3D, double)[count];
        for (var i = 0; i < count; i++)
        {
            var from = at.HeatAt + i * 4;
            taken[i] = (sorted[Count(world, at.HeatWhole - at.CountWhole + 1 + i * 2)], sorted[Count(world, at.HeatWhole - at.CountWhole + 2 + i * 2)],
                new(Get(world, from + 1), Get(world, from + 2), Get(world, from + 3)), Get(world, from));
        }
        Edit();
        mirrorWhole[Index(world, at.HeatWhole, at.StateWholeSize)] = 0;
        return taken;
    }

    public double Heat(int world) => Get(world, at.SumAt + BatchStep<T, TReal, KernelMemory>.Heat);
    /// <summary>関節のモーターがした仕事の合計。</summary>
    public double Work(int world) => Get(world, at.SumAt + BatchStep<T, TReal, KernelMemory>.Work);

    /// <summary>動かない物から今までに受けた、運動量と原点のまわりの角運動量。</summary>
    public (Vector3D Momentum, Vector3D Angular) FromWalls(int world)
    {
        var from = at.SumAt + BatchStep<T, TReal, KernelMemory>.Wall;
        return (Vector(world, from), Vector(world, from + 3));
    }

    /// <summary>条件で今までに出入りした量（Entered）と、条件で置き直して加わった量（Driven）。エネルギーは、運動と重力の位置の分。</summary>
    public (ConservedTotals Entered, ConservedTotals Driven) Exchanged(int world)
    {
        ConservedTotals Read(int from) => new(Get(world, from), Vector(world, from + 1), Vector(world, from + 4), Get(world, from + 7), 0) { Potential = -Vector3D.Dot(gravity, Vector(world, from + 8)) };
        return (Read(at.SumAt + BatchStep<T, TReal, KernelMemory>.Entered), Read(at.SumAt + BatchStep<T, TReal, KernelMemory>.Applied));
    }
    /// <summary>今までに、同時に触れた点の数の最大。</summary>
    public int MostContacts(int world) => Count(world, BatchStep<T, TReal, KernelMemory>.MostContacts);
    /// <summary>今までの衝突で、ばねの計算を繰り返した回数の最大。GPU の速さは、最も多い世界で決まる。</summary>
    public int MostBounces(int world) => Count(world, BatchStep<T, TReal, KernelMemory>.MostBounce);
    /// <summary>時刻0から進めた小刻みの数、衝突を解いた回数、その中でばねの計算を繰り返した回数の合計。</summary>
    public (int SubSteps, int Bounces, int Sweeps) Tally(int world) => (Count(world, BatchStep<T, TReal, KernelMemory>.SubSteps),
        Count(world, BatchStep<T, TReal, KernelMemory>.BounceCalls), Count(world, BatchStep<T, TReal, KernelMemory>.BounceSweeps));
    /// <summary>計算を止めた理由。止まった世界は、それより後の時刻へ進まない。</summary>
    public BatchFailure Failure(int world) => (BatchFailure)Count(world, BatchStep<T, TReal, KernelMemory>.Failure);

    /// <summary>運動量、原点のまわりの角運動量、運動エネルギー、重力の位置エネルギー。</summary>
    public ConservedTotals Totals(int world)
    {
        var sum = default(ConservedTotals);
        for (var b = 0; b < at.Bodies; b++)
        {
            var pose = Motion(world, b);
            var from = at.MotionAt + b * BatchSize.Motion;
            var (momentum, spin) = (Vector(world, from + 10), Vector(world, from + 13));
            var (velocity, angular) = Speeds(world, b);
            sum += new ConservedTotals(MassOf(world, b), momentum, Vector3D.Cross(pose.Position, momentum) + spin, (Vector3D.Dot(momentum, velocity) + Vector3D.Dot(spin, angular)) / 2, 0)
            {
                Potential = -MassOf(world, b) * Vector3D.Dot(gravity, pose.Position),
            };
        }
        return sum;
    }

    // ---- デバイスのメモリの中だけでのやり取り ----

    /// <summary>物体の姿勢（属するまとまりの重心の位置と、時刻0からの回転）を、[世界][物体] の順に、float 7個ずつ（位置3つ、四元数 x, y, z, w）で書くもの。</summary>
    /// <param name="bodies">書く順に並べた物体の番号。動かない物は含められない。</param>
    /// <remarks>返した Action は、命令を送るだけで、終わるのを待たない。</remarks>
    public Action<ArrayView<float>> PoseWriter(IReadOnlyList<int> bodies)
    {
        if (bodies.Any(b => parts[b].Body >= at.Bodies))
            throw new ArgumentException("動かない物体の姿勢は書けない");
        var slots = Keep(bodies.Select(b => parts[b].Body).ToArray());
        var kernel = accelerator.LoadKernel<BatchData<T>, ArrayView<int>, ArrayView<float>>(BatchExchange<T, TReal>.Poses);
        return to =>
        {
            Send();
            kernel(Worlds * bodies.Count, data, slots, to);
        };
    }

    /// <summary>世界ごとの状態を、StateLayout の並びで書くもの。</summary>
    public Action<ArrayView<float>> StateWriter(IReadOnlyList<int> bodies, IReadOnlyList<int> joints)
    {
        if (bodies.Any(b => parts[b].Body >= at.Bodies))
            throw new ArgumentException("動かない物体の状態は書けない");
        var (slots, links) = (Keep(bodies.Select(b => parts[b].Body).ToArray()), Keep(joints.Select(j => this.joints[j]).ToArray()));
        var kernel = accelerator.LoadKernel<BatchData<T>, ArrayView<int>, ArrayView<int>, ArrayView<float>>(BatchExchange<T, TReal>.States);
        return to =>
        {
            Send();
            kernel(Worlds * (bodies.Count + joints.Count + 1), data, slots, links, to);
        };
    }

    /// <summary>印（0 以外）の付いた世界で、物体 body とつながった物すべての、姿勢と動きを変えるもの。[世界] ごとに ChangeLayout の並びで渡す。</summary>
    public Action<ArrayView<int>, ArrayView<float>> Changer(int body, IReadOnlyList<int> joints)
    {
        var own = parts[body].Body;
        if (own >= at.Bodies)
            throw new ArgumentException("動かない物体の動きは変えられない");
        var links = Keep(joints.Select(j => this.joints[j]).ToArray());
        var kernel = accelerator.LoadKernel<BatchData<T>, int, ArrayView<int>, ArrayView<int>, ArrayView<float>>(BatchExchange<T, TReal>.Change);
        return (marked, changes) =>
        {
            Send();
            kernel(Worlds, data, own, links, marked, changes);
            current = false;
        };
    }

    /// <summary>印（0 以外）の付いた世界を、時刻0に戻す。終わるのを待たない。</summary>
    public void Reset(ArrayView<int> marked)
    {
        if (restore is null)
        {
            restore = accelerator.LoadKernel<BatchData<T>, ArrayView<int>, ArrayView<T>, ArrayView<int>, ArrayView<T>>(BatchExchange<T, TReal>.Restore);
            origin = (Keep(first), Keep(firstWhole), Keep(firstOrders.Length == 0 ? [T.Zero] : firstOrders));
        }
        Send();
        restore(Worlds, data, marked, origin.State, origin.Whole, origin.Orders);
        (current, commanded) = (false, true);
    }

    /// <summary>関節ごとの行動を、モーターへの指示にするもの。[世界][関節] の順に渡す。次の Step から効き、変えるまで続く。</summary>
    /// <param name="joints">関節の番号、行動の受け方、角度を追う速さの上限 [rad/s]、トルクの上限 [N·m]。</param>
    public Action<ArrayView<JointGoal>> Commander(IReadOnlyList<(int Joint, JointControl Control, double Fastest, double Most)> joints)
    {
        var slots = Keep(joints.SelectMany(j => new[] { this.joints[j.Joint], (int)j.Control }).ToArray());
        var limits = Keep(joints.SelectMany(j => new[] { (float)j.Fastest, (float)j.Most }).ToArray());
        var kernel = accelerator.LoadKernel<BatchData<T>, ArrayView<int>, ArrayView<float>, ArrayView<JointGoal>>(BatchExchange<T, TReal>.Command);
        return goals =>
        {
            Send();
            kernel(Worlds * joints.Count, data, slots, limits, goals);
            commanded = true;
        };
    }

    /// <summary>
    /// 行動を、物体に加える力の指示にするもの。[世界][行動] の順の値と、1つの世界の行動の数を渡す。次の Step から効き、変えるまで続く。
    /// </summary>
    /// <param name="pushes">物体の番号と、行動が 1 の時に重心に加える力とモーメント。World が偽なら、時刻0の向きで表した、物体と一緒に回る向き。</param>
    public Action<ArrayView<float>, int> Pusher(IReadOnlyList<(int Body, int Action, PushForce Swing, PushForce Middle, bool World, RotorSpec? Rotor)> pushes)
    {
        var rules = Keep(pushes.Select(p => new PushRule
        {
            Body = parts[p.Body].Body < at.Bodies ? parts[p.Body].Body : throw new BatchException("動かない物には、力を加えられません"),
            Action = p.Action, World = p.World ? 1 : 0,
            Fx = (float)p.Swing.Force.X, Fy = (float)p.Swing.Force.Y, Fz = (float)p.Swing.Force.Z, Mx = (float)p.Swing.Moment.X, My = (float)p.Swing.Moment.Y, Mz = (float)p.Swing.Moment.Z,
            Cx = (float)p.Middle.Force.X, Cy = (float)p.Middle.Force.Y, Cz = (float)p.Middle.Force.Z, Tx = (float)p.Middle.Moment.X, Ty = (float)p.Middle.Moment.Y, Tz = (float)p.Middle.Moment.Z,
            Rotor = p.Rotor is null ? 0 : 1, Diameter = (float)(p.Rotor?.Diameter ?? 0), Thrust = (float)(p.Rotor?.Thrust ?? 0), Power = (float)(p.Rotor?.Power ?? 0),
            Advance = (float)(p.Rotor?.Advance ?? 0), Ground = (float)(p.Rotor?.Ground ?? 0), Spin = p.Rotor?.Turn ?? 0,
            Ax = (float)(p.Rotor?.At.X ?? 0), Ay = (float)(p.Rotor?.At.Y ?? 0), Az = (float)(p.Rotor?.At.Z ?? 0),
        }).ToArray());
        var kernel = accelerator.LoadKernel<BatchData<T>, ArrayView<PushRule>, ArrayView<float>, int>(BatchExchange<T, TReal>.Push);
        (data.At.Pushed, data.At.Charged) = (1, 1);
        return (actions, stride) =>
        {
            Send();
            kernel(Worlds, data, rules, actions, stride);
            commanded = true;
        };
    }

    private ArrayView<TItem> Keep<TItem>(TItem[] values) where TItem : unmanaged
    {
        // 長さ 0 の配列は確保できないので、1つ分を確保して長さ 0 の範囲を返す（関節の無いシーン）。
        var buffer = accelerator.Allocate1D(values.Length == 0 ? new TItem[1] : values);
        kept.Add(buffer);
        return buffer.View.SubView(0, values.Length);
    }

    // ---- 状態の読み書き ----

    private static long Pointer(MemoryBuffer buffer) => buffer.NativePtr;

    private Pose Motion(int world, int b)
    {
        var from = at.MotionAt + b * BatchSize.Motion;
        return new(Vector(world, from) + Vector(world, from + 3), new QuaternionD(Get(world, from + 6), Get(world, from + 7), Get(world, from + 8), Get(world, from + 9)).Normalized());
    }

    private double MassScale(int world, int b) => Get(world, at.ScaleAt + b * BatchSize.Scale);
    private double MassOf(int world, int b) => masses[b] * MassScale(world, b);

    /// <summary>
    /// 印の付いた世界の、性質の倍率などを決めるもの。値は [世界][slots の順] で渡す。時刻0に戻すと元に戻るので、戻した後に呼ぶ。
    /// </summary>
    /// <param name="slots">
    /// Body は物体の番号（-1 は全体の摩擦）、Joint は関節の番号（Friction と Speed の時）。
    /// </param>
    public Action<ArrayView<int>, ArrayView<float>> Scaler(IReadOnlyList<(int Body, int Joint, ScaledProperty Property)> slots)
    {
        var places = Keep(slots.Select(s => at.ScaleAt + s.Property switch
        {
            ScaledProperty.Mass => Movable(s.Body) * BatchSize.Scale,
            ScaledProperty.Grip => s.Body < 0 ? (at.Bodies + 1) * BatchSize.Scale : parts[s.Body].Body * BatchSize.Scale + 1,
            ScaledProperty.JointFriction => joints[s.Joint] * BatchSize.Scale + 2,
            _ => joints[s.Joint] * BatchSize.Scale + 3,
        }).ToArray());
        var kernel = accelerator.LoadKernel<BatchData<T>, ArrayView<int>, ArrayView<int>, ArrayView<float>>(BatchExchange<T, TReal>.Scale);
        return (marked, values) =>
        {
            Send();
            kernel(Worlds * slots.Count, data, places, marked, values);
            current = false;
        };
        int Movable(int body) => parts[body].Body < at.Bodies ? parts[body].Body : throw new BatchException("動かない物の質量は変えられません");
    }

    private (Vector3D Velocity, Vector3D Angular) Speeds(int world, int b)
    {
        var from = at.MotionAt + b * BatchSize.Motion;
        return (Vector(world, from + 10) * (1 / MassOf(world, b)), inertias[b].Inverse().Turned(Motion(world, b).Rotation) * Vector(world, from + 13) * (1 / MassScale(world, b)));
    }

    /// <summary>解き切れないまま進んだ接触の回数と残った速さの誤りの最大 [m/s]、回数の上限で打ち切った衝突の数。</summary>
    public (long Unsettled, double Worst, long Cut) Unfinished(int world) =>
        (Count(world, BatchStep<T, TReal, KernelMemory>.Unsettled), Get(world, at.SumAt + BatchStep<T, TReal, KernelMemory>.Residue), Count(world, BatchStep<T, TReal, KernelMemory>.Cut));

    private long Index(int world, int i, int size) => data.Mixed != 0 ? (long)i * Worlds + world : (long)world * size + i;
    private Vector3D Vector(int world, int i) => new(Get(world, i), Get(world, i + 1), Get(world, i + 2));

    private double Get(int world, int i)
    {
        Fetch();
        return TReal.ToDouble(mirror[Index(world, i, at.StateSize)]);
    }

    private int Count(int world, int i)
    {
        Fetch();
        return mirrorWhole[Index(world, at.CountWhole + i, at.StateWholeSize)];
    }

    private void Put(int world, int i, IEnumerable<double> values)
    {
        foreach (var v in values)
            mirror[Index(world, i++, at.StateSize)] = TReal.From(v);
    }

    private void Fetch()
    {
        if (current)
            return;
        state.CopyToCPU(mirror);
        stateWholes.CopyToCPU(mirrorWhole);
        current = true;
    }

    private void FetchOrders()
    {
        if (commanded)
            orders.CopyToCPU(mirrorOrders);
        commanded = false;
    }

    private void Edit()
    {
        Fetch();
        edited = true;
    }

    private void Send()
    {
        if (ordered)
            orders.CopyFromCPU(mirrorOrders);
        ordered = false;
        if (!edited)
            return;
        state.CopyFromCPU(mirror);
        stateWholes.CopyFromCPU(mirrorWhole);
        edited = false;
    }

    // ---- 組み立て ----

    private static IEnumerable<double> Values(Vector3D v) => [v.X, v.Y, v.Z];
    private static IEnumerable<double> Values(Matrix m) => [m.XX, m.YY, m.ZZ, m.XY, m.YZ, m.ZX];

    private static void Put(double[] to, int at, IEnumerable<double> values)
    {
        foreach (var v in values)
            to[at++] = v;
    }

    /// <summary>関節への指示を、BatchSize.Order の並びにする。</summary>
    private static double[] Describe(JointMotor? motor, double brake) => motor switch
    {
        JointMotor.Turning m => [BatchStep<T, TReal, KernelMemory>.Turning, m.Speed, 0, 0, 0, 0, 0, m.Most, brake],
        JointMotor.Placing m => [BatchStep<T, TReal, KernelMemory>.Placing, m.Angle, m.Fastest, 0, 0, 0, 0, m.Most, brake],
        JointMotor.Swinging m => [BatchStep<T, TReal, KernelMemory>.Swinging, m.Middle, m.Reach, 2 * Math.PI / m.Period, m.Phase, m.OneSided ? 1 : 0, m.Fastest, m.Most, brake],
        JointMotor.Pushing m => [BatchStep<T, TReal, KernelMemory>.Pushing, m.Torque, 0, 0, 0, 0, 0, m.Most, brake],
        _ => [BatchStep<T, TReal, KernelMemory>.NoMotor, 0, 0, 0, 0, 0, 0, 0, brake],
    };

    private static int Other(Link link, int g) => link.A == g ? link.B : link.A;

    private static (Vector3D Axis, Vector3D Mate, Vector3D U, Vector3D V) Axes(RigidJoint j)
    {
        var axis = j.Axis.Normalized();
        var u = Vector3D.Cross(axis, Math.Abs(axis.X) < 0.7 ? Vector3D.UnitX : Vector3D.UnitY).Normalized();
        return (axis, j.SecondAxis?.Normalized() ?? axis, u, Vector3D.Cross(axis, u));
    }

    private static double Most(Vector3D v) => Math.Max(v.X, Math.Max(v.Y, v.Z));

    private static Group MakeGroup(Member[] own)
    {
        var mass = own.Sum(p => p.Shape.Mass + Most(p.Added.Mass));
        var origin = own.Aggregate(Vector3D.Zero, (sum, p) => sum + p.Shape.MassCenter * (p.Shape.Mass + Most(p.Added.Mass))) * (1 / mass);
        var (momentum, spin) = (Vector3D.Zero, Vector3D.Zero);
        foreach (var (shape, body, _, added) in own)
        {
            var (p, s) = shape.Motion(body.Velocity, origin);
            if (Most(added.Mass) > 0)
            {
                // 付加質量の分。
                var (more, turning) = shape.Motion(body.Velocity, shape.MassCenter);
                var extra = more * (Most(added.Mass) / shape.Mass);
                p += extra;
                s += Vector3D.Cross(shape.MassCenter - origin, extra) + shape.Inertia.Inverse() * turning * Most(added.Inertia);
            }
            (momentum, spin) = (momentum + p, spin + s);
        }
        return new()
        {
            Mass = mass, Origin = origin, Momentum = momentum, Spin = spin, Still = own.Any(p => p.Body.Fixed), Pivots = [.. own.Select(p => p.Body.Pivot).OfType<Vector3D>()],
            Inertia = own.Aggregate(new Matrix(), (sum, p) => sum + p.Shape.Inertia + Matrix.Inertia(Vector3D.Zero, 0, Most(p.Added.Inertia)) + Matrix.Inertia(p.Shape.MassCenter - origin, p.Shape.Mass + Most(p.Added.Mass), 0)),
            Radius = own.Max(p => (p.Shape.Center - origin).Length + p.Shape.Radius),
        };
    }

    /// <summary>シーンの関節に、支点を表す関節を加える。支点が1つなら玉、2つならちょうつがいと同じ動きになる。</summary>
    private static Link[] MakeLinks(Group[] groups, Member[] members, IReadOnlyList<RigidJoint> joints)
    {
        int Side(int body) => body == RigidJoint.Space ? -1 : members[body].Group;
        bool Moves(int g) => g >= 0 && !groups[g].Still;
        var links = joints.Select((j, i) => new Link(j, Side(j.First), Side(j.Second), i)).Where(l => Moves(l.A) || Moves(l.B)).ToList();
        for (var g = 0; g < groups.Length; g++)
        {
            if (groups[g] is not { Still: false, Pivots: [var pivot, ..] pivots } own)
                continue;
            var axes = pivots.Select(p => p - pivot).Where(d => d.Length > 1e-6 * own.Radius).Select(d => d.Normalized()).ToList();
            if (axes.Any(a => Vector3D.Cross(a, axes[0]).Length > 1e-6))
                throw new BatchException("一直線に並ばない3つの支点で留めた物は、まだ同時に動かせません");
            links.Add(new(new(axes.Count == 0 ? JointKind.Ball : JointKind.Hinge, RigidJoint.Space, 0, pivot, axes.Count == 0 ? Vector3D.UnitZ : axes[0]) { Collides = true }, -1, g, -1));
        }
        return [.. links];
    }

    /// <summary>動く物を、関節でつながった組ごとに、根から順に並べる。それぞれの物の、根の側の関節も返す。</summary>
    private static (int[] Order, Link?[] Parent) Arrange(Group[] groups, Link[] links)
    {
        bool Moves(int g) => g >= 0 && !groups[g].Still;
        var (order, parent) = (new List<int>(), new List<Link?>());
        var used = new HashSet<Link>();
        var seen = new HashSet<int>();
        void Grow(int g, Link? from)
        {
            if (!seen.Add(g))
                throw new BatchException("輪になった関節のつなぎ方は、まだ同時に動かせません");
            order.Add(g);
            parent.Add(from);
            foreach (var l in links.Where(l => (l.A == g || l.B == g) && used.Add(l)))
                Grow(Moves(Other(l, g)) ? Other(l, g) : throw new BatchException("動かない物や空間に2か所以上でつながった組は、まだ同時に動かせません"), l);
        }
        // 動かない物につながった組は、そこを根にする。
        foreach (var l in links.Where(l => !Moves(l.A) || !Moves(l.B)))
            if (used.Add(l))
                Grow(Moves(l.A) ? l.A : l.B, l);
        for (var g = 0; g < groups.Length; g++)
            if (Moves(g) && !seen.Contains(g))
                Grow(g, null);
        return ([.. order], [.. parent]);
    }

    private static BatchLayout Lay(int bodies, int parts, int pairs, int contacts, int drives, int ways, int span, int rowSpan, int near, int samples, int rules, int panels, int blown, int logged)
    {
        var at = new BatchLayout { Bodies = bodies, Pairs = pairs, Contacts = contacts, Springs = pairs == 0 ? 1 : 2 * contacts, Ways = ways, Span = span, RowSpan = rowSpan };
        at.Rows = Math.Max(3 * contacts + drives, 3 * at.Springs);
        var next = 0;
        int Take(int size)
        {
            var from = next;
            next += size;
            return from;
        }
        (at.Rules, at.RuleAt) = (rules, Take(rules * BatchSize.Rule));
        (at.BodyAt, at.PartAt, at.JointAt) = (Take(bodies * BatchSize.Body), Take(parts * BatchSize.Part), Take(bodies * BatchSize.Joint));
        at.FrictionAt = Take(2 * parts * parts);
        // 水が無ければ、場所を取らない。
        (at.WaterAt, at.WetAt) = (Take(samples > 0 ? BatchSize.Water : 0), Take(samples > 0 ? parts * BatchSize.Wet : 0));
        (at.AirAt, at.AirPartAt) = (Take(panels > 0 || blown > 0 ? BatchSize.Air : 0), Take(blown * BatchSize.AirPart));
        (at.SampleAt, at.PanelAt) = (Take(samples * BatchSize.Sample), Take(0));
        next = 0;
        at.RuleWhole = Take(rules * BatchSize.RuleWhole);
        (at.BodyWhole, at.PartWhole, at.WayWhole, at.PairWhole) = (Take(bodies * BatchSize.BodyWhole), Take(parts * BatchSize.PartWhole), Take(ways * 2), Take(0));
        next = 0;
        (at.MotionAt, at.DriveAt, at.SumAt, at.OldAt) = (Take(bodies * BatchSize.Motion), Take(bodies * BatchSize.Drive), Take(BatchStep<T, TReal, KernelMemory>.Sums), Take(contacts * BatchSize.Old));
        (at.KeptRateAt, at.OldBiasAt, at.OldMassAt) = (Take(ways), Take(ways), Take(ways * span));
        at.LoadAt = Take(bodies * 2);
        at.CarriedAt = Take(samples > 0 ? parts * BatchSize.Carried : 0);
        at.ImpactAt = Take(bodies);
        // 空間に固定した相手（番号 bodies）の分と、全体の摩擦の倍率も持つ。
        at.ScaleAt = Take((bodies + 1) * BatchSize.Scale + 1);
        at.RuleStateAt = Take(rules * BatchSize.RuleState);
        (at.HeatMost, at.HeatAt) = (logged, Take(logged * 4));
        at.TallyAt = Take(bodies * 3);
        at.StateSize = next;
        next = 0;
        (at.WeakWhole, at.CountWhole, at.OldWhole) = (Take(bodies), Take(BatchStep<T, TReal, KernelMemory>.Counts), Take(contacts * 2));
        at.HeatWhole = Take(logged > 0 ? 1 + logged * 2 : 0);
        at.StateWholeSize = next;
        next = 0;
        (at.SpeedAt, at.OffsetAt, at.TurnAt, at.WholeAt, at.CurveAt, at.ForceAt) = (Take((bodies + 1) * 6), Take(bodies * 3), Take(bodies * 12), Take(bodies * 10), Take(bodies * 6), Take(bodies * 6));
        (at.KeptAt, at.NeededAt, at.RateAt, at.FirstRateAt, at.ShiftAt, at.BiasAt, at.DampAt) = (Take(bodies * 6), Take(bodies), Take(ways), Take(ways), Take(ways), Take(ways), Take(ways));
        (at.AxisAt, at.MassAt, at.SplitAt) = (Take(ways * 6), Take(ways * span), Take(ways * span));
        (at.ContactAt, at.SpringAt, at.RowAt) = (Take(contacts * BatchSize.Contact), Take(at.Springs * BatchSize.Spring), Take(at.Rows * (3 + 2 * rowSpan)));
        (at.DrivenAt, at.PointAt, at.EdgeAt) = (Take(drives * BatchSize.Driven), Take(BatchSize.MostPoints * BatchSize.Point), Take(BatchSize.MostEdges * 12));
        at.Dense = Math.Min(at.Rows, BatchSize.MostDense);
        at.PairAt = Take(at.Dense * (2 * at.Dense + 4));
        at.PushAt = Take(bodies * 6);
        at.HeldAt = Take(1);
        at.OutsideAt = Take(bodies * 6);
        at.BlownAt = Take(blown > 0 ? bodies * 12 : 0);
        at.NearAt = Take(near * 2);
        at.WorkSize = next;
        next = 0;
        at.FlagWhole = Take(2 * bodies + ways);
        (at.ContactWhole, at.SpringWhole, at.RowWhole) = (Take(contacts * BatchSize.ContactWhole), Take(at.Springs * BatchSize.SpringWhole), Take(at.Rows * 2));
        (at.DrivenWhole, at.PointWhole) = (Take(drives * BatchSize.DrivenWhole), Take(3 * BatchSize.MostPoints));
        at.HeldWhole = Take(3);
        (at.RowMapAt, at.IslandAt) = (Take(at.Rows), Take(bodies));
        at.WorkWholeSize = next;
        return at;
    }
}
