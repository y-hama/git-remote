using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>
/// GPR の、せん断弾性率と体積弾性率 → ∞ の極限。速度の場は剛体運動（並進と回転）だけになり、変形 A は物体全体で1つの回転になる。
/// </summary>
/// <remarks>
/// 弾性波の往復を待たずに済むので、時間刻みは物体の速さだけで決まる。変形が一様な回転なので、質量の移動は厳密に解ける。
/// 残るのは運動量と角運動量の式だけで、量も少ないため CPU と FP64 で解く。
/// 衝突では、触れた面を強さが面積と硬さに比例するばねとみなし、ばねの硬さ → ∞ の極限を解く。
/// 重力で押し付けられている接触では、離れず食い込まない力積を、クーロンの摩擦とともに解く。
/// 関節は、ばねで近似せず、ずれが 0 になる力積を直接解く。1ステップの後の位置と速度の両方が関節の条件を満たす（RATTLE 法）。
/// </remarks>
public sealed partial class RigidSolver : IContinuumSolver, IRigidBodies
{
    /// <summary>触れているとみなすすき間。物体の厚さの半分（格子で表した形では格子の幅）を1とする。</summary>
    private const double touch = 1e-3;
    /// <summary>時刻を進めずに続けて解く衝突の回数の上限。</summary>
    private const int maxImpacts = 64;
    /// <summary>接触の力積を求める反復の回数の上限。</summary>
    private const int maxSweeps = 60;
    /// <summary>支える力の配分を決める時の、触れた点の柔らかさ。触れた点での動きやすさに対する割合。</summary>
    private const double yielding = 0.1;
    /// <summary>触れ合いが無く、関節のモーターや範囲の端だけを解く時の、同じ上限。</summary>
    private const int maxDrivenSweeps = 200;

    private sealed record Part(RigidGeometry Shape, int Group, double Modulus, ContactRule Rule);

    /// <summary>まとまって動く物体の組。</summary>
    private sealed class Group
    {
        public required double Mass { get; init; }
        /// <summary>1 ÷ 質量。中心が動かない組では 0。</summary>
        public required double Lightness { get; init; }
        /// <summary>変形していない時の、動きの中心（重心、または支点）。</summary>
        public required Vector3D Origin { get; init; }
        public required Matrix InverseInertia { get; init; }
        /// <summary>重心から見た、物体を囲む球の半径。</summary>
        public required double Radius { get; init; }
        /// <summary>変形していない時の重心の位置と、そのまわりの慣性モーメント。</summary>
        public required Vector3D MassCenter { get; init; }
        public required Matrix Inertia { get; init; }
        public required GroupHold Hold { get; init; }
        public Motion Motion;

        /// <summary>今は時空に無い。描かず、当たらず、力を及ぼさず、動かない。</summary>
        public bool Absent { get; set; }
        public bool Moves => !Absent && Hold != GroupHold.Still;
        public bool Pinned => Hold == GroupHold.Pinned;
        /// <summary>変形していない時の位置から、今の位置へ。</summary>
        public Vector3D Place(Vector3D p) => Motion.Position + Motion.Orientation.Rotate(p - Origin);
        public Vector3D Return(Vector3D p) => Origin + Motion.Orientation.Conjugate().Rotate(p - Motion.Position);
        public Pose Placement => new(Place(Vector3D.Zero), Motion.Orientation);
        /// <summary>角運動量、または力のモーメント t から角速度を求める。</summary>
        public Vector3D Turn(Vector3D t) => Turn(Motion.Orientation, t);
        public Vector3D Turn(QuaternionD orientation, Vector3D t) => orientation.Rotate(InverseInertia * orientation.Conjugate().Rotate(t));
        public Vector3D Velocity => Motion.Momentum * Lightness;
        public Vector3D Angular => Turn(Motion.Spin);
        /// <summary>全体の運動量と、原点のまわりの角運動量。</summary>
        public (Vector3D Momentum, Vector3D Angular) Total()
        {
            var center = Place(MassCenter);
            var momentum = VelocityAt(center) * Mass;
            var q = Motion.Orientation;
            return (momentum, Vector3D.Cross(center, momentum) + q.Rotate(Inertia * q.Conjugate().Rotate(Angular)));
        }

        public Vector3D VelocityAt(Vector3D p) => Velocity + Vector3D.Cross(Angular, p - Motion.Position);
    }

    /// <summary>まとまりの動ける範囲。Pinned は支点のまわりに回るだけで、中心は動かない。</summary>
    private enum GroupHold { Free, Pinned, Still }

    /// <summary>動きの中心（重心、または支点）の位置、向き、運動量、中心のまわりの角運動量。支点がある時の運動量は 0。</summary>
    private readonly record struct Motion(Vector3D Position, QuaternionD Orientation, Vector3D Momentum, Vector3D Spin);

    /// <summary>近い所にある物体の組。Rest は、これより遅い接触を衝突として扱わない速さ。</summary>
    private readonly record struct Pair(int First, int Second, double Margin, double Rest);

    /// <summary>押し付けられている1点。法線は組 A から組 B へ向き、力積は B が受ける向きを正とする。</summary>
    private sealed class Support
    {
        public required int First, Second, A, B;
        public required Vector3D Point, ArmA, ArmB, Normal, U, V;
        /// <summary>1ステップの後に許す、近づく速さ。</summary>
        public required double Bound;
        public required double Overlap, Friction, Scale;
        /// <summary>2つの物体の、面の硬さ E* [Pa]。</summary>
        public required double Hardness;
        /// <summary>力の配分を先に決める点か。関節でつながった物が、動かない物に触れる所。</summary>
        public required bool Shares;
        public double NormalMass, SlideMass, LiftMass, Push, SlideU, SlideV, Lift;
        public Vector3D Impulse => Normal * Push + U * SlideU + V * SlideV;
    }

    private readonly double courant, longestStep;
    private readonly Vector3D gravity;
    private readonly Part[] parts;
    private readonly double[] impacts;
    private readonly Group[] groups;
    private readonly Vector3D[] force, moment, remoteForce, remoteMoment;
    /// <summary>まとまりごとの、<see cref="SetLoad"/> で決めた力とトルク。</summary>
    private readonly (Vector3D Force, Vector3D Torque)[] loads;
    private readonly Joint[] joints;
    /// <summary>関節で直接つながった、まとまりの組。小さい番号を先にする。Collides は、ぶつかり合うか。</summary>
    private readonly Dictionary<(int, int), bool> joined = [];
    private Island[] islands = [];
    /// <summary>今の配置での、関節の条件。物体が動いたら作り直す。</summary>
    private Linkage[]? links;
    /// <summary>離れた所からの力の反作用のうち、シーンの物体でない相手が受ける力と、原点のまわりのモーメント。</summary>
    private (Vector3D Force, Vector3D Moment) borne;
    private List<Support> supports = [];
    /// <summary>まとまりごとの、固定した物から受けた力積の積み上げ（<see cref="Tally"/>）。</summary>
    private readonly (double Normal, double Friction, double Slip)[] tallies;
    /// <summary>supports を求めたステップの長さ。</summary>
    private double supportTime = 1;
    private List<(int First, int Second, Vector3D Point, double Heat)> warmed = [];
    private Vector3D outsideMomentum, outsideAngular;

    /// <param name="domain">格子の幅だけを使う。物体は領域の外へも動ける。</param>
    /// <param name="group">物体ごとの、「一体として扱う」グループの番号（0 から）。省くと、物体は別々に動く。</param>
    public RigidSolver(ContinuumGrid domain, IReadOnlyList<ContinuumBody> bodies, IReadOnlyList<int>? group = null)
        : this(bodies, [.. bodies.Select(_ => domain.CellSize)], group)
    {
        if (domain.EdgeX != Edge.Open || domain.EdgeY != Edge.Open || domain.EdgeZ != Edge.Open)
            throw new ArgumentException("剛体極限は、端が開いた領域だけを扱う");
    }

    /// <param name="cellSizes">物体ごとの格子の幅。式で表せない形にだけ使う。</param>
    /// <param name="gravity">一様な重力加速度 [m/s²]。</param>
    /// <param name="courant">他の物体に近い表面が1ステップに進む距離。物体の厚さの半分を1とする。</param>
    /// <param name="longestStep">Step で進める時の、時間刻みの上限 [s]。</param>
    /// <param name="joints">物体をつなぐ関節。</param>
    public RigidSolver(IReadOnlyList<ContinuumBody> bodies, IReadOnlyList<double> cellSizes, IReadOnlyList<int>? group = null, Vector3D gravity = default, double courant = 0.25, double longestStep = 0.01, IReadOnlyList<RigidJoint>? joints = null)
    {
        if (group is not null && group.Count != bodies.Count)
            throw new ArgumentException("グループの番号の数が、物体の数と合わない");
        (this.courant, this.longestStep, this.gravity) = (courant, longestStep, gravity);
        parts = [.. bodies.Select((b, i) => new Part(RigidGeometry.Of(b, cellSizes[i]), group?[i] ?? i, b.Material.Young / (1 - b.Material.Poisson * b.Material.Poisson), b.Contact))];
        impacts = new double[parts.Length];
        groups = [.. Enumerable.Range(0, parts.Select(p => p.Group).DefaultIfEmpty(-1).Max() + 1).Select(g => MakeGroup(g, bodies))];
        tallies = new (double, double, double)[groups.Length];
        (force, moment, remoteForce, remoteMoment) = (new Vector3D[groups.Length], new Vector3D[groups.Length], new Vector3D[groups.Length], new Vector3D[groups.Length]);
        loads = new (Vector3D, Vector3D)[groups.Length];
        this.joints = [.. (joints ?? []).Select(MakeJoint)];
        foreach (var j in this.joints)
        {
            var pair = (Math.Min(j.A, j.B), Math.Max(j.A, j.B));
            joined[pair] = joined.GetValueOrDefault(pair, true) && j.Setup.Collides;
        }
        islands = FindIslands();
        // 初めの速度のうち、関節が許さない成分は、関節の力積がすぐに打ち消す。
        CloseSpeeds();
        (outsideMomentum, outsideAngular) = (default, default);
        FindForces(0);
        TimeStep = NextStep(longestStep).Step;
        NaturalTime = FindNaturalTime();
    }

    public double TimeStep { get; private set; }

    /// <summary>磁石の力など、触れ合いと引力のほかに働く力。</summary>
    public IRemoteForces? Remote
    {
        get;
        set
        {
            field = value;
            FindForces(0);
        }
    }

    /// <summary>時刻0の配置で、最も速い動きが目に見えて進む時間。すれ違い、引き合い、回転のうち最も短いもの。動く物が無ければ無限大。</summary>
    public double NaturalTime { get; }
    /// <summary>物体どうしの引力の位置エネルギー。</summary>
    public double Attraction { get; private set; }
    /// <summary>物体どうしの引力が作る、最も深い重力ポテンシャルの大きさ [m²/s²]。</summary>
    public double DeepestPotential { get; private set; }
    public double Time { get; private set; }
    public long Steps { get; private set; }
    /// <summary>摩擦と衝突、関節の抵抗と範囲の端で失われ、熱になった運動エネルギー。</summary>
    public double Heat { get; private set; }
    /// <summary>衝突の回数や、ばねの反復の上限に達して、打ち切った数。</summary>
    private long cut;
    public (long Unsettled, double Worst, long Cut) Unfinished => (Unsettled.Count, Unsettled.Worst, cut);
    /// <summary>関節のモーターと、外から働かせた力（<see cref="SetLoad"/>）がした仕事の合計。動きを止めた分は負になる。</summary>
    public double Work { get; private set; }
    public JointState JointAt(int joint) => new(joints[joint].Value, joints[joint].Load.Force, joints[joint].Load.Torque) { Effort = joints[joint].Held[0], Speed = SpeedOf(joints[joint]) };
    /// <summary>熱が出た場所を覚えておくか。覚えた分は TakeHeat で受け取る。</summary>
    public bool KeepsHeat { get; set; }

    /// <summary>前に呼んだ後に、2つの物体が触れた所で出た熱。</summary>
    public IReadOnlyList<(int First, int Second, Vector3D Point, double Heat)> TakeHeat()
    {
        var taken = warmed;
        warmed = [];
        return taken;
    }

    /// <summary>物体が今までに剛体とぶつかった、最も速い速さ（面に垂直な向き）。</summary>
    public double StrongestImpact(int body) => impacts[body];
    /// <summary>一様な重力、動かない物体、支点から受けた、運動量と原点のまわりの角運動量。</summary>
    public (Vector3D Momentum, Vector3D Angular) Outside => (outsideMomentum, outsideAngular);

   
    public void Dispose()
    {
    }

    public void Step(int count = 1)
    {
        for (var i = 0; i < count; i++)
            Take(NextStep(longestStep).Step);
    }

    /// <summary>ちょうど time だけ進める。他のソルバや表示の時刻に合わせる時に使う。</summary>
    public void Run(double time) => Take(time);

    /// <summary>物体が、今あるか。</summary>
    public bool Present(int body) => !groups[parts[body].Group].Absent;

    /// <summary>物体（の属するまとまり）を、現れさせるか、消す。</summary>
    public void SetPresent(int body, bool present)
    {
        var g = groups[parts[body].Group];
        if (g.Absent == !present)
            return;
        g.Absent = !present;
        supports = [];
        // 無い物につないだ関節は、働かない。
        foreach (var j in joints)
            if (!Exists(j))
            {
                j.Load = default;
                Array.Clear(j.Held);
            }
        islands = FindIslands();
        (links, responding) = (null, null);
        weak.Clear();
        FindForces(0);
        TimeStep = NextStep(longestStep).Step;
    }

    /// <summary>力を受ければ動く物体か。今は無くても、現れれば動く。</summary>
    public bool Movable(int body) => groups[parts[body].Group].Hold != GroupHold.Still;

    /// <summary>条件で動かす物体（の属するまとまり）の、位置、向き、速度を決める。</summary>
    /// <param name="placement">初めの位置からの移動と回転。</param>
    /// <param name="velocity">動きの中心の速度。回転の速さは 0 にする。</param>
    public void Set(int body, Pose placement, Vector3D velocity)
    {
        var g = groups[parts[body].Group];
        g.Motion = new(placement.Transform(g.Origin), placement.Rotation, velocity * g.Mass, Vector3D.Zero);
        links = null;
    }

    /// <summary>物体の、初めの位置から今の位置への移動と回転。</summary>
    public Pose Placement(int body) => groups[parts[body].Group].Placement;

    /// <summary>物体が属するまとまりの、動きの中心（重心、または支点。初めの位置）と、力を受けた時の動きやすさ。</summary>
    public (Vector3D Center, double Lightness, Matrix Turning, bool Moves) Hold(int body)
    {
        var g = groups[parts[body].Group];
        return (g.Origin, g.Lightness, g.InverseInertia, g.Moves);
    }

    public (Vector3D Center, double Lightness, Matrix Turning, bool Moves) Wet(int body)
    {
        var g = groups[parts[body].Group];
        if (!g.Pinned)
            return Hold(body);
        // 支点の物の Origin は支点。重心のまわりの慣性は、時刻0の形から求め直す。
        var own = parts.Where(p => p.Group == parts[body].Group).ToArray();
        var mass = own.Sum(p => p.Shape.Mass);
        var inertia = own.Aggregate(new Matrix(), (sum, p) => sum + p.Shape.Inertia + Matrix.Inertia(p.Shape.MassCenter - g.MassCenter, p.Shape.Mass, 0));
        return (g.MassCenter, 1 / mass, inertia.Inverse(), true);
    }

    /// <summary>今の位置 p での、物体の速度。</summary>
    public Vector3D VelocityAt(int body, Vector3D p) => groups[parts[body].Group].VelocityAt(p);

    /// <summary>
    /// 物体（の属するまとまり）に、外から働かせ続ける力（重心にかかる）とトルクを決める。次に決め直すまで働く。
    /// 何が力を出すか（推進器、学習の行動、操作など）は、呼ぶ側が決める。出入りした運動量と仕事は、<see cref="Outside"/> と <see cref="Work"/> に数える。
    /// </summary>
    public void SetLoad(int body, Vector3D push, Vector3D torque)
    {
        var i = parts[body].Group;
        var (change, twist) = (push - loads[i].Force, torque - loads[i].Torque);
        loads[i] = (push, torque);
        var g = groups[i];
        if (!g.Moves)
            return;
        force[i] += change;
        moment[i] += twist + (g.Pinned ? Vector3D.Cross(g.Place(g.MassCenter) - g.Motion.Position, change) : Vector3D.Zero);
    }

    /// <summary>他のソルバが求めた力積と、点 at のまわりの角力積を加える。</summary>
    public void Push(int body, Vector3D impulse, Vector3D at, Vector3D turn)
    {
        var g = groups[parts[body].Group];
        if (!g.Moves)
        {
            outsideMomentum -= impulse;
            outsideAngular -= Vector3D.Cross(at, impulse) + turn;
            return;
        }
        var before = g.Total();
        Push(g, g.Pinned ? Vector3D.Zero : impulse, Vector3D.Cross(at - g.Motion.Position, impulse) + turn);
        if (!g.Pinned)
        {
            if (islands.Any(i => i.Members.Contains(parts[body].Group)))
                CloseSpeeds();
            return;
        }
        var after = g.Total();
        outsideMomentum += after.Momentum - before.Momentum - impulse;
        outsideAngular += after.Angular - before.Angular - Vector3D.Cross(at, impulse) - turn;
        if (islands.Any(i => i.Members.Contains(parts[body].Group)))
            CloseSpeeds();
    }

    /// <summary>物体の重心の速度と、属するまとまりの角速度。</summary>
    public (Vector3D Velocity, Vector3D Angular) Speed(int body)
    {
        var g = groups[parts[body].Group];
        return (g.VelocityAt(g.Place(parts[body].Shape.MassCenter)), g.Angular);
    }

    /// <summary>今の位置 p から、物体の表面までの符号付きの距離（外側が正）。格子で表した形では、格子2つ分より離れると格子2つ分の値を返す。</summary>
    public double Distance(int body, Vector3D p) => parts[body].Shape.Look(groups[parts[body].Group].Return(p)).Distance;

    /// <summary>物体を囲む球の、今の中心と半径。</summary>
    public (Vector3D Center, double Radius) Bounds(int body) => (groups[parts[body].Group].Place(parts[body].Shape.Center), parts[body].Shape.Radius);

    public Vector3D MassCenter(int body) => groups[parts[body].Group].Place(parts[body].Shape.MassCenter);

    public ConservedTotals[] Totals() => [.. parts.Select(p =>
    {
        var g = groups[p.Group];
        if (g.Absent)
            return default;
        var center = g.Place(p.Shape.MassCenter);
        var (velocity, q) = (g.VelocityAt(center), g.Motion.Orientation);
        var angular = g.Angular;
        var spin = q.Rotate(p.Shape.Inertia * q.Conjugate().Rotate(angular));
        return new ConservedTotals(p.Shape.Mass, velocity * p.Shape.Mass, Vector3D.Cross(center, velocity) * p.Shape.Mass + spin,
            (p.Shape.Mass * Vector3D.Dot(velocity, velocity) + Vector3D.Dot(angular, spin)) / 2, 0)
        {
            // 物体どうしの引力の分は、Attraction に含める。
            Potential = g.Moves ? -p.Shape.Mass * Vector3D.Dot(gravity, center) : 0,
        };
    })];

    public IEnumerable<MaterialSample> Samples()
    {
        for (var i = 0; i < parts.Length; i++)
        if (Present(i))
        foreach (var (position, mass, volume) in parts[i].Shape.Pieces)
        {
            var at = groups[parts[i].Group].Place(position);
            yield return new(i, mass, volume, at, groups[parts[i].Group].VelocityAt(at));
        }
    }

    /// <summary>まとまりの動き方。動きの中心（重心、または支点）と、そのまわりの慣性の逆。</summary>
    private static (GroupHold Hold, Vector3D Center, Matrix Turn) Holding(IReadOnlyList<ContinuumBody> own, double mass, Vector3D origin, Matrix inertia, double radius)
    {
        // 支点が2つあれば、それらを結ぶ軸のまわりにだけ回る。1つでも動かない物体があるか、軸から外れた3つ目の支点があれば、全体が動かない。
        var pivots = own.Select(p => p.Pivot).OfType<Vector3D>().ToList();
        var axis = pivots.Select(p => p - pivots[0]).Where(d => d.Length > 1e-6 * radius).Select(d => d.Normalized()).ToList();
        var hold = own.Any(p => p.Fixed) || axis.Any(a => Vector3D.Cross(a, axis[0]).Length > 1e-6) ? GroupHold.Still : pivots.Count > 0 ? GroupHold.Pinned : GroupHold.Free;
        var center = hold == GroupHold.Pinned ? pivots[0] : origin;
        var around = inertia + Matrix.Inertia(origin - center, mass, 0);
        var turn = around.Inverse();
        if (axis.Count > 0)
        {
            var u = axis[0];
            turn = Matrix.Square(u, 1 / Vector3D.Dot(u, around * u));
        }
        return (hold, center, turn);
    }

    /// <summary><see cref="ScreenBatch"/> が、同じ値の <see cref="IRigidBodies.Hold"/> を返すためのもの。</summary>
    internal static (Vector3D Center, double Lightness, Matrix Turning, bool Moves) Held(IReadOnlyList<(RigidGeometry Shape, ContinuumBody Body)> own)
    {
        var mass = own.Sum(p => p.Shape.Mass);
        var origin = own.Aggregate(Vector3D.Zero, (sum, p) => sum + p.Shape.MassCenter * p.Shape.Mass) * (1 / mass);
        var inertia = own.Aggregate(new Matrix(), (sum, p) => sum + p.Shape.Inertia + Matrix.Inertia(p.Shape.MassCenter - origin, p.Shape.Mass, 0));
        var radius = own.Max(p => (p.Shape.Center - origin).Length + p.Shape.Radius);
        var (hold, center, turn) = Holding([.. own.Select(p => p.Body)], mass, origin, inertia, radius);
        return (center, hold == GroupHold.Free ? 1 / mass : 0, hold == GroupHold.Still ? new() : turn, hold != GroupHold.Still);
    }

    /// <summary>支点の物を、支点の無い物とみなした <see cref="Held"/>。重心、質量の逆数、重心のまわりの慣性の逆行列。</summary>
    internal static (Vector3D Center, double Lightness, Matrix Turning, bool Moves) Unpinned(IReadOnlyList<(RigidGeometry Shape, ContinuumBody Body)> own)
    {
        var held = Held(own);
        return held is { Moves: true, Lightness: 0 }
            ? Held([.. own.Select(p => (p.Shape, p.Body with { Pivot = null }))])
            : held;
    }

    /// <summary>初めの速度の場を、運動量と角運動量を保って剛体運動に置き換える。</summary>
    private Group MakeGroup(int number, IReadOnlyList<ContinuumBody> bodies)
    {
        var own = parts.Select((p, i) => (p.Shape, Body: bodies[i], p.Group)).Where(p => p.Group == number).ToList();
        if (own.Count == 0)
            throw new ArgumentException($"グループ {number} に物体が無い");
        var mass = own.Sum(p => p.Shape.Mass);
        var origin = own.Aggregate(Vector3D.Zero, (sum, p) => sum + p.Shape.MassCenter * p.Shape.Mass) * (1 / mass);
        var inertia = own.Aggregate(new Matrix(), (sum, p) => sum + p.Shape.Inertia + Matrix.Inertia(p.Shape.MassCenter - origin, p.Shape.Mass, 0));
        var radius = own.Max(p => (p.Shape.Center - origin).Length + p.Shape.Radius);
        var (hold, center, turn) = Holding([.. own.Select(p => p.Body)], mass, origin, inertia, radius);
        var (momentum, spin) = (Vector3D.Zero, Vector3D.Zero);
        if (hold != GroupHold.Still)
            foreach (var (shape, body, _) in own)
            {
                var (p, s) = shape.Motion(body.Velocity, center);
                (momentum, spin) = (momentum + p, spin + s);
            }
        if (hold == GroupHold.Pinned)
            momentum = Vector3D.Zero;
        return new()
        {
            Mass = mass, Lightness = hold == GroupHold.Free ? 1 / mass : 0, Origin = center, InverseInertia = hold == GroupHold.Still ? new() : turn,
            MassCenter = origin, Inertia = inertia, Hold = hold, Radius = radius, Motion = new(center, QuaternionD.Identity, momentum, spin),
        };
    }

    /// <summary>今の位置で、触れ合いの他に各まとまりが受ける力と、重心のまわりのモーメント。</summary>
    /// <param name="elapsed">前に求めてから、物体が動いた時間。</param>
    private void FindForces(double elapsed)
    {
        Array.Clear(moment);
        Array.Clear(remoteForce);
        borne = default;
        Array.Clear(remoteMoment);
        (Attraction, DeepestPotential) = (0, 0);
        var bodies = groups.Select((_, i) => Attractor(i)).ToArray();
        var center = bodies.Select(b => b.Center).ToArray();
        for (var i = 0; i < groups.Length; i++)
            force[i] = groups[i].Moves ? gravity * groups[i].Mass : Vector3D.Zero;
        for (var a = 0; a < groups.Length; a++)
        for (var b = a + 1; b < groups.Length; b++)
        {
            // 関節でつないだ物は重なっていることがあり、離れた物の引力の式は使えない。
            if (!groups[a].Moves || !groups[b].Moves || joined.ContainsKey((a, b)))
                continue;
            var (pull, first, second, energy) = Newton.Pull(bodies[a], bodies[b]);
            Attraction += energy;
            // 物体の表面での深さも含める。
            DeepestPotential = Math.Max(DeepestPotential, Math.Max(Newton.Depth(bodies[a]), Newton.Depth(bodies[b])));
            (force[a], force[b]) = (force[a] - pull, force[b] + pull);
            (moment[a], moment[b]) = (moment[a] + first, moment[b] + second);
        }
        for (var i = 0; i < groups.Length; i++)
            if (groups[i].Moves)
                (force[i], moment[i]) = (force[i] + loads[i].Force, moment[i] + loads[i].Torque);
        foreach (var (body, push, at, twist) in Remote?.Act(elapsed) ?? [])
        {
            if (body == RemoteForces.Outside)
            {
                borne = (borne.Force + push, borne.Moment + twist + Vector3D.Cross(at, push));
                continue;
            }
            var i = parts[body].Group;
            var turned = twist + Vector3D.Cross(at - center[i], push);
            (remoteForce[i], remoteMoment[i]) = (remoteForce[i] + push, remoteMoment[i] + turned);
            if (groups[i].Moves)
                (force[i], moment[i]) = (force[i] + push, moment[i] + turned);
        }
        FindAir(elapsed);
        // 支点のある物体では、重心にかかる力が支点のまわりのモーメントになる。
        for (var i = 0; i < groups.Length; i++)
            if (groups[i].Pinned)
                moment[i] += Vector3D.Cross(center[i] - groups[i].Motion.Position, force[i]);
    }

    private Attractor Attractor(int group)
    {
        var g = groups[group];
        var center = g.Place(g.MassCenter);
        return new(group, g.Mass, center, g.VelocityAt(center), g.Inertia.Turned(g.Motion.Orientation), g.Radius);
    }

    /// <summary>動けるまとまりの、引力の源としての今の状態。Body は、まとまりの中の物体の1つ。</summary>
    public IReadOnlyList<Attractor> Attractors() =>
        [.. Enumerable.Range(0, groups.Length).Where(g => groups[g].Moves).Select(g => Attractor(g) with { Body = Array.FindIndex(parts, p => p.Group == g) })];

    /// <summary>物体1つの、今の状態。Body は物体の番号。</summary>
    public Attractor Member(int body)
    {
        var (shape, g) = (parts[body].Shape, groups[parts[body].Group]);
        var center = g.Place(shape.MassCenter);
        return new(body, shape.Mass, center, g.VelocityAt(center), shape.Inertia.Turned(g.Motion.Orientation), shape.Radius) { Angular = g.Angular };
    }

    /// <summary>2つの物体が、同じまとまりとして動くか。</summary>
    public bool Together(int a, int b) => parts[a].Group == parts[b].Group;

    /// <summary>引き合う組が、互いの位置を大きく変えるまでの時間。</summary>
    private double PullTime(int a, int b)
    {
        var (ga, gb) = (groups[a], groups[b]);
        if (!ga.Moves || !gb.Moves || joined.ContainsKey((a, b)))
            return double.PositiveInfinity;
        var r = (ga.Place(ga.MassCenter) - gb.Place(gb.MassCenter)).Length;
        return Math.Sqrt(r * r * r / (Newton.Constant * (ga.Mass + gb.Mass)));
    }

    private double FindNaturalTime()
    {
        var time = double.PositiveInfinity;
        var fastest = 0.0;
        for (var a = 0; a < groups.Length; a++)
        {
            var ga = groups[a];
            if (gravity != Vector3D.Zero && ga.Moves)
                time = Math.Min(time, Math.Sqrt(ga.Radius / gravity.Length));
            if (ga.Angular.Length is > 0 and var turn)
                time = Math.Min(time, 1 / turn);
            fastest = Math.Max(fastest, ga.VelocityAt(ga.Place(ga.MassCenter)).Length);
            for (var b = a + 1; b < groups.Length; b++)
            {
                var gb = groups[b];
                var (pa, pb) = (ga.Place(ga.MassCenter), gb.Place(gb.MassCenter));
                var speed = (ga.VelocityAt(pa) - gb.VelocityAt(pb)).Length;
                time = Math.Min(time, Math.Min(PullTime(a, b), speed > 0 ? (pa - pb).Length / speed : double.PositiveInfinity));
            }
        }
        // 止まっている物体だけなら、引力で動き出すまでの長い時間を待たせない。
        return fastest == 0 && groups.All(g => g.Angular.Length == 0) ? 0 : time;
    }

    /// <summary>次の時間刻みと、その間に触れるかもしれない物体の組。</summary>
    private (double Step, List<Pair> Pairs) NextStep(double limit)
    {
        var step = Math.Min(limit, Remote?.LongestStep ?? limit);
        // 媒質の力は速さで変わるので、長い時間を1回で進めない。
        if (shapes is not null)
            step = Math.Min(step, longestStep);
        // 媒質の中の薄い板は、付加質量のモーメントで速く向きを変える。
        if (plates)
            step = Math.Min(step, 1.0 / 960);
        for (var i = 0; i < groups.Length; i++)
        {
            var g = groups[i];
            if (g.Angular.Length is > 0 and var turn)
                step = Math.Min(step, 0.1 / turn);
            // 支点のまわりの揺れ。
            if (g.Pinned && g.Turn(moment[i]).Length is > 0 and var twist)
                step = Math.Min(step, 0.02 / Math.Sqrt(twist));
            for (var j = i + 1; j < groups.Length; j++)
                step = Math.Min(step, 0.004 * PullTime(i, j));
        }
        foreach (var (members, own, _) in islands)
        foreach (var i in members)
        {
            var g = groups[i];
            if (g.Angular.Length is > 0 and var turn)
                step = Math.Min(step, 0.03 / turn);
            // 関節のまわりの揺れ。
            if (force[i].Length / g.Mass is > 0 and var pull)
                step = Math.Min(step, 0.02 * Math.Sqrt(own.Select(k => joints[k]).Where(j => j.A == i || j.B == i).Max(j => (j.Setup.Point - g.Origin).Length + 0.15 * g.Radius * g.Radius / Math.Max((j.Setup.Point - g.Origin).Length, 1e-3 * g.Radius)) / pull));
        }
        var close = new List<(int A, int B, double Apart, double Speed, double Pull, double Scale)>();
        var place = parts.Select(p => (Center: groups[p.Group].Place(p.Shape.Center), Turn: groups[p.Group].Angular.Length * p.Shape.Radius)).ToArray();
        for (var a = 0; a < parts.Length; a++)
        for (var b = a + 1; b < parts.Length; b++)
        {
            var (ga, gb) = (groups[parts[a].Group], groups[parts[b].Group]);
            if (ga == gb || ga.Absent || gb.Absent || !ga.Moves && !gb.Moves || joined.TryGetValue((Math.Min(parts[a].Group, parts[b].Group), Math.Max(parts[a].Group, parts[b].Group)), out var collides) && !collides)
                continue;
            // 積み重なった物体は同じ重力を受けるので、差ではなく大きい方を使う。
            var pull = Math.Max(force[parts[a].Group].Length / ga.Mass, force[parts[b].Group].Length / gb.Mass);
            var speed = (ga.VelocityAt(place[a].Center) - gb.VelocityAt(place[b].Center)).Length + place[a].Turn + place[b].Turn + pull * step;
            var apart = (place[a].Center - place[b].Center).Length - parts[a].Shape.Radius - parts[b].Shape.Radius;
            // 床のような大きな物は、囲む球では大きすぎる。小さい方の球の中心から、大きい方の表面までの距離でも調べる。
            if (apart < 0)
                apart = Math.Max(apart, parts[a].Shape.Radius < parts[b].Shape.Radius ? Distance(b, place[a].Center) - parts[a].Shape.Radius : Distance(a, place[b].Center) - parts[b].Shape.Radius);
            var scale = Math.Min(parts[a].Shape.Scale, parts[b].Shape.Scale);
            if (speed > 0)
                step = Math.Min(step, Math.Max(apart / 2, courant * scale) / speed);
            if (pull > 0 && apart < courant * scale)
                step = Math.Min(step, 0.02 * Math.Sqrt(scale / pull));
            close.Add((a, b, apart, speed, pull, scale));
        }
        // 残りをちょうど割り切る長さにし、最後に極端に短いステップを残さない。
        step = limit / Math.Ceiling(limit / step - 1e-9);
        return (step, [.. close.Where(c => c.Apart <= c.Speed * step + touch * c.Scale)
            .Select(c => new Pair(c.A, c.B, c.Speed * step + touch * c.Scale, Math.Max(1e-9 * c.Speed, 0.04 * Math.Sqrt(c.Scale * c.Pull))))]);
    }

    /// <summary>計算量の目安に使う、物体1つ（位置、向き、速度、角速度）と触れた点1つ（位置、向き、すき間、力）の大きさ。</summary>
    private const int BodyBytes = 13 * sizeof(double), ContactBytes = 10 * sizeof(double);

    private void Take(double time)
    {
        var remaining = time;
        var impacts = 0;
        while (remaining > 0)
        {
            var (step, pairs) = NextStep(remaining);
            var placed = new Dictionary<int, PlacedShape>();
            foreach (var p in pairs)
            foreach (var i in new[] { p.First, p.Second })
                if (!placed.ContainsKey(i))
                    placed[i] = new(parts[i].Shape, groups[parts[i].Group].Placement);
            var found = new Manifold?[pairs.Count];
            void Look(int i) => found[i] = RigidContacts.Find(pairs[i].First, placed[pairs[i].First], pairs[i].Second, placed[pairs[i].Second], pairs[i].Margin);
            if (pairs.Count < 32)
                for (var i = 0; i < pairs.Count; i++)
                    Look(i);
            else
                Parallel.For(0, pairs.Count, Look);

            // 速く近づく点は、触れる時刻まで進めてから衝突として解く。遅い点は、食い込まないように支える。
            var hit = false;
            var held = new List<(Manifold, Touch)>();
            for (var i = 0; i < found.Length; i++)
            {
                if (found[i] is not { } m)
                    continue;
                var scale = Scale(m);
                foreach (var t in m.Points)
                {
                    var closing = Closing(m, t);
                    if (impacts >= maxImpacts || closing <= pairs[i].Rest)
                    {
                        // 上限の後は、速く近づく点も跳ね返さずに支えるため、反発が失われる。
                        if (closing > pairs[i].Rest)
                            cut++;
                        held.Add((m, t));
                    }
                    else if (t.Gap <= touch * scale)
                        hit = true;
                    else
                        step = Math.Min(step, t.Gap / closing);
                }
            }
            // 関節が範囲の端に着く時刻まで進めてから、止める。
            var ends = new List<Lever>();
            foreach (var (joint, _, lever, gap) in Ends())
            {
                var closing = -Rate(lever);
                if (closing <= 1e-9 || impacts >= maxImpacts)
                    continue;
                if (gap <= EndGap(joint))
                    ends.Add(lever);
                else
                    step = Math.Min(step, gap / closing);
            }
            if (!hit && ends.Count > 0)
            {
                StopAtEnds(ends);
                impacts++;
                continue;
            }
            if (hit)
            {
                UniPhys.Compute.WorkMeter.Current?.Add("RigidSolver.contacts", found.Sum(f => f?.Points.Count ?? 0), ContactBytes);
                Bounce([.. found.Zip(pairs).Where(f => f.First is not null).Select(f => (f.First!, f.Second.Rest))]);
                impacts++;
                continue;
            }
            Advance(step, held);
            if (UniPhys.Compute.WorkMeter.Current is { } meter)
            {
                meter.Add("RigidSolver.bodies", parts.Length, BodyBytes);
                meter.Add("RigidSolver.contacts", held.Count, ContactBytes);
            }
            TimeStep = step;
            remaining -= step;
            impacts = 0;
        }
        Time += time;
        Steps++;
    }

    private double Scale(Manifold m) => Math.Min(parts[m.First].Shape.Scale, parts[m.Second].Shape.Scale);

    private double Closing(Manifold m, Touch t) =>
        Vector3D.Dot(groups[parts[m.First].Group].VelocityAt(t.Point) - groups[parts[m.Second].Group].VelocityAt(t.Point), t.Normal);

    /// <summary>
    /// 半分の力積 → 移動 → 半分の力積。一様な重力の放物線は厳密に解ける。支える力積と摩擦は、ステップの後の速度が条件を満たすように決める。
    /// </summary>
    private void Advance(double time, List<(Manifold, Touch)> held)
    {
        var start = groups.Select(g => (g.Motion, g.Velocity, g.Angular)).ToArray();
        startSpeeds = [.. start.Select((s, i) => groups[i].Moves ? (s.Velocity, s.Angular) : default)];
        var pinned = PinnedTotals();
        for (var i = 0; i < groups.Length; i++)
            Push(groups[i], force[i] * time, moment[i] * time);
        var pushed = groups.Select(g => g.Motion).ToArray();
        (List<Support> Held, List<Drive> Drives, (Vector3D[], Vector3D[], double[][]) Result) solved;
        var near = new HashSet<(Joint, int)>();
        while (true)
        {
            var (damped, rows) = Damped(time, weak);
            var tried = MakeSupports(damped, held, time, start);
            // 触れた2つの間のモーターがすべて動きを決めていると、押し合っても離れられない。力の上限のある反復に回す。
            var jammed = tried.Where(s => s.NormalMass == 0).SelectMany(s => MotorsBetween(s.A, s.B)).Where(j => !weak.Contains(j)).ToArray();
            if (jammed.Length > 0)
            {
                weak = [.. weak, .. jammed];
                continue;
            }
            var driven = MakeDrives(damped, rows, time, near);
            solved = (tried, driven, Solve(damped, rows, tried, driven, time, start));
            var motors = driven.Where(d => d.Kind == DriveKind.Motor).ToArray();
            // 直接解いたモーターが強さの上限を超えたら、上限のある反復に回して解き直す。
            Joint[] over = [.. motors.Where(d => Math.Abs(d.Push) > d.Most).Select(d => d.Memory!.Value.Joint)];
            var passed = Passed(driven, time).Where(near.Add).Count();
            if (over.Length == 0 && passed == 0)
            {
                weak = [.. motors.Where(d => Math.Abs(d.Push) > 0.95 * d.Most).Select(d => d.Memory!.Value.Joint)];
                break;
            }
            weak = [.. weak, .. over];
            for (var i = 0; i < groups.Length; i++)
                groups[i].Motion = pushed[i];
        }
        (supports, supportTime) = (solved.Held, time);
        var drives = solved.Drives;
        var (move, turn, bonds) = solved.Result;
        foreach (var s in supports)
        {
            // 力積がした仕事。すべて摩擦と、弾まない接触で失われる分である。
            var (a, b) = (groups[s.A], groups[s.B]);
            Vector3D Mean(Group g, int i, Vector3D arm) => (start[i].Velocity + g.Velocity + Vector3D.Cross(start[i].Angular + g.Angular, arm)) * 0.5;
            var lost = -Vector3D.Dot(s.Impulse, Mean(b, s.B, s.ArmB) - Mean(a, s.A, s.ArmA));
            Heat += lost;
            if (KeepsHeat && lost != 0)
                warmed.Add((s.First, s.Second, s.Point, lost));
        }
        foreach (var j in joints)
        {
            Array.Clear(j.Held);
            if (j.Motor is JointMotor.Swinging swing)
                j.Clock += 2 * Math.PI / swing.Period * time;
        }
        // 外から働かせる力がした仕事と、与えた運動量。支点の物の運動量は、AccountPinned が数える。
        for (var i = 0; i < groups.Length; i++)
        {
            var g = groups[i];
            var (push, torque) = loads[i];
            if (!g.Moves || push == Vector3D.Zero && torque == Vector3D.Zero)
                continue;
            var center = g.Place(g.MassCenter);
            var velocity = (start[i].Velocity + Vector3D.Cross(start[i].Angular, center - start[i].Motion.Position) + g.VelocityAt(center)) * 0.5;
            Work += (Vector3D.Dot(push, velocity) + Vector3D.Dot(torque, (start[i].Angular + g.Angular) * 0.5)) * time;
            if (g.Pinned)
                continue;
            outsideMomentum += push * time;
            outsideAngular += (Vector3D.Cross(center + velocity * (time / 2), push) + torque) * time;
        }
        foreach (var d in drives)
        {
            if (d.Memory is { } memory)
                memory.Joint.Held[memory.Slot] = d.Push / time;
            var work = d.Push * (d.Start + Rate(d.Lever)) / 2;
            if (d.Kind == DriveKind.Motor)
                Work += work;
            else
                Heat -= work;
        }
        var from = groups.Select(g => g.Motion.Position).ToArray();
        for (var i = 0; i < groups.Length; i++)
        {
            var g = groups[i];
            if (!g.Moves)
                continue;
            // 位置と向きは、ステップの前後の平均の速度で動かす。
            var shift = (g.Motion.Momentum + start[i].Motion.Momentum) * (0.5 * g.Lightness * time) + move[i];
            g.Motion = Moved(i, start[i].Motion, move[i], turn[i], time);
            if (g.Pinned)
                continue;
            var weight = gravity * g.Mass;
            outsideMomentum += weight * time;
            outsideAngular += Vector3D.Cross(from[i] + shift * 0.5, weight) * time;
        }
        foreach (var s in supports)
        {
            var slip = groups[s.A].VelocityAt(s.Point) - groups[s.B].VelocityAt(s.Point);
            Count(s.A, s.B, s.Push, Math.Sqrt(s.SlideU * s.SlideU + s.SlideV * s.SlideV), s.Push * (slip - s.Normal * Vector3D.Dot(slip, s.Normal)).Length);
        }
        foreach (var s in supports)
            Account(s.A, s.B, s.Impulse, (from[s.A] + groups[s.A].Motion.Position) * 0.5 + s.ArmA, (from[s.B] + groups[s.B].Motion.Position) * 0.5 + s.ArmB);
        foreach (var d in drives)
        {
            Vector3D At(int g) => g < groups.Length ? d.Lever.At + (groups[g].Motion.Position - from[g]) * 0.5 : d.Lever.At;
            Account(d.Lever.First, d.Lever.Second, d.Lever.Force * d.Push, At(d.Lever.First), At(d.Lever.Second), d.Lever.Torque * d.Push);
        }
        // 位置を決めた関節の力積のうち、前半だけを残す。後半は、動いた後の配置で決め直す。
        for (var i = 0; i < islands.Length; i++)
        {
            PushAll(links![i], bonds[i], -0.5);
            Account(links[i], bonds[i], 0.5);
        }
        (links, responding) = (null, null);
        FollowJoints();
        var (oldForce, oldMoment) = (force.ToArray(), moment.ToArray());
        var oldAir = air.ToArray();
        LeaveRemote(time / 2);
        FindForces(time);
        LeaveRemote(time / 2);
        for (var i = 0; i < groups.Length; i++)
            Push(groups[i], (force[i] - oldForce[i]) * (time / 2), (moment[i] - oldMoment[i]) * (time / 2));
        AccountAir(oldAir, start, time);
        var later = CloseSpeeds();
        for (var i = 0; i < islands.Length; i++)
            Weigh(i, bonds[i], later[i], time);
        AccountPinned(pinned);
    }

    /// <summary>ステップの前後の平均の速度で動かした後の、位置と向き。move と turn は、食い込みを戻す分。</summary>
    private Motion Moved(int group, Motion start, Vector3D move, Vector3D turn, double time)
    {
        var g = groups[group];
        var shift = (g.Motion.Momentum + start.Momentum) * (0.5 * g.Lightness * time) + move;
        return g.Motion with { Position = g.Motion.Position + shift, Orientation = Rotate(g, (g.Motion.Spin + start.Spin) * 0.5, turn, time) };
    }

    /// <summary>固定した物から受けた力積の積み上げ。<see cref="ScreenBatch.Tally"/> と同じで、「一体」グループは初めの物だけが持つ。</summary>
    public (double Normal, double Friction, double Slip) Tally(int body)
    {
        var group = parts[body].Group;
        return Array.FindIndex(parts, p => p.Group == group) == body ? tallies[group] : default;
    }

    /// <summary>触れ合いの片方だけが動く物なら、その力積を動く方に積む。</summary>
    private void Count(int a, int b, double normal, double friction, double slip)
    {
        if (groups[a].Moves == groups[b].Moves)
            return;
        ref var tally = ref tallies[groups[a].Moves ? a : b];
        tally = (tally.Normal + normal, tally.Friction + friction, tally.Slip + slip);
    }

    /// <summary>触れ合いの力積のうち、動かない物体や支点を通して外へ出入りする分を数える。両方が自由に動く組では、外との出入りは無い。</summary>
    /// <param name="turn">力積のほかに、b が受ける角力積。a は逆向きに受ける。</param>
    private void Account(int a, int b, Vector3D impulse, Vector3D atA, Vector3D atB, Vector3D turn = default)
    {
        var (freeA, freeB) = (a < groups.Length && groups[a].Lightness > 0, b < groups.Length && groups[b].Lightness > 0);
        if (freeA == freeB)
            return;
        outsideMomentum += freeA ? -impulse : impulse;
        outsideAngular += freeA ? -Vector3D.Cross(atA, impulse) - turn : Vector3D.Cross(atB, impulse) + turn;
    }

    /// <summary>動かない物体と支点のある物体が離れた所から受けた力は、外が支える。</summary>
    private void LeaveRemote(double time)
    {
        outsideMomentum -= borne.Force * time;
        outsideAngular -= borne.Moment * time;
        for (var i = 0; i < groups.Length; i++)
        {
            if (groups[i].Lightness > 0)
                continue;
            outsideMomentum -= remoteForce[i] * time;
            outsideAngular -= (remoteMoment[i] + Vector3D.Cross(groups[i].Place(groups[i].MassCenter), remoteForce[i])) * time;
        }
    }

    /// <summary>支点のある物体の運動量の変化は、支点の力が決める。</summary>
    private (int Index, Vector3D Momentum, Vector3D Angular)[] PinnedTotals() =>
        [.. groups.Select((g, i) => (g, i)).Where(p => p.g.Pinned).Select(p => p.g.Total() is var (m, l) ? (p.i, m, l) : default)];

    private void AccountPinned((int Index, Vector3D Momentum, Vector3D Angular)[] before)
    {
        foreach (var (i, momentum, angular) in before)
        {
            var (m, l) = groups[i].Total();
            outsideMomentum += m - momentum;
            outsideAngular += l - angular;
        }
    }

    private static void Push(Group g, Vector3D impulse, Vector3D turn)
    {
        if (g.Moves)
            g.Motion = g.Motion with { Momentum = g.Motion.Momentum + impulse, Spin = g.Motion.Spin + turn };
    }

    private static void PushAt(Group g, Vector3D arm, Vector3D impulse) => Push(g, impulse, Vector3D.Cross(arm, impulse));

    /// <summary>角運動量 spin のまま回した向き。4次の Runge–Kutta 法で解く。extra は食い込みを戻す回転。</summary>
    private static QuaternionD Rotate(Group g, Vector3D spin, Vector3D extra, double time)
    {
        var start = g.Motion.Orientation;
        QuaternionD Rate(QuaternionD q)
        {
            var w = g.Turn(q, spin);
            return new QuaternionD(w.X, w.Y, w.Z, 0) * q;
        }
        // dq/dt = ω q / 2
        QuaternionD Add(QuaternionD k, double s) => Along(start, k, s / 2).Normalized();
        var a = Rate(start);
        var b = Rate(Add(a, time / 2));
        var c = Rate(Add(b, time / 2));
        var d = Rate(Add(c, time));
        var end = Add(Along(Along(Along(a, b, 2), c, 2), d, 1), time / 6);
        return extra == Vector3D.Zero ? end : Along(end, new QuaternionD(extra.X, extra.Y, extra.Z, 0) * end, 0.5).Normalized();
    }

    private static QuaternionD Along(QuaternionD a, QuaternionD b, double s) => new(a.X + b.X * s, a.Y + b.Y * s, a.Z + b.Z * s, a.W + b.W * s);

    private List<Support> MakeSupports(Linkage[] damped, List<(Manifold, Touch)> held, double time, (Motion Motion, Vector3D Velocity, Vector3D Angular)[] start)
    {
        var made = new List<Support>(held.Count);
        if (held.Count == 0)
            return made;
        var now = Now(damped);
        foreach (var (m, t) in held)
        {
            var (a, b) = (parts[m.First].Group, parts[m.Second].Group);
            var (ga, gb) = (groups[a], groups[b]);
            var (ra, rb) = (t.Point - ga.Motion.Position, t.Point - gb.Motion.Position);
            var u = Vector3D.Cross(t.Normal, Math.Abs(t.Normal.X) < 0.7 ? Vector3D.UnitX : Vector3D.UnitY).Normalized();
            var v = Vector3D.Cross(t.Normal, u);
            var closing = Vector3D.Dot(start[a].Velocity + Vector3D.Cross(start[a].Angular, ra) - start[b].Velocity - Vector3D.Cross(start[b].Angular, rb), t.Normal);
            // 触れた所が横にずれていなければ、静止摩擦で止めておける。
            var relative = start[a].Velocity + Vector3D.Cross(start[a].Angular, ra) - start[b].Velocity - Vector3D.Cross(start[b].Angular, rb);
            var resting = (relative - t.Normal * closing).Length <= Math.Max(1e-9, 0.004 * Math.Sqrt(Scale(m) * gravity.Length));
            var give = now.Give(a, ra, b, rb);
            double Soft(Vector3D d, Vector3D e) => Vector3D.Dot(d, give * e);
            // 関節とモーターに止められて動けない向きには、力積を加えない。
            var least = 1e-6 * (ga.Lightness + gb.Lightness);
            double Mass(double soft) => soft > least ? 1 / soft : 0;
            var (uu, vv, uv) = (Soft(u, u), Soft(v, v), Soft(u, v));
            var shares = (ga.Hold == GroupHold.Still || gb.Hold == GroupHold.Still) && joints.Any(j => Exists(j) && (j.A == a || j.B == a || j.A == b || j.B == b));
            // 計算の誤差で生じた隙間を本物とみなすと、4輪の車などで、重さが一部の点だけにかかってしまう。
            var slack = shares ? 0.1 * touch * Scale(m) : 0;
            var s = new Support
            {
                First = m.First, Second = m.Second, A = a, B = b, Point = t.Point, ArmA = ra, ArmB = rb, Normal = t.Normal, U = u, V = v, Scale = Scale(m),
                Bound = Math.Max(0, 2 * Math.Max(0, t.Gap - slack) / time - closing), Overlap = Math.Max(0, -t.Gap - 0.1 * touch * Scale(m)), Shares = shares,
                Hardness = 1 / (1 / parts[m.First].Modulus + 1 / parts[m.Second].Modulus),
                Friction = resting ? parts[m.First].Rule.StaticWith(parts[m.Second].Rule) : parts[m.First].Rule.FrictionWith(parts[m.Second].Rule),
                NormalMass = Mass(Soft(t.Normal, t.Normal)), SlideMass = Mass((uu + vv) / 2 + Math.Sqrt((uu - vv) * (uu - vv) / 4 + uv * uv)),
            };
            // 前のステップの力積から始めると、積み重なった物体でもすぐに収束する。
            var near = supports.Where(o => o.First == s.First && o.Second == s.Second && (o.Point - s.Point).Length < 0.05 * s.Scale).MinBy(o => (o.Point - s.Point).Length);
            if (near is not null)
            {
                // 支える力積は、ステップの長さに比例する。
                s.Push = near.Push * time / supportTime;
                var slide = (near.U * near.SlideU + near.V * near.SlideV) * (time / supportTime);
                (s.SlideU, s.SlideV) = (Vector3D.Dot(slide, u), Vector3D.Dot(slide, v));
            }
            made.Add(s);
        }
        return made;
    }

    /// <summary>
    /// 支える力積と摩擦を、1点ずつ順に直しながら、すべての点で条件を満たすまで繰り返す（射影ガウス・ザイデル法）。
    /// 法線の向き: 力積は 0 以上で、離れる点では 0。接線の向き: 力積は 摩擦係数 × 法線の力積 以下で、滑る点では滑りと逆を向く。
    /// </summary>
    /// <param name="own">関節の条件と抵抗。</param>
    /// <param name="targets">own の組ごとの、それぞれの成分が取るべき値。</param>
    /// <param name="first">ステップの初めなら、支える力の配分から決める。</param>
    private void Hold(Linkage[] own, List<Support> held, List<Drive> drives, double[][] targets, bool first)
    {
        if (held.Count == 0 && drives.Count == 0)
            return;
        // 触れている点とモーターの所の速度だけを追えば、力積は決まる。
        var now = Now(own, held.SelectMany(s => new[] { s.A, s.B }).Concat(drives.SelectMany(d => new[] { d.Lever.First, d.Lever.Second })).ToHashSet());
        for (var i = 0; i < own.Length; i++)
            now.Aim(own[i], targets[i]);
        void Add(Support s, Vector3D impulse) => now.Kick(s.A, s.ArmA, s.B, s.ArmB, impulse);
        foreach (var s in held)
            Add(s, s.Impulse);
        foreach (var d in drives)
            now.Kick(d.Lever, d.Push);
        // 車の4つの車輪のように支える点が多いと、硬い物では力の配分が1つに決まらない。わずかに柔らかい時の配分を先に求め、
        // それに最も近い、食い込まない解へ直す。本物の物体が、硬さ → ∞ の極限で落ち着く配分に近い。
        if (first && held.Any(s => s.Shares))
            Sweep(now, held, drives, maxSweeps, true);
        Sweep(now, held, drives, held.Count == 0 ? maxDrivenSweeps : first ? maxSweeps : maxSweeps / 4, false);
        Settle(own, now, held, drives);
        foreach (var s in held)
        {
            PushAt(groups[s.A], s.ArmA, -s.Impulse);
            PushAt(groups[s.B], s.ArmB, s.Impulse);
        }
        foreach (var d in drives)
            Push(d.Lever, d.Push);
    }

    /// <summary>触れた点とモーターなどの力積を、順に直しながら、変わらなくなるまで繰り返す。</summary>
    /// <param name="soft">配分を決める点を、力積の大きさに比例してわずかに沈ませるか。</param>
    private static void Sweep(Speeds now, List<Support> held, List<Drive> drives, int most, bool soft)
    {
        void Add(Support s, Vector3D impulse) => now.Kick(s.A, s.ArmA, s.B, s.ArmB, impulse);
        for (var sweep = 0; sweep < most; sweep++)
        {
            var (change, size) = (0.0, 0.0);
            for (var k = 0; k < held.Count; k++)
            {
                // 行きと帰りで順番を逆にすると、積み重なった物体の下から上、上から下の両方へ力が早く伝わる。
                var s = held[sweep % 2 == 0 ? k : held.Count - 1 - k];
                Vector3D Slip() => now.Slip(s.A, s.ArmA, s.B, s.ArmB);
                var keep = soft && s.Shares ? 1 / (1 + yielding) : 1;
                var push = Math.Max(0, s.Push - (Vector3D.Dot(Slip(), s.Normal) + s.Bound) * s.NormalMass) * keep;
                change = Math.Max(change, Math.Abs(push - s.Push));
                size = Math.Max(size, push);
                Add(s, s.Normal * (push - s.Push));
                s.Push = push;
                if (s.Friction == 0)
                    continue;
                var slip = Slip();
                var (u, v) = ((s.SlideU - Vector3D.Dot(slip, s.U) * s.SlideMass) * keep, (s.SlideV - Vector3D.Dot(slip, s.V) * s.SlideMass) * keep);
                var (length, limit) = (Math.Sqrt(u * u + v * v), s.Friction * push);
                if (length > limit)
                    (u, v) = (u * limit / length, v * limit / length);
                change = Math.Max(change, Math.Max(Math.Abs(u - s.SlideU), Math.Abs(v - s.SlideV)));
                Add(s, s.U * (u - s.SlideU) + s.V * (v - s.SlideV));
                (s.SlideU, s.SlideV) = (u, v);
            }
            // 角力積と力積は単位が違うので、収束は別に調べる。
            var settled = change <= 1e-6 * size;
            foreach (var d in drives)
            {
                var push = d.Next(now.Rate(d.Lever));
                settled &= Math.Abs(push - d.Push) <= 1e-9 * Math.Max(Math.Abs(push), d.Scale);
                now.Kick(d.Lever, push - d.Push);
                d.Push = push;
            }
            if (settled)
                break;
        }
    }

    /// <summary>丸めや曲面の近似で生じたわずかな食い込みを、速度を変えずに戻す移動と回転。</summary>
    private (Vector3D[] Move, Vector3D[] Turn) Separate(List<Support> held)
    {
        var (move, turn) = (new Vector3D[groups.Length + 1], new Vector3D[groups.Length + 1]);
        if (!held.Any(s => s.Overlap > 0))
            return (move, turn);
        var shift = new Speeds(Places(), Chains(Links()), move, turn);
        foreach (var s in held)
            (s.Lift, s.LiftMass) = (0, Vector3D.Dot(s.Normal, shift.Give(s.A, s.ArmA, s.B, s.ArmB) * s.Normal) is var soft && soft > 1e-6 * (groups[s.A].Lightness + groups[s.B].Lightness) ? 1 / soft : 0);
        for (var sweep = 0; sweep < 20; sweep++)
            foreach (var s in held)
            {
                var apart = Vector3D.Dot(shift.Slip(s.A, s.ArmA, s.B, s.ArmB), s.Normal);
                var lift = Math.Max(0, s.Lift + (0.2 * s.Overlap - apart) * s.LiftMass);
                var push = s.Normal * (lift - s.Lift);
                s.Lift = lift;
                shift.Kick(s.A, s.ArmA, s.B, s.ArmB, push);
            }
        return (move, turn);
    }

    /// <summary>
    /// 触れた点のばねが縮んで戻るまでを解く。ばねが硬い極限では、その間に物体は動かないので、時間の単位は結果に影響しない。
    /// 戻る時の力を e² 倍に弱めると、蓄えた弾性エネルギーのうち e² だけが運動に戻る（e は反発係数）。
    /// </summary>
    private void Bounce(List<(Manifold, double)> found)
    {
        var springs = new List<(int First, int Second, int A, int B, Vector3D ArmA, Vector3D ArmB, Vector3D Point, Vector3D Normal, double Stiffness, double Return, double Friction, double Quiet)>();
        foreach (var (m, rest) in found)
        {
            var near = touch * Scale(m);
            if (m.Gap > near)
                continue;
            var (pa, pb) = (parts[m.First], parts[m.Second]);
            var (ga, gb) = (groups[pa.Group], groups[pb.Group]);
            // 蓄えるエネルギーは柔らかい方ほど多いので、その割合で e² を平均する。
            var share = pb.Modulus / (pa.Modulus + pb.Modulus);
            var back = share * pa.Rule.Restitution * pa.Rule.Restitution + (1 - share) * pb.Rule.Restitution * pb.Rule.Restitution;
            var stiffness = pa.Modulus * pb.Modulus / (pa.Modulus + pb.Modulus);
            double Closing(Touch t) => -Vector3D.Dot(gb.VelocityAt(t.Point) - ga.VelocityAt(t.Point), t.Normal);
            var made = RigidContacts.Springs(m, Scale(m), near).ToList();
            // 面のばねがどれも近づかないのに角だけが近づく時は、角を点の衝突にする（BatchStep の Missed と同じ）。
            if (m.Flat && made.All(t => Closing(t) <= rest)
                && m.Points.Where(p => p.Gap <= near && Closing(p) > rest).ToList() is { Count: > 0 } met)
                made = [.. met.Select(p => p with { Weight = 0.1 * Scale(m) / met.Count })];
            foreach (var t in made)
            {
                var closing = Closing(t);
                (impacts[m.First], impacts[m.Second]) = (Math.Max(impacts[m.First], closing), Math.Max(impacts[m.Second], closing));
                springs.Add((m.First, m.Second, pa.Group, pb.Group, t.Point - ga.Motion.Position, t.Point - gb.Motion.Position, t.Point, t.Normal, stiffness * t.Weight, back, pa.Rule.FrictionWith(pb.Rule), rest));
            }
        }
        var energy = Kinetic();
        var pinned = PinnedTotals();
        var now = Now(Links(), springs.SelectMany(s => new[] { s.A, s.B }).ToHashSet());
        var gives = springs.Select(s => now.Give(s.A, s.ArmA, s.B, s.ArmB)).ToArray();
        // 最も速い振動の、角振動数の2乗の上限。
        var dt = 0.02 / Math.Sqrt(springs.Zip(gives).Sum(s => s.First.Stiffness * Vector3D.Dot(s.First.Normal, s.Second * s.First.Normal)));
        var depth = new double[springs.Count];
        var loading = new bool[springs.Count];
        var total = new Vector3D[springs.Count];
        void Kick(int i, Vector3D impulse)
        {
            now.Kick(springs[i].A, springs[i].ArmA, springs[i].B, springs[i].ArmB, impulse);
            total[i] += impulse;
        }
        Vector3D Slip(int i) => now.Slip(springs[i].A, springs[i].ArmA, springs[i].B, springs[i].ArmB);
        // 今の刻み。効いているばねが柔らかい間は、その速さに合わせて大きくする。
        double[] rates = [.. springs.Zip(gives).Select(s => s.First.Stiffness * Vector3D.Dot(s.First.Normal, s.Second * s.First.Normal))];
        var h = dt;
        for (var k = 0; ; k++)
        {
            if (k == 100_000)
            {
                cut++;
                break;
            }
            var (busy, active) = (false, 0.0);
            for (var i = 0; i < springs.Count; i++)
            {
                var closing = -Vector3D.Dot(Slip(i), springs[i].Normal);
                (depth[i], loading[i]) = (depth[i] + closing * h, closing > 0);
                // 戻る時の力は e² 倍なので、同じ精度を保てる刻みは、その平方根だけ大きい。
                if (depth[i] > 0 || closing > 0)
                    active += rates[i] * (closing > 0 ? 1 : springs[i].Return);
                busy |= depth[i] > 0 || closing > 0.25 * springs[i].Quiet;
            }
            if (!busy)
                break;
            for (var i = 0; i < springs.Count; i++)
            {
                if (depth[i] <= 0)
                {
                    // 離れた所からもう一度縮む時は、触れた所から数え直す。
                    if (!loading[i])
                        depth[i] = 0;
                    continue;
                }
                var s = springs[i];
                var push = s.Stiffness * depth[i] * h * (loading[i] ? 1 : s.Return);
                if (push == 0)
                {
                    depth[i] = 0;
                    continue;
                }
                Kick(i, s.Normal * push);
                if (s.Friction == 0)
                    continue;
                var slip = Slip(i);
                slip -= s.Normal * Vector3D.Dot(slip, s.Normal);
                if (slip.Length is not (> 0 and var speed))
                    continue;
                var way = slip * (1 / speed);
                Kick(i, way * -Math.Min(s.Friction * push, speed / Vector3D.Dot(way, gives[i] * way)));
            }
            h = active > 0 ? Math.Clamp(0.02 / Math.Sqrt(active), dt, 20 * dt) : dt;
        }
        for (var i = 0; i < springs.Count; i++)
        {
            var (s, impulse) = (springs[i], total[i]);
            PushAt(groups[s.A], s.ArmA, -impulse);
            PushAt(groups[s.B], s.ArmB, impulse);
            Account(s.A, s.B, impulse, s.Point, s.Point);
            var normal = Vector3D.Dot(impulse, s.Normal);
            var slip = groups[s.A].VelocityAt(s.Point) - groups[s.B].VelocityAt(s.Point);
            Count(s.A, s.B, Math.Abs(normal), (impulse - s.Normal * normal).Length, Math.Abs(normal) * (slip - s.Normal * Vector3D.Dot(slip, s.Normal)).Length);
        }
        CloseSpeeds();
        AccountPinned(pinned);
        var left = energy - Kinetic();
        Heat += left;
        // 点ごとの分け方は分からないので、受けた力積の大きさで分ける。
        var whole = total.Sum(t => t.Length);
        if (KeepsHeat && whole > 0)
            warmed.AddRange(springs.Select((s, i) => (s.First, s.Second, s.Point, left * total[i].Length / whole)));
    }

    private double Kinetic() => groups.Sum(g => g.Moves ? (Vector3D.Dot(g.Motion.Momentum, g.Velocity) + Vector3D.Dot(g.Motion.Spin, g.Angular)) / 2 : 0);
}
