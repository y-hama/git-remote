using UniPhys.Core;

namespace UniPhys.Physics.Validation;

/// <summary>ゴム球どうしの衝突の結果。</summary>
/// <param name="ContactTime">触れていた時間 [s]。</param>
/// <param name="Restitution">離れる速さ ÷ 近づく速さ。</param>
/// <param name="Before">衝突前の、物体ごとの保存量。</param>
/// <param name="After">衝突後の、物体ごとの保存量。</param>
public sealed record CollisionResult(double ContactTime, double Restitution, ConservedTotals[] Before, ConservedTotals[] After);

/// <summary>M1 の合格基準（docs/plan/M1.md）の測り方。どのソルバでも同じ手順で測る。</summary>
public static class Scenarios
{
    /// <summary>C-4〜C-8 のゴム。</summary>
    public static readonly ElasticMaterial Rubber = new(1000, 1e6, 0.3);
    /// <summary>C-9〜C-11 の鋼。</summary>
    public static readonly ElasticMaterial Steel = new(7850, 2.06e11, 0.3);
    private const double BallRadius = 0.05, BallApproach = 0.3, SteelRadius = 0.01;

    /// <summary>C-1: 両面が自由な板の厚さ方向の振動から求めた弾性波の速さ。理論値を1とする。</summary>
    /// <param name="cells">厚さあたりの格子の数。</param>
    public static double WaveSpeed(ContinuumSolverFactory create, bool shear, int cells)
    {
        const double thickness = 0.1;
        const int margin = 4;
        var h = thickness / cells;
        var expected = shear ? Rubber.ShearSpeed : Rubber.LongitudinalSpeed;
        double Mode(double z) => Math.Cos(Math.PI * (z / thickness - (double)margin / cells));
        Vector3D Velocity(Vector3D p) => (shear ? Vector3D.UnitX : Vector3D.UnitZ) * (1e-3 * expected * Mode(p.Z));
        var body = new ContinuumBody(Rubber, _ => true, new(0, 0, margin * h), new(3 * h, 3 * h, (margin + cells) * h), Velocity);
        using var solver = create(new(3, 3, cells + 2 * margin, h, Edge.Periodic, Edge.Periodic), [body]);
        return 2 * thickness / Period(solver, s => (shear ? s.Velocity.X : s.Velocity.Z) * Mode(s.Position.Z), 1) / expected;
    }

    /// <summary>
    /// C-1、C-2: 端の無い弾性体の中の定常波。速さの理論値に対する比と、1周期後の速度の誤差（振幅を1とする）を返す。
    /// </summary>
    /// <param name="cells">1波長あたりの、X 方向の格子の数。</param>
    /// <param name="oblique">true なら XZ 平面の斜め 45° に進める。</param>
    public static (double Speed, double Error) PeriodicWave(ContinuumSolverFactory create, bool shear, int cells, bool oblique)
    {
        const double size = 0.1;
        var h = size / cells;
        var expected = shear ? Rubber.ShearSpeed : Rubber.LongitudinalSpeed;
        var direction = oblique ? new Vector3D(1, 0, 1).Normalized() : Vector3D.UnitX;
        var motion = shear ? Vector3D.Cross(Vector3D.UnitY, direction) : direction;
        var wavelength = oblique ? size / Math.Sqrt(2) : size;
        double Mode(Vector3D p) => Math.Cos(2 * Math.PI * Vector3D.Dot(p, direction) / wavelength);
        var amplitude = 1e-4 * expected;
        var body = new ContinuumBody(Rubber, _ => true, Vector3D.Zero, new(size, 3 * h, size), p => motion * (amplitude * Mode(p)));
        using var solver = create(new(cells, 3, oblique ? cells : 3, h, Edge.Periodic, Edge.Periodic, Edge.Periodic), [body]);
        var speed = wavelength / Period(solver, s => Vector3D.Dot(s.Velocity, motion) * Mode(s.Position), 1) / expected;

        using var again = create(new(cells, 3, oblique ? cells : 3, h, Edge.Periodic, Edge.Periodic, Edge.Periodic), [body]);
        again.Step((int)Math.Round(wavelength / expected / again.TimeStep));
        var phase = Math.Cos(2 * Math.PI * expected * again.Time / wavelength);
        var error = again.Samples().Average(s => { var e = s.Velocity * (1 / amplitude) - motion * (Mode(s.Position) * phase); return Vector3D.Dot(e, e); });
        return (speed, Math.Sqrt(error));
    }

    /// <summary>
    /// 面に沿って無限に広がる2枚のゴム板の正面衝突。理論では、縦波が板を往復する時間だけ触れ、速度を交換して離れる。
    /// </summary>
    /// <param name="cells">板の厚さあたりの格子の数。</param>
    /// <returns>触れている時間は、理論値を1とする。</returns>
    public static CollisionResult SlabCollision(ContinuumSolverFactory create, int cells)
    {
        const double thickness = 0.1;
        var h = thickness / cells;
        var speed = 0.02 * Rubber.LongitudinalSpeed;
        // 表面が格子の途中にある場合を試すため、すき間は格子の半分とする。
        double first = 5 * h, second = first + thickness + h / 2;
        ContinuumBody Slab(double z, double v) => new(Rubber, _ => true, new(0, 0, z), new(3 * h, 3 * h, z + thickness), _ => new(0, 0, v));
        using var solver = create(new(3, 3, 2 * cells + 12, h, Edge.Periodic, Edge.Periodic), [Slab(first, speed / 2), Slab(second, -speed / 2)]);
        var theory = 2 * thickness / Rubber.LongitudinalSpeed;
        var before = solver.Totals();
        // 運動量は、触れている間一定の割合で移る。中ほどの傾きから時間を求める。
        var (early, late) = (0.0, 0.0);
        double Share(double v) => v / before[0].Momentum.Z;
        while (solver.Time < h / 2 / speed + 1.6 * theory)
        {
            solver.Step();
            var share = Share(solver.Totals()[0].Momentum.Z);
            if (early == 0 && share < 0.5) early = solver.Time;
            if (late == 0 && share < -0.5) late = solver.Time;
        }
        var after = solver.Totals();
        double Speed(ConservedTotals[] t) => t[1].Momentum.Z / t[1].Mass - t[0].Momentum.Z / t[0].Mass;
        return new((late - early) * 2 / theory, -Speed(after) / Speed(before), before, after);
    }

    /// <summary>
    /// C-3: 真空中を直径の5倍だけ斜めにまっすぐ飛んだ球の、体積の変化と、最も長い軸と短い軸の比の変化。
    /// </summary>
    /// <param name="cells">半径あたりの格子の数。</param>
    public static (double Volume, double AxisRatio) FreeFlight(ContinuumSolverFactory create, int cells)
    {
        var h = BallRadius / cells;
        var n = 2 * cells + 12;
        var size = n * h;
        var center = Vector3D.One * (size / 2);
        var velocity = new Vector3D(1, 0.6, 0.3).Normalized() * (0.4 * Rubber.LongitudinalSpeed);
        var body = new ContinuumBody(Rubber, p => (p - center).Length < BallRadius, center - Vector3D.One * BallRadius, center + Vector3D.One * BallRadius, _ => velocity);
        using var solver = create(new(n, n, n, h, Edge.Periodic, Edge.Periodic, Edge.Periodic), [body]);

        // 端がつながった領域を飛ばし、球とともに動く位置で形を測る。
        (double Volume, double Ratio) Shape()
        {
            var middle = center + velocity * solver.Time;
            double Wrap(double d) => d - size * Math.Round(d / size);
            var samples = solver.Samples().Select(s => (s.Volume, D: s.Position - middle)).Select(s => (s.Volume, D: new Vector3D(Wrap(s.D.X), Wrap(s.D.Y), Wrap(s.D.Z)))).ToList();
            var volume = samples.Sum(s => s.Volume);
            double Mean(Func<Vector3D, double> f) => samples.Sum(s => s.Volume * f(s.D)) / volume;
            var c = new Vector3D(Mean(d => d.X), Mean(d => d.Y), Mean(d => d.Z));
            double Moment(Func<Vector3D, double> a, Func<Vector3D, double> b) => Mean(d => a(d - c) * b(d - c));
            var (low, high) = Theory.ExtremeEigenvalues(Moment(d => d.X, d => d.X), Moment(d => d.Y, d => d.Y), Moment(d => d.Z, d => d.Z),
                Moment(d => d.X, d => d.Y), Moment(d => d.Y, d => d.Z), Moment(d => d.X, d => d.Z));
            return (volume, Math.Sqrt(high / low));
        }
        var before = Shape();
        solver.Step((int)Math.Round(10 * BallRadius / velocity.Length / solver.TimeStep));
        var after = Shape();
        return (after.Volume / before.Volume - 1, after.Ratio / before.Ratio - 1);
    }

    /// <summary>C-4: 両端が自由な、長さが厚さの10倍の梁の最も低い固有振動数。理論値を1とする。</summary>
    /// <param name="cells">厚さあたりの格子の数。</param>
    public static double BeamFrequency(ContinuumSolverFactory create, int cells)
    {
        const double thickness = 0.1, length = 10 * thickness;
        const int margin = 6;
        var h = thickness / cells;
        var center = margin * h + length / 2;
        const double k = Theory.FreeBeamWaveNumber / length;
        double Mode(double x) => Math.Cos(k * (x - center)) / Math.Cos(k * length / 2) + Math.Cosh(k * (x - center)) / Math.Cosh(k * length / 2);
        var body = new ContinuumBody(Rubber, _ => true, new(margin * h, 0, margin * h), new(margin * h + length, 3 * h, margin * h + thickness),
            p => new(0, 0, 2e-4 * Rubber.LongitudinalSpeed * Mode(p.X)));
        using var solver = create(new(10 * cells + 2 * margin, 3, cells + 2 * margin, h, Edge.Open, Edge.Periodic), [body]);
        return 2 * Math.PI / Period(solver, s => s.Velocity.Z * Mode(s.Position.X), 4) / Theory.FreeBeamFrequency(Rubber, length, thickness);
    }

    /// <summary>
    /// C-5〜C-8: ゴム球どうしの正面衝突。X と Y の対称面を使い、1/4 だけを解く。
    /// </summary>
    /// <remarks>
    /// 触れている時間は、運動量の受け渡しが 10% から 90% まで進む時間から、ヘルツの理論の割合で換算する。
    /// 触れ始めと離れ際は、触れる面が1格子より小さく、その瞬間を直接測ると解像度の差ばかりを見ることになるため。
    /// </remarks>
    /// <param name="cells">半径あたりの格子の数。</param>
    public static CollisionResult Collision(ContinuumSolverFactory create, int cells, ElasticMaterial? material = null)
    {
        var rubber = material ?? Rubber;
        var h = BallRadius / cells;
        const int margin = 8;
        double first = margin * h + BallRadius, second = first + 2 * BallRadius + h;
        ContinuumBody Ball(double center, double speed) => new(rubber,
            p => p.X * p.X + p.Y * p.Y + (p.Z - center) * (p.Z - center) < BallRadius * BallRadius,
            new(0, 0, center - BallRadius), new(BallRadius, BallRadius, center + BallRadius), _ => new(0, 0, speed));
        var side = cells + cells / 4 + 4;
        using var solver = create(new(side, side, 4 * cells + 2 * margin + 1, h, Edge.Mirror, Edge.Mirror),
            [Ball(first, BallApproach / 2), Ball(second, -BallApproach / 2)]);

        var before = solver.Totals();
        var history = new List<(double Time, double Momentum)> { (0, before[0].Momentum.Z) };
        var end = h / BallApproach + 1.6 * Theory.HertzContactTime(rubber, BallRadius, BallApproach);
        while (solver.Time < end)
        {
            solver.Step(10);
            history.Add((solver.Time, solver.Totals()[0].Momentum.Z));
        }
        var after = solver.Totals();
        double When(double share)
        {
            var target = history[0].Momentum + (history[^1].Momentum - history[0].Momentum) * share;
            var i = history.FindIndex(p => p.Momentum <= target);
            var (a, b) = (history[i - 1], history[i]);
            return a.Time + (b.Time - a.Time) * (target - a.Momentum) / (b.Momentum - a.Momentum);
        }
        double Speed(ConservedTotals[] t) => t[1].Momentum.Z / t[1].Mass - t[0].Momentum.Z / t[0].Mass;
        return new((When(0.9) - When(0.1)) / Theory.HertzMiddleShare, -Speed(after) / Speed(before), before, after);
    }

    /// <summary>
    /// C-8: 中心を半径の分だけ外したゴム球どうしの衝突で、角運動量の変化を測る。Y の対称面を使い、半分だけを解く。
    /// </summary>
    /// <param name="cells">半径あたりの格子の数。</param>
    /// <returns>全体の重心のまわりの Y 軸方向の角運動量の変化と、物体1が受けた回転。どちらも、衝突前に片方の物体が持つ角運動量を1とする。</returns>
    public static (double Change, double Spin) OffCenterCollision(ContinuumSolverFactory create, int cells)
    {
        var h = BallRadius / cells;
        const int margin = 5;
        var along = Math.Sqrt(Math.Pow(2 * BallRadius + h, 2) - BallRadius * BallRadius);
        var first = new Vector3D(margin * h + BallRadius, 0, margin * h + BallRadius);
        var second = first + new Vector3D(BallRadius, 0, along);
        ContinuumBody Ball(Vector3D center, double speed) => new(Rubber, p => (p - center).Length < BallRadius,
            center - new Vector3D(BallRadius, 0, BallRadius), center + Vector3D.One * BallRadius, _ => new(0, 0, speed));
        using var solver = create(new(3 * cells + 2 * margin, cells + margin, (int)Math.Ceiling((along + 2 * BallRadius) / h) + 2 * margin, h, Edge.Open, Edge.Mirror),
            [Ball(first, BallApproach / 2), Ball(second, -BallApproach / 2)]);
        var before = solver.Totals();
        var normal = along / (2 * BallRadius + h) * BallApproach;
        solver.Step((int)((h / normal + 1.6 * Theory.HertzContactTime(Rubber, BallRadius, normal)) / solver.TimeStep));
        var after = solver.Totals();
        // 物体1の重心は、真空中では速度の履歴でしか分からないため、試料の位置から求める。
        var own = solver.Samples().Where(s => s.Body == 0).ToList();
        var center = own.Aggregate(Vector3D.Zero, (sum, s) => sum + s.Position * s.Mass) * (1 / own.Sum(s => s.Mass));
        // 運動量の和は 0 なので、角運動量の和は原点の取り方によらない。2つの球の条件は同じなので、片方の値は和の半分になる。
        var total = before[0].AngularMomentum.Y + before[1].AngularMomentum.Y;
        return ((after[0].AngularMomentum.Y + after[1].AngularMomentum.Y - total) / (total / 2),
            (after[0].AngularMomentum.Y - Vector3D.Cross(center, after[0].Momentum).Y) / (total / 2));
    }

    /// <summary>上の面が高さ top にある、動かない床。</summary>
    private sealed class Floor(double top, double friction) : IObstacles
    {
        private const double thickness = 0.5;
        public IReadOnlyList<ObstacleForm> Forms { get; } = [new(SolidKind.Box, new(5, 5, thickness), 8, new(friction))];
        public ObstacleState State(int index) => new(new(new(0, 0, top - thickness), QuaternionD.Identity), Vector3D.Zero, Vector3D.Zero);
        public void Push(int index, Vector3D impulse, Vector3D at, Vector3D turn) => Received += impulse;
        public void Advance(double time) { }
        public Vector3D Received { get; private set; }
    }

    /// <summary>
    /// G-8: 剛体の平面に当たって跳ね返るゴム球。X と Y の対称面を使い、1/4 だけを解く。触れている時間の測り方は C-5 と同じ。
    /// </summary>
    /// <param name="cells">半径あたりの格子の数。</param>
    /// <param name="offset">平面の高さの、格子の線からのずれ。格子の幅を1とする。</param>
    /// <returns>触れていた時間、反発係数、球が失った運動量と平面が受けた力積の差（初めの運動量を1とする）。</returns>
    public static (double ContactTime, double Restitution, double Momentum) PlaneCollision(ContactSolverFactory create, int cells, double offset, ElasticMaterial? material = null)
    {
        var rubber = material ?? Rubber;
        var h = BallRadius / cells;
        var (top, side) = ((5 + offset) * h, cells + cells / 4 + 4);
        var center = top + BallRadius + h / 2;
        var speed = BallApproach / 2;
        var floor = new Floor(top, 0);
        var ball = new ContinuumBody(rubber, p => p.X * p.X + p.Y * p.Y + (p.Z - center) * (p.Z - center) < BallRadius * BallRadius,
            new(0, 0, center - BallRadius), new(BallRadius, BallRadius, center + BallRadius), _ => new(0, 0, -speed));
        using var solver = create(new(side, side, 2 * cells + 14, h, Edge.Mirror, Edge.Mirror), [ball], Vector3D.Zero, floor);
        var history = new List<(double Time, double Momentum)> { (0, solver.Totals()[0].Momentum.Z) };
        var end = h / speed + 1.6 * Theory.HertzContactTime(rubber, BallRadius, BallApproach);
        while (solver.Time < end)
        {
            solver.Step(10);
            history.Add((solver.Time, solver.Totals()[0].Momentum.Z));
        }
        var (first, last) = (history[0].Momentum, history[^1].Momentum);
        double When(double share)
        {
            var target = first + (last - first) * share;
            var i = history.FindIndex(p => p.Momentum >= target);
            var (a, b) = (history[i - 1], history[i]);
            return a.Time + (b.Time - a.Time) * (target - a.Momentum) / (b.Momentum - a.Momentum);
        }
        return ((When(0.9) - When(0.1)) / Theory.HertzMiddleShare, -last / first, (last - first + floor.Received.Z) / Math.Abs(first));
    }

    /// <summary>剛体の平面に当たる球は、同じ球が倍の速さで近づいて正面衝突する時の、片側と同じ動きをする。</summary>
    public static double PlaneTheoryTime => CollisionTheoryTime;

    /// <summary>
    /// G-9: 動かない床に立つ柱に重力をかけ、自重で縮む量を測る。X と Y の対称面を使い、1/4 だけを解く。
    /// </summary>
    /// <remarks>
    /// 柱は釣り合いの位置のまわりで振動し続けるので、1周期の平均を釣り合いの位置とみなす。
    /// 縮みは重心の下がりで測る。棒の理論では ρgL²/(3E)。
    /// </remarks>
    /// <param name="cells">柱の幅の半分あたりの格子の数。長さは幅の4倍。</param>
    /// <returns>重心の下がりと、1周期の時間。どちらも理論値を1とする。</returns>
    public static (double Shrink, double Period) StandingColumn(ContactSolverFactory create, int cells, ElasticMaterial? material = null)
    {
        var rubber = material ?? Rubber;
        const double half = 0.025, length = 8 * half, pull = 20;
        var h = half / cells;
        var top = 4.5 * h;
        var body = new ContinuumBody(rubber, _ => true, new(0, 0, top), new(half, half, top + length), _ => Vector3D.Zero);
        using var solver = create(new(cells + 4, cells + 4, 8 * cells + 10, h, Edge.Mirror, Edge.Mirror), [body], new(0, 0, -pull), new Floor(top, 0));
        double Height() => solver.Samples().Aggregate((Sum: 0.0, Mass: 0.0), (a, s) => (a.Sum + s.Position.Z * s.Mass, a.Mass + s.Mass)) is var t ? t.Sum / t.Mass : 0;
        var start = Height();
        var period = 4 * length / Math.Sqrt(rubber.Young / rubber.Density);
        var (sum, last, lastSpeed) = (0.0, start, 0.0);
        while (true)
        {
            var before = solver.Time;
            solver.Step(10);
            var now = Height();
            var dt = solver.Time - before;
            sum += ((last + now) / 2 - start) * dt;
            var speed = solver.Totals()[0].Momentum.Z;
            last = now;
            // 上がりきった時が、1周期の終わり。
            if (solver.Time > period / 2 && lastSpeed > 0 && speed <= 0 || solver.Time > 2 * period)
                break;
            lastSpeed = speed;
        }
        return (-sum / solver.Time / (rubber.Density * pull * length * length / (3 * rubber.Young)), solver.Time / period);
    }

    public static double CollisionTheoryTime => Theory.HertzContactTime(Rubber, BallRadius, BallApproach);

    /// <summary>
    /// C-9: 3辺の長さが異なる鋼の箱が、主軸でも格子の軸でもない軸のまわりに1回転する間の、向きの誤差 [度] と変形。
    /// </summary>
    /// <remarks>試料の並びが変わらないソルバ（剛体極限、MPM）で使う。試料の初めの位置と今の位置を最もよく対応させる変形勾配から求める。</remarks>
    /// <param name="cells">最も長い辺の半分あたりの格子の数。</param>
    public static (double Angle, double Strain) FreeRotation(ContinuumSolverFactory create, int cells)
    {
        const double half = 0.05;
        var sides = new Vector3D(half, 0.5 * half, 0.3 * half);
        var h = half / cells;
        var tilt = QuaternionD.FromEuler(new(0.4, 0.7, 0.3));
        var center = Vector3D.One * (1.3 * half);
        bool Contains(Vector3D p)
        {
            var d = tilt.Conjugate().Rotate(p - center);
            return Math.Abs(d.X) < sides.X && Math.Abs(d.Y) < sides.Y && Math.Abs(d.Z) < sides.Z;
        }
        var spin = tilt.Rotate(new Vector3D(0.7, 1, 0.4).Normalized() * 10);
        var body = new ContinuumBody(Steel, Contains, Vector3D.Zero, Vector3D.One * (2.6 * half), p => Vector3D.Cross(spin, p - center));
        var n = (int)Math.Ceiling(2.6 * cells);
        using var solver = create(new(n, n, n, h), [body]);
        var before = solver.Samples().ToList();
        while (solver.Time < 2 * Math.PI / spin.Length)
            solver.Step();
        var after = solver.Samples().ToList();

        var mass = before.Sum(s => s.Mass);
        Vector3D Middle(List<MaterialSample> samples) => samples.Aggregate(Vector3D.Zero, (sum, s) => sum + s.Position * s.Mass) * (1 / mass);
        var (from, to) = (Middle(before), Middle(after));
        double[] Parts(Vector3D v) => [v.X, v.Y, v.Z];
        var (now, first) = (new double[3, 3], new double[3, 3]);
        for (var i = 0; i < before.Count; i++)
        {
            var (a, b) = (Parts(after[i].Position - to), Parts(before[i].Position - from));
            for (var r = 0; r < 3; r++)
            for (var c = 0; c < 3; c++)
            {
                now[r, c] += before[i].Mass * a[r] * b[c];
                first[r, c] += before[i].Mass * b[r] * b[c];
            }
        }
        var gradient = Theory.Multiply(now, Theory.Inverse(first));
        var stretch = Theory.Multiply(Theory.Transpose(gradient), gradient);
        var (low, high) = Theory.ExtremeEigenvalues(stretch[0, 0], stretch[1, 1], stretch[2, 2], stretch[0, 1], stretch[1, 2], stretch[2, 0]);
        var expected = Theory.FreeRotation(sides, tilt, spin, solver.Time);
        // 理論の向きとの差の回転。変形はわずかなので、回転の角度を軸の向きの差から求める。
        var turned = expected * tilt.Conjugate();
        var angle = new[] { Vector3D.UnitX, Vector3D.UnitY, Vector3D.UnitZ }.Max(axis =>
        {
            var (e, v) = (turned.Rotate(axis), Parts(axis));
            var g = new Vector3D(gradient[0, 0] * v[0] + gradient[0, 1] * v[1] + gradient[0, 2] * v[2],
                gradient[1, 0] * v[0] + gradient[1, 1] * v[1] + gradient[1, 2] * v[2], gradient[2, 0] * v[0] + gradient[2, 1] * v[1] + gradient[2, 2] * v[2]);
            return Math.Atan2(Vector3D.Cross(e, g).Length, Vector3D.Dot(e, g));
        });
        return (angle * 180 / Math.PI, Math.Max(Math.Abs(Math.Sqrt(low) - 1), Math.Abs(Math.Sqrt(high) - 1)));
    }

    /// <summary>
    /// C-10: 半径 1 cm の鋼球が 1 m/s で近づいて衝突した後の、速度の誤差（近づく速さを1とする）と、エネルギーの変化。
    /// </summary>
    /// <param name="offset">近づく向きに垂直な、中心のずれ。半径を1とする。0 なら正面衝突。</param>
    /// <returns>比べる理論は、摩擦の無い弾性球の衝突。中心を結ぶ向きの速度だけが入れ替わる。</returns>
    public static (double Velocity, double Energy) SteelCollision(ContinuumSolverFactory create, int cells, double offset)
    {
        const double radius = SteelRadius, speed = 1;
        var way = new Vector3D(1, 0.6, 0.3).Normalized();
        var side = Vector3D.Cross(way, Vector3D.UnitZ).Normalized();
        var first = Vector3D.One * (1.5 * radius);
        var n = 6 * cells;
        using var solver = create(new(n, n, n, radius / cells),
            [SteelBall(first, way * (speed / 2)), SteelBall(first + way * (3 * radius) + side * (offset * radius), way * (-speed / 2))]);
        var before = solver.Totals();
        while (solver.Time < 2 * radius / speed)
            solver.Step();
        var after = solver.Totals();
        // 触れた時に、中心を結ぶ向き。
        var normal = way * Math.Sqrt(1 - offset * offset / 4) + side * (offset / 2);
        var exchanged = normal * (speed * Vector3D.Dot(way, normal));
        var error = Math.Max((after[0].Momentum * (1 / after[0].Mass) - (way * (speed / 2) - exchanged)).Length,
            (after[1].Momentum * (1 / after[1].Mass) - (way * (-speed / 2) + exchanged)).Length);
        return (error / speed, (after[0].Energy + after[1].Energy) / (before[0].Energy + before[1].Energy) - 1);
    }

    private static ContinuumBody SteelBall(Vector3D center, Vector3D velocity) =>
        new(Steel, p => (p - center).Length < SteelRadius, center - Vector3D.One * SteelRadius, center + Vector3D.One * SteelRadius, _ => velocity);

    /// <summary>C-11: 1 m/s で飛ぶ半径 1 cm の鋼球を、2つのソルバが同じ格子で解く時の時間刻み。</summary>
    public static (double First, double Second) SteelTimeSteps(ContinuumSolverFactory first, ContinuumSolverFactory second, int cells)
    {
        var n = 2 * cells + 4;
        double Of(ContinuumSolverFactory create)
        {
            using var solver = create(new(n, n, n, SteelRadius / cells), [SteelBall(Vector3D.One * (n * SteelRadius / cells / 2), Vector3D.UnitX)]);
            return solver.TimeStep;
        }
        return (Of(first), Of(second));
    }

    /// <summary>振動の成分が 0 を横切る時刻から求めた周期。</summary>
    private static double Period(IContinuumSolver solver, Func<MaterialSample, double> component, int interval)
    {
        double Amplitude() => solver.Samples().Sum(s => s.Mass * component(s));
        var (last, lastTime, first) = (Amplitude(), 0.0, double.NaN);
        while (true)
        {
            solver.Step(interval);
            var amplitude = Amplitude();
            if (!double.IsFinite(amplitude))
                throw new InvalidOperationException("計算が発散した");
            if (amplitude * last < 0)
            {
                var crossing = solver.Time - (solver.Time - lastTime) * amplitude / (amplitude - last);
                if (!double.IsNaN(first))
                    return 2 * (crossing - first);
                first = crossing;
            }
            (last, lastTime) = (amplitude, solver.Time);
        }
    }
}
