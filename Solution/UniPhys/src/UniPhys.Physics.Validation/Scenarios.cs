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
    private const double BallRadius = 0.05, BallApproach = 0.3;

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
    public static CollisionResult Collision(ContinuumSolverFactory create, int cells)
    {
        var h = BallRadius / cells;
        const int margin = 8;
        double first = margin * h + BallRadius, second = first + 2 * BallRadius + h;
        ContinuumBody Ball(double center, double speed) => new(Rubber,
            p => p.X * p.X + p.Y * p.Y + (p.Z - center) * (p.Z - center) < BallRadius * BallRadius,
            new(0, 0, center - BallRadius), new(BallRadius, BallRadius, center + BallRadius), _ => new(0, 0, speed));
        var side = cells + cells / 4 + 4;
        using var solver = create(new(side, side, 4 * cells + 2 * margin + 1, h, Edge.Mirror, Edge.Mirror),
            [Ball(first, BallApproach / 2), Ball(second, -BallApproach / 2)]);

        var before = solver.Totals();
        var history = new List<(double Time, double Momentum)> { (0, before[0].Momentum.Z) };
        var end = h / BallApproach + 1.6 * Theory.HertzContactTime(Rubber, BallRadius, BallApproach);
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

    public static double CollisionTheoryTime => Theory.HertzContactTime(Rubber, BallRadius, BallApproach);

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
