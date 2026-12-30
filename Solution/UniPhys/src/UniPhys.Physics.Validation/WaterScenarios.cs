using UniPhys.Core;

namespace UniPhys.Physics.Validation;

/// <param name="fill">時刻0に、格子の体積のうち流体が占める割合。引数は格子の中心。</param>
public delegate IFluidSolver WaterSolverFactory(FluidGrid grid, FluidMaterial material, Func<Vector3D, double> fill, Func<Vector3D, Vector3D> velocity, Vector3D acceleration);

/// <param name="fill">時刻0に、格子の体積のうち流体が占める割合。引数は格子の中心。固体のある所は、ソルバが除く。</param>
public delegate IFluidSolver WaterBodySolverFactory(FluidGrid grid, FluidMaterial material, Func<Vector3D, double> fill, Func<Vector3D, Vector3D> velocity, Vector3D acceleration, IWaterBodies bodies);

public delegate IFluidSolver WarmWaterSolverFactory(FluidGrid grid, FluidMaterial material, Vector3D acceleration, WaterHeat heat);

/// <summary>水面のある、縮まない流体を確かめるシーン。領域の一辺を 1 m とし、cells はその半分あたりの格子の数。</summary>
public static class WaterScenarios
{
    public const double Gravity = 9.80665;

    /// <summary>領域を満たす流体のシーン（FluidScenarios）を、縮まない流体のソルバで解けるようにする。</summary>
    public static FluidSolverFactory Filled(WaterSolverFactory create) => (grid, material, initial, acceleration) => create(grid, material, _ => 1, p => initial(p).Velocity, acceleration);

    /// <summary>
    /// 下から温めた水の層で、わずかな渦が育ち始めるレイリー数。育ちも弱まりもしない境目を、2つのレイリー数での育つ速さから求める。
    /// </summary>
    /// <remarks>層の幅は、最も育ちやすい渦1組の幅（波数 3.117）にほぼ等しい、厚さの2倍とする。この幅での理論値は 1708.0 で、最小の 1707.76 と 0.02% しか違わない。</remarks>
    /// <param name="cells">層の厚さあたりの格子の数。</param>
    public static double ConvectionOnset(WarmWaterSolverFactory create, int cells)
    {
        const double low = 1550, high = 1900;
        var (a, b) = (Growth(low), Growth(high));
        return low + (high - low) * -a / (b - a);

        double Growth(double rayleigh)
        {
            // 厚さ、熱の広がる速さ、上下の温度差を1とし、プラントル数を水に近い 7 とする。
            // 動きは重力と膨張率の積だけで決まる。重力を弱くすると、時間刻みを長くできる。
            const double prandtl = 7, expansion = 1;
            var gravity = rayleigh * prandtl / expansion;
            double Still(double z) => 0.5 - z;
            using var solver = create(new(2 * cells, 1, cells, 1.0 / cells, EdgeZ: FluidEdge.Wall), new(1, 0, 1, 1, prandtl), new(0, 0, -gravity),
                new(1, 1, expansion, p => 300 + Still(p.Z) + 0.01 * Math.Sin(Math.PI * p.Z) * Math.Cos(Math.PI * p.X), 300.5, 299.5));
            // 始めに混ざっている、早く消える動きが無くなってから測る。
            var points = new List<(double Time, double Log)>();
            foreach (var time in new[] { 0.15, 0.35 })
            {
                while (solver.Time < time)
                    solver.Step();
                points.Add((solver.Time, Math.Log(solver.Totals()[0].KineticEnergy) / 2));
            }
            return (points[1].Log - points[0].Log) / (points[1].Time - points[0].Time);
        }
    }

    /// <summary>
    /// 温度で粘りが変わる流体が、温度の違う2枚の壁の間を流れる速さの分布。理論との差の2乗平均を、理論の2乗平均で割った値を返す。
    /// </summary>
    /// <remarks>粘りは、熱い壁のそばで、冷たい壁のそばの 1/10。力のつり合い μ u' = g(c − z) を積分した値と比べる。</remarks>
    public static double ThickeningFlow(WarmWaterSolverFactory create, int cells, bool table = false)
    {
        // table は、同じ粘性率を温度の表で与える。表の値は、水全体の平均の温度（300.5 K）での値に対する倍率として使う。
        using var solver = create(new(1, 1, cells, 1.0 / cells, EdgeZ: FluidEdge.Wall), new(1, 0, 1, 1, table ? Math.Pow(10, -0.5) : 1), new(1, 0, 0),
            new(1, 1, 0, p => 300 + p.Z, 300, 301)
            {
                Thickening = table ? null : (1, 300),
                Curves = table ? new(null, new(Enumerable.Range(0, 101).Select(i => (300 + i * 0.01, Math.Pow(10, -i * 0.01)))), null) : null,
            });
        while (solver.Time < 2)
            solver.Step();
        const int parts = 200;
        var (rate, step) = (Math.Log(10), 1.0 / (cells * parts));
        double Sum(double end, Func<double, double> f) => Enumerable.Range(0, (int)Math.Round(end / step)).Sum(i => f((i + 0.5) * step)) * step;
        var middle = Sum(1, z => z * Math.Exp(rate * z)) / Sum(1, z => Math.Exp(rate * z));
        var (error, size) = (0.0, 0.0);
        foreach (var s in solver.Samples())
        {
            var right = Sum(s.Position.Z, z => (middle - z) * Math.Exp(rate * z));
            (error, size) = (error + Math.Pow(s.Velocity.X - right, 2), size + right * right);
        }
        return Math.Sqrt(error / size);
    }

    /// <summary>箱の中で左右に揺れる水の、周期 ÷ 理論（微小な波）と、3周期後の揺れの大きさ ÷ 初め。</summary>
    public static (double Period, double Amplitude) Sloshing(WaterSolverFactory create, int cells)
    {
        const double depth = 0.5, height = 0.01, wave = Math.PI;
        var n = 2 * cells;
        using var solver = create(Box(n, 1), FluidMaterial.Water with { Viscosity = 0 }, p => Below(p.Z, depth + height * Math.Cos(wave * p.X), n), _ => Vector3D.Zero, new(0, 0, -Gravity));
        double Tilt() => solver.Samples().Sum(s => s.Mass * Math.Cos(wave * s.Position.X));
        var period = 2 * Math.PI / Math.Sqrt(Gravity * wave * Math.Tanh(wave * depth));
        var initial = Tilt();
        var (last, time, crossings) = (initial, 0.0, new List<double>());
        while (crossings.Count < 5)
        {
            solver.Step();
            var tilt = Tilt();
            if (last * tilt < 0)
                crossings.Add(time + (solver.Time - time) * last / (last - tilt));
            (last, time) = (tilt, solver.Time);
        }
        var most = 0.0;
        while (solver.Time < 3.1 * period)
        {
            solver.Step();
            if (solver.Time > 2.9 * period)
                most = Math.Max(most, Tilt());
        }
        return ((crossings[4] - crossings[0]) / 2 / period, most / initial);
    }

    /// <summary>静かな水の、底の水圧 ÷ ρ g h と、steps ステップの間に生じた最も速い流れ（m/s）。</summary>
    public static (double Pressure, double Speed) StillPool(WaterSolverFactory create, int cells, int steps = 200)
    {
        // 水面が格子の途中にある深さを選ぶ。
        const double depth = 0.53;
        var n = 2 * cells;
        using var solver = create(Box(n, 1), FluidMaterial.Water, p => Below(p.Z, depth, n), _ => Vector3D.Zero, new(0, 0, -Gravity));
        solver.Step(steps);
        var values = solver.Read();
        return (values.Max(p => p.Pressure) / (FluidMaterial.Water.Density * Gravity * (depth - 0.5 / n)), values.Max(p => p.Velocity.Length));
    }

    /// <summary>
    /// 仕切りを外した水柱が崩れ、向かいの壁に当たって戻る。質量の変化、力学的エネルギーの最も大きい増え方、水が最も詰まった格子の割合、終わりのエネルギー ÷ 初め。
    /// </summary>
    public static (double Mass, double Gain, double Fill, double Left) DamBreak(WaterSolverFactory create, int cells, int width = 1, double time = 1)
    {
        var n = 2 * cells;
        using var solver = create(Box(n, width), FluidMaterial.Water, p => p.X < 0.25 && p.Z < 0.5 ? 1 : 0, _ => Vector3D.Zero, new(0, 0, -Gravity));
        double Energy() => solver.Samples().Sum(s => s.Mass * (Gravity * s.Position.Z + Vector3D.Dot(s.Velocity, s.Velocity) / 2));
        var (mass, first) = (solver.Totals()[0].Mass, Energy());
        var (gain, fill, last) = (0.0, 0.0, first);
        while (solver.Time < time)
        {
            solver.Step(5);
            last = Energy();
            gain = Math.Max(gain, last / first - 1);
            fill = Math.Max(fill, solver.Read().Max(p => p.Density) / FluidMaterial.Water.Density);
        }
        return (solver.Totals()[0].Mass / mass - 1, gain, fill, last / first);
    }

    /// <summary>
    /// 底の平らな水の塊（幅 width、高さ height、2次元）が、床にぶつかった直後に残る運動エネルギーの割合と、理論値。重力と粘性は無し。
    /// </summary>
    /// <remarks>
    /// 縮まない水は、ぶつかる瞬間に圧力の力積 P（∇²P = 0、水面で P = 0、床で ∂P/∂n = ρU）で速度が変わり、
    /// 運動エネルギーは ½U∫P dx だけ減る。長方形では級数で求まり、残る割合は 1 − 8(w/h) Σ tanh(nπh/w) / (nπ)³（n は奇数）。
    /// 失う分は格子の誤差ではなく、平らにぶつかる水の実際の損失である。
    /// </remarks>
    /// <param name="cells">1 m あたりの格子の数。</param>
    public static (double Remaining, double Theory) FlatImpact(WaterSolverFactory create, int cells, double width, double height)
    {
        const double speed = 1, gap = 0.125;
        var theory = 1.0;
        for (var n = 1; n < 2000; n += 2)
            theory -= 8 * width / height * Math.Tanh(n * Math.PI * height / width) / Math.Pow(n * Math.PI, 3);
        double Inside(double depth) => Math.Clamp(depth * cells + 0.5, 0, 1);
        using var solver = create(Box(cells, 1), FluidMaterial.Water with { Viscosity = 0 },
            p => Inside(width / 2 - Math.Abs(p.X - 0.5)) * Inside(p.Z - gap) * Inside(gap + height - p.Z), _ => new(0, 0, -speed), default);
        var first = solver.Totals()[0].KineticEnergy;
        // 当たってから、少し後。側へ出た水が壁に届くより前。
        while (solver.Time < gap / speed + 0.035)
            solver.Step();
        return (solver.Totals()[0].KineticEnergy / first, theory);
    }

    /// <summary>
    /// 粘い流体の中を落ちる球の終端速度 ÷ 理論。1辺 1 m、cells 格子の立方体を、壁の代わりに同じ球が並ぶ列の1区画とする。
    /// </summary>
    /// <remarks>球どうしの影響を含む厳密な級数がある（Theory.SphereArrayDrag）ので、ストークスの式と、囲まれることによる補正を同時に確かめられる。</remarks>
    public static double SettlingSphere(WaterBodySolverFactory create, int cells, double time = 0.2)
    {
        const double density = 1000, solid = 2000, viscosity = 1000, share = 0.125, speed = 0.05;
        var radius = Math.Cbrt(share * 3 / (4 * Math.PI));
        // 球の重さと、流体が受ける上向きの力を釣り合わせ、全体としては加速しないようにする。
        var lift = 6 * Math.PI * viscosity * radius * Theory.SphereArrayDrag(share) * speed / density;
        var ball = FreeBodies.Ball(radius, solid, new(0.5, 0.5, 0.5), new(0, 0, -(density * (1 - share) + solid * share) * lift));
        using var solver = create(new(cells, cells, cells, 1.0 / cells), FluidMaterial.Water with { Density = density, Viscosity = viscosity }, _ => 1, _ => Vector3D.Zero, new(0, 0, lift), new FreeBodies(new(0, 0, lift), ball));
        FluidScenarios.RunUntil(solver, time);
        // 球の中も含めた平均の流れに対する、球の速さ。
        return (solver.Totals()[0].Momentum.Z / density - (1 - share) * ball.Shape.Velocity.Z) / speed;
    }

    /// <summary>水を満たした箱の中で放した球の加速度 ÷ 理論（浮力と、球と一緒に動く水の重さから決まる）。球の半径は箱の 1/10。</summary>
    public static double Release(WaterBodySolverFactory create, int cells, double density)
    {
        var water = FluidMaterial.Water with { Viscosity = 0 };
        var ball = FreeBodies.Ball(0.1, density, new(0.5, 0.5, 0.5));
        using var solver = create(new(cells, cells, cells, 1.0 / cells, FluidEdge.Wall, FluidEdge.Wall, FluidEdge.Wall), water, _ => 1, _ => Vector3D.Zero, new(0, 0, -Gravity), new FreeBodies(new(0, 0, -Gravity), ball));
        // 動いた距離から、平均の加速度を求める。
        FluidScenarios.RunUntil(solver, 0.1);
        return (ball.Shape.Position.Z - 0.5) * 2 / (solver.Time * solver.Time) / (-Gravity * (density - water.Density) / (density + water.Density / 2));
    }

    /// <summary>水面に浮かべた箱が落ち着いた後の、理論の高さからのずれ ÷ 箱の高さと、速さ（m/s）、水の質量の変化。箱の密度は水の半分。</summary>
    public static (double Height, double Speed, double Mass) Floating(WaterBodySolverFactory create, int cells, double time = 1.5)
    {
        // 初めは 2 cm だけ深く沈めておく。
        var box = FreeBodies.Box(new(0.15, 0.15, 0.1), FluidMaterial.Water.Density / 2, new(0.5, 0.5, 0.48));
        // 揺れが早く収まるように、粘い流体にする。落ち着く高さは粘性によらない。
        using var solver = create(new(cells, cells, cells, 1.0 / cells, FluidEdge.Wall, FluidEdge.Wall, FluidEdge.Wall), FluidMaterial.Water with { Viscosity = 20 }, p => Below(p.Z, 0.5, cells), _ => Vector3D.Zero, new(0, 0, -Gravity), new FreeBodies(new(0, 0, -Gravity), box));
        var mass = solver.Totals()[0].Mass;
        FluidScenarios.RunUntil(solver, time);
        // 水面の高さは、水の量と、釣り合う時に箱が押しのける量（重さと等しい水）から決まる。
        var level = (mass + box.Mass) / FluidMaterial.Water.Density;
        return ((box.Shape.Position.Z - level) / 0.2, box.Shape.Velocity.Length, solver.Totals()[0].Mass / mass - 1);
    }

    /// <summary>流れの中に放した、水と同じ重さの箱。運動量の合計の変化と、終わりの箱の速度と流れの速さの差（どちらも初めの流れを1とする）。</summary>
    public static (double Momentum, double Slip) Carried(WaterBodySolverFactory create, int cells, double time = 1)
    {
        const double speed = 0.5;
        var water = FluidMaterial.Water with { Viscosity = 50 };
        var box = FreeBodies.Box(new(0.15, 0.1, 0.1), water.Density, new(0.5, 0.5, 0.5));
        using var solver = create(new(cells, cells, cells, 1.0 / cells), water, _ => 1, _ => new(speed, 0, 0), Vector3D.Zero, new FreeBodies(Vector3D.Zero, box));
        double Total() => solver.Totals()[0].Momentum.X + box.Shape.Velocity.X * box.Mass;
        var start = solver.Totals()[0].Mass * speed;
        FluidScenarios.RunUntil(solver, time);
        return (Total() / start - 1, (box.Shape.Velocity.X - solver.Totals()[0].Momentum.X / solver.Totals()[0].Mass) / speed);
    }

    /// <summary>
    /// 傾いて回る箱を、水面の上から 1.5 m/s で落とす。水の質量の変化、力学的エネルギーの終わりの増え方（箱が初めに持つ分を1とする）、最も深い時の箱の高さ、終わりの箱の高さ。
    /// </summary>
    public static (double Mass, double Energy, double Lowest, double Last) Splash(WaterBodySolverFactory create, int cells, double density, double time = 1)
    {
        var box = FreeBodies.Box(new(0.1, 0.08, 0.07), density, new(0.5, 0.45, 0.75));
        var body = box.Shape;
        (body.Velocity, body.Orientation, body.Angular) = (new(0, 0, -1.5), QuaternionD.FromAxisAngle(new(1, 0.3, 0), 0.5), new(1, 2, 3));
        var bodies = new FreeBodies(new(0, 0, -Gravity), box);
        using var solver = create(new(cells, cells, cells, 1.0 / cells, FluidEdge.Wall, FluidEdge.Wall, FluidEdge.Wall), FluidMaterial.Water, p => Below(p.Z, 0.5, cells), _ => Vector3D.Zero, new(0, 0, -Gravity), bodies);
        double Falling() => bodies.KineticEnergy + box.Mass * Gravity * body.Position.Z;
        double Energy() => Falling() + solver.Samples().Sum(s => s.Mass * (Gravity * s.Position.Z + Vector3D.Dot(s.Velocity, s.Velocity) / 2));
        var (mass, first, scale, lowest) = (solver.Totals()[0].Mass, Energy(), Falling(), 1.0);
        while (solver.Time < time)
        {
            solver.Step();
            lowest = Math.Min(lowest, body.Position.Z);
        }
        return (solver.Totals()[0].Mass / mass - 1, (Energy() - first) / scale, lowest, body.Position.Z);
    }

    /// <summary>奥行きが width 格子の、上も閉じた箱。width が 1 なら、奥行きの方向には変化しない。</summary>
    private static FluidGrid Box(int n, int width) => new(n, width, n, 1.0 / n, FluidEdge.Wall, width == 1 ? FluidEdge.Periodic : FluidEdge.Wall, FluidEdge.Wall);

    /// <summary>高さ z の格子のうち、水面より下の割合。</summary>
    private static double Below(double z, double level, int n) => Math.Clamp((level - z) * n + 0.5, 0, 1);
}
