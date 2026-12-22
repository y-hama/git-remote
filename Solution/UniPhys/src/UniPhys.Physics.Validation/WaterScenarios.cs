using UniPhys.Core;

namespace UniPhys.Physics.Validation;

/// <param name="fill">時刻0に、格子の体積のうち流体が占める割合。引数は格子の中心。</param>
public delegate IFluidSolver WaterSolverFactory(FluidGrid grid, FluidMaterial material, Func<Vector3D, double> fill, Func<Vector3D, Vector3D> velocity, Vector3D acceleration);

/// <summary>水面のある、縮まない流体を確かめる場面。領域の一辺を 1 m とし、cells はその半分あたりの格子の数。</summary>
public static class WaterScenarios
{
    public const double Gravity = 9.80665;

    /// <summary>領域を満たす流体の場面（FluidScenarios）を、縮まない流体のソルバで解けるようにする。</summary>
    public static FluidSolverFactory Filled(WaterSolverFactory create) => (grid, material, initial, acceleration) => create(grid, material, _ => 1, p => initial(p).Velocity, acceleration);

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

    /// <summary>奥行きが width 格子の、上も閉じた箱。width が 1 なら、奥行きの方向には変化しない。</summary>
    private static FluidGrid Box(int n, int width) => new(n, width, n, 1.0 / n, FluidEdge.Wall, width == 1 ? FluidEdge.Periodic : FluidEdge.Wall, FluidEdge.Wall);

    /// <summary>高さ z の格子のうち、水面より下の割合。</summary>
    private static double Below(double z, double level, int n) => Math.Clamp((level - z) * n + 0.5, 0, 1);
}
