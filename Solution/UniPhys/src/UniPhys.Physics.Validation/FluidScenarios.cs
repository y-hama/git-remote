using UniPhys.Core;

namespace UniPhys.Physics.Validation;

public delegate IFluidSolver FluidSolverFactory(FluidGrid grid, FluidMaterial material, Func<Vector3D, FluidPoint> initial, Vector3D acceleration);

/// <summary>流体の合格基準（docs/plan/M2.md の G-10、G-11）を測るシーン。cells は代表長さの半分あたりの格子の数。</summary>
public static class FluidScenarios
{
    /// <summary>気体の比熱比、隔膜の左右の状態、比べる時刻。隔膜の片側の長さを 0.5 とする（Sod の問題）。</summary>
    private const double Gamma = 1.4, HalfTube = 0.5, SodTime = 0.2;
    public static readonly RiemannProblem Sod = new(Gamma, new(1, 1, 0), new(0.125, 0.1, 0));

    /// <summary>衝撃波管の、位置ごとの密度と厳密解。</summary>
    /// <param name="axis">管の向き。</param>
    public static (double Position, double Density, double Exact)[] ShockTubeProfile(FluidSolverFactory create, int cells, int axis = 0)
    {
        var grid = Along(axis, 2 * cells, 1, HalfTube / cells);
        // 管を満たす気体の基準の状態は、左側にとる。結果は基準の選び方によらない。
        var gas = FluidMaterial.IdealGas(Sod.Left.Density, Sod.Left.Pressure, Gamma, 0);
        using var solver = create(grid, gas, p =>
        {
            var side = Component(p, axis) < HalfTube ? Sod.Left : Sod.Right;
            return new(side.Density, side.Pressure - gas.Pressure, Vector3D.Zero);
        }, Vector3D.Zero);
        RunUntil(solver, SodTime);
        return [.. solver.Samples().Select(s =>
        {
            const int parts = 20;
            var x = Component(s.Position, axis);
            // 格子の値は平均なので、厳密解も格子の中で平均する。
            var exact = Enumerable.Range(0, parts).Average(k => Sod.At((x + ((k + 0.5) / parts - 0.5) * grid.CellSize - HalfTube) / solver.Time).Density);
            return (x, s.Mass / s.Volume, exact);
        })];
    }

    /// <summary>衝撃波管の、密度の平均誤差（厳密解の平均に対する比）と、接触面、衝撃波の位置のずれ（格子の数）。</summary>
    public static (double Density, double Contact, double Shock) ShockTube(FluidSolverFactory create, int cells, int axis = 0)
    {
        var profile = ShockTubeProfile(create, cells, axis);
        var middle = Sod.Middle;
        double Crossing(double level)
        {
            // 右側から見て、初めて level を超える位置。
            var i = Array.FindLastIndex(profile, p => p.Density > level);
            var (a, b) = (profile[i], profile[i + 1]);
            return a.Position + (a.Density - level) / (a.Density - b.Density) * (b.Position - a.Position);
        }
        double Offset(double level, double speed) => (Crossing(level) - HalfTube - speed * SodTime) / (HalfTube / cells);
        return (profile.Average(p => Math.Abs(p.Density - p.Exact)) / profile.Average(p => p.Exact),
            Offset((middle.LeftDensity + middle.RightDensity) / 2, middle.Speed), Offset((middle.RightDensity + Sod.Right.Density) / 2, middle.ShockSpeed));
    }

    /// <summary>Taylor–Green 渦の、速度の減衰率 ÷ 理論（2 ν k²）。渦1つの幅が代表長さ。</summary>
    /// <param name="reynolds">速さ × 渦の幅 ÷ 動粘性率。</param>
    /// <param name="mach">初めの速さ ÷ 音速。</param>
    public static double TaylorGreen(FluidSolverFactory create, int cells, double reynolds = 100, double mach = 0.05)
    {
        const double width = 1, speed = 1, density = 1;
        var viscosity = density * speed * width / reynolds;
        var fluid = Slow(density, speed / mach, viscosity);
        var k = Math.PI / width;
        FluidPoint Initial(Vector3D p)
        {
            var pressure = density * speed * speed / 4 * (Math.Cos(2 * k * p.X) + Math.Cos(2 * k * p.Y));
            return new(density + pressure / (fluid.SoundSpeed * fluid.SoundSpeed), pressure, new(speed * Math.Sin(k * p.X) * Math.Cos(k * p.Y), -speed * Math.Cos(k * p.X) * Math.Sin(k * p.Y), 0));
        }
        using var solver = create(new(4 * cells, 4 * cells, 1, width / (2 * cells)), fluid, Initial, Vector3D.Zero);
        // 渦の形の成分だけを取り出し、初めの乱れが収まった後の減り方を見る。
        double Amplitude() => solver.Samples().Average(s => Vector3D.Dot(s.Velocity, new(Math.Sin(k * s.Position.X) * Math.Cos(k * s.Position.Y), -Math.Cos(k * s.Position.X) * Math.Sin(k * s.Position.Y), 0)));
        var rate = 2 * viscosity / density * k * k;
        RunUntil(solver, 0.02 / rate);
        var (time, before) = (solver.Time, Amplitude());
        RunUntil(solver, 0.12 / rate);
        return Math.Log(before / Amplitude()) / (solver.Time - time) / rate;
    }

    /// <summary>
    /// 2枚の壁の間を、止まった状態から一様な力で流れ出す流体（ポアズイユ流）の、速さの分布の誤差。
    /// </summary>
    /// <remarks>誤差は、落ち着いた後の中央の速さに対する、最も大きいずれ。壁の間の距離が代表長さ。</remarks>
    /// <param name="time">比べる時刻。動粘性率 ÷（壁の間の距離の半分）² を掛けた値で、2 を超えると落ち着いている。</param>
    public static double Poiseuille(FluidSolverFactory create, int cells, double time, int axis = 1, double reynolds = 10, double mach = 0.05)
    {
        const double half = 1, speed = 1, density = 1;
        var viscosity = density * speed * half / reynolds;
        var push = 2 * viscosity * speed / (density * half * half);
        var flow = (axis + 1) % 3;
        using var solver = create(Along(axis, 2 * cells, 1, half / cells, FluidEdge.Wall), Slow(density, speed / mach, viscosity), _ => new(density, 0, Vector3D.Zero), Unit(flow) * push);
        RunUntil(solver, time * half * half * density / viscosity);
        return solver.Samples().Max(s => Math.Abs(Component(s.Velocity, flow) - speed * Theory.StartingChannelFlow(Component(s.Position, axis) / half - 1, viscosity / density * solver.Time / (half * half)))) / speed;
    }

    /// <summary>閉じた箱の中の重い流体の、静水圧の誤差（底と上の圧力差に対する、最も大きいずれ）と、残った速さ ÷ √(g h)。</summary>
    public static (double Pressure, double Speed) Hydrostatic(FluidSolverFactory create, int cells, int axis = 2)
    {
        const double height = 1, gravity = 1, density = 1, sound = 30;
        // 一様な密度から始めると、縦に揺れてからつり合う。揺れが早く収まる粘性を選ぶ。
        var fluid = Slow(density, sound, 0.2 * density * sound * height);
        using var solver = create(Along(axis, 2 * cells, 1, height / (2 * cells), FluidEdge.Wall), fluid, _ => new(density, 0, Vector3D.Zero), Unit(axis) * -gravity);
        RunUntil(solver, 30 * height / sound);
        return HydrostaticError(solver, height, density * gravity * height, Math.Sqrt(gravity * height));
    }

    /// <summary>深さ height の本物の水（音速も粘性もそのまま）を、つり合った状態から steps ステップ進めた時の、静水圧の誤差と、生じた速さ ÷ √(g h)。</summary>
    public static (double Pressure, double Speed) StillWater(FluidSolverFactory create, int cells, double height = 0.2, int steps = 2000)
    {
        const double gravity = 9.80665;
        var water = FluidMaterial.Water;
        FluidPoint Initial(Vector3D p)
        {
            var pressure = water.Density * gravity * (height / 2 - p.Z);
            return new(water.Density + pressure / (water.SoundSpeed * water.SoundSpeed), pressure, Vector3D.Zero);
        }
        using var solver = create(Along(2, 2 * cells, 1, height / (2 * cells), FluidEdge.Wall), water, Initial, new(0, 0, -gravity));
        solver.Step(steps);
        return HydrostaticError(solver, height, water.Density * gravity * height, Math.Sqrt(gravity * height));
    }

    private static (double Pressure, double Speed) HydrostaticError(IFluidSolver solver, double height, double total, double speed)
    {
        var column = solver.Read();
        var size = height / column.Length;
        var mean = column.Average(p => p.Pressure);
        return (column.Select((p, i) => Math.Abs(p.Pressure - mean - total * (0.5 - (i + 0.5) * size / height))).Max() / total, column.Max(p => p.Velocity.Length) / speed);
    }

    /// <summary>流れの速さに比べて音速が sound と十分に速い液体。解析解は縮まない流体の式なので、水と同じ状態方程式で音速だけを遅くして、計算の量を抑える。</summary>
    private static FluidMaterial Slow(double density, double sound, double viscosity) => new(density, 0, FluidMaterial.Water.Gamma, sound, viscosity);

    private static FluidGrid Along(int axis, int length, int width, double size, FluidEdge edge = FluidEdge.Wall) => axis switch
    {
        0 => new(length, width, width, size, EdgeX: edge),
        1 => new(width, length, width, size, EdgeY: edge),
        _ => new(width, width, length, size, EdgeZ: edge),
    };

    internal static void RunUntil(IContinuumSolver solver, double time)
    {
        // 時間刻みが途中で変わるソルバもあるため、少しずつ進める。
        while (time - solver.Time > solver.TimeStep / 2)
            solver.Step(Math.Clamp((int)((time - solver.Time) / solver.TimeStep), 1, 100));
    }

    private static Vector3D Unit(int axis) => new(axis == 0 ? 1 : 0, axis == 1 ? 1 : 0, axis == 2 ? 1 : 0);
    private static double Component(Vector3D v, int axis) => axis == 0 ? v.X : axis == 1 ? v.Y : v.Z;
}
