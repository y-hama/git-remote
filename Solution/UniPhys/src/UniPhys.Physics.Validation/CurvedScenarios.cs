using ILGPU.Runtime;
using UniPhys.Core;
using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Validation;

/// <summary>曲がった時空の中の気体の検証に使う場面。G = c = ブラックホールの質量 = 1 とする単位。</summary>
public static class CurvedScenarios
{
    /// <summary>自転しないブラックホールへ、球の形に落ち込む気体の定常な流れの厳密解（Michel 1972）。音速を超える所の半径を 8 とする。</summary>
    /// <returns>密度（音速を超える所で 1）、熱のエネルギーの密度、4元速度の半径の向きの成分。</returns>
    public static (double Density, double Energy, double Speed) Infall(double r, double heatRatio = 4.0 / 3)
    {
        const double sonic = 8;
        var n = 1 / (heatRatio - 1);
        var u2 = 1 / (2 * sonic);
        var v2 = u2 / (1 - 3 * u2);
        var middle = n * v2 / ((n + 1) * (1 - n * v2));
        var flow = Math.Pow(middle, n) * Math.Sqrt(u2) * sonic * sonic;
        double Total(double t) => Math.Pow(1 + (n + 1) * t, 2) * (1 - 2 / r + Math.Pow(flow / (r * r * Math.Pow(t, n)), 2));
        var kept = Math.Pow(1 + (n + 1) * middle, 2) * (1 - 2 / sonic + u2);
        // Total が最も小さくなる温度の、熱い側が音速より遅い流れ、冷たい側が速い流れ。
        var (low, high) = (1e-6, 10.0);
        for (var i = 0; i < 200; i++)
        {
            var (a, b) = (low * Math.Pow(high / low, 1.0 / 3), low * Math.Pow(high / low, 2.0 / 3));
            if (Total(a) < Total(b)) high = b;
            else low = a;
        }
        var (near, far) = (low, r > sonic ? 10.0 : 1e-6);
        for (var i = 0; i < 200; i++)
        {
            var t = Math.Sqrt(near * far);
            if (Total(t) < kept) near = t;
            else far = t;
        }
        var density = Math.Pow(near / middle, n);
        return (density, n * density * near, -flow / (r * r * Math.Pow(near, n)));
    }

    /// <summary>落ち込む気体の、時刻 end での密度の、厳密解からのずれの平均。半径の向きの磁場を加えても、流れは変わらない。</summary>
    /// <param name="field">音速を超える所での、磁場のエネルギー ÷ 質量のおよその値。</param>
    public static double InfallError(Accelerator accelerator, int cells = 64, double field = 0, double end = 50)
    {
        var space = CurvedSpace.Kerr(0);
        var grid = new CurvedGrid(cells, Math.Max(8, cells / 4), 1, new(Math.Log(1.9), 0, 0), new(Math.Log(20), Math.PI, 2 * Math.PI), (CurvedEdge.Fixed, CurvedEdge.Fixed), (CurvedEdge.Axis, CurvedEdge.Axis));
        CurvedPlasmaState Start(Vector3D at)
        {
            var r = Math.Exp(at.X);
            var (density, energy, speed) = Infall(r);
            // B^r は 1/r² に比例し、座標 ln r での成分は、さらに r で割る。
            return new(density, energy, CurvedSpace.Relative(space, at.X, at.Y, new(speed / r, 0, 0)), new(Math.Sqrt(field) * 64 / (r * r * r), 0, 0));
        }
        using var solver = new CurvedPlasmaSolver(accelerator, space, grid, Start);
        solver.Advance(end);
        var state = solver.Read();
        var sum = 0.0;
        for (var c = 0; c < state.Length; c++)
            sum += Math.Abs(state[c].Density / Infall(Math.Exp(grid.Center(c % grid.First, 0, 0).X)).Density - 1);
        return sum / state.Length;
    }

    /// <summary>平らな空間で、磁力線に沿って伝わる円を描いて揺れる波（Alfvén 波）が1波長進んだ後の、速さと振幅 ÷ 厳密解（Del Zanna ほか 2007）。</summary>
    public static (double Speed, double Amplitude) Alfven(Accelerator accelerator, int cells = 64, int axis = 0)
    {
        const double size = 0.5, density = 1, pressure = 1, ratio = 4.0 / 3;
        var heavy = density + ratio / (ratio - 1) * pressure + 1 + size * size;
        var turn = 2 * size / heavy;
        var exact = Math.Sqrt(1 / heavy / (0.5 * (1 + Math.Sqrt(1 - turn * turn))));
        Vector3D Turned(double along, double first, double second) => axis switch { 0 => new(along, first, second), 1 => new(second, along, first), _ => new(first, second, along) };
        var edge = (CurvedEdge.Periodic, CurvedEdge.Periodic);
        var grid = new CurvedGrid(axis == 0 ? cells : 4, axis == 1 ? cells : 4, axis == 2 ? cells : 1, Vector3D.Zero, Vector3D.One, edge, edge);
        double Along(Vector3D p) => axis switch { 0 => p.X, 1 => p.Y, _ => p.Z };
        CurvedPlasmaState Start(Vector3D p)
        {
            var (sin, cos) = Math.SinCos(2 * Math.PI * Along(p));
            var v = -exact * size;
            var gamma = 1 / Math.Sqrt(1 - v * v);
            return new(density, pressure / (ratio - 1), gamma * v * Turned(0, cos, sin), Turned(1, size * cos, size * sin));
        }
        using var solver = new CurvedPlasmaSolver(accelerator, CurvedSpace.Flat, grid, Start, ratio);
        solver.Advance(1 / exact);
        double a = 0, b = 0;
        foreach (var (c, s) in solver.Read().Index())
        {
            var at = grid.Center(c % grid.First, c / grid.First % grid.Second, c / (grid.First * grid.Second));
            var (sin, cos) = Math.SinCos(2 * Math.PI * Along(at));
            var field = axis switch { 0 => s.Magnetic.Y, 1 => s.Magnetic.Z, _ => s.Magnetic.X };
            (a, b) = (a + field * cos / grid.Count, b + field * sin / grid.Count);
        }
        return (1 + Math.Atan2(b, a) / (2 * Math.PI), 2 * Math.Sqrt(a * a + b * b) / size);
    }

    /// <summary>平らな空間の衝撃波管の、一様な所の値と厳密解との差の最大 ÷ 厳密解。</summary>
    public static double ShockTube(Accelerator accelerator, int cells = 800)
    {
        const double time = 0.5;
        var exact = RelativisticScenarios.Blast;
        CurvedPlasmaState Of(RelativisticState s) => new(s.Density, s.Pressure / (exact.HeatRatio - 1), Vector3D.Zero, Vector3D.Zero);
        using var solver = new CurvedPlasmaSolver(accelerator, CurvedSpace.Flat, new(cells, 4, 1, Vector3D.Zero, Vector3D.One, (CurvedEdge.Fixed, CurvedEdge.Fixed), (CurvedEdge.Periodic, CurvedEdge.Periodic)),
            p => p.X < 0.4 ? Of(exact.Left) : Of(exact.Right), exact.HeatRatio);
        solver.Advance(time);
        var (state, m) = (solver.Read(), exact.Middle);
        var worst = 0.0;
        foreach (var (at, density) in new[] { (m.Speed - 0.06, m.LeftDensity), (m.Speed + (m.ShockSpeed - m.Speed) * 0.7, m.RightDensity) })
        {
            var s = state[(int)((0.4 + time * at) * cells)];
            var speed = s.Velocity.X / Math.Sqrt(1 + s.Velocity.X * s.Velocity.X);
            worst = new[] { worst, Math.Abs(s.Density / density - 1), Math.Abs(speed / m.Speed - 1), Math.Abs(s.Energy * (exact.HeatRatio - 1) / m.Pressure - 1) }.Max();
        }
        return worst;
    }
}
