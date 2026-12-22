using ILGPU.Runtime;
using UniPhys.Core;
using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Validation;

/// <summary>磁場を持つ流体の検証に使う場面。磁場は μ₀ = 1 とする単位。</summary>
public static class PlasmaScenarios
{
    private static readonly (FieldEdge, FieldEdge, FieldEdge) Ring = (FieldEdge.Periodic, FieldEdge.Periodic, FieldEdge.Periodic);

    /// <summary>磁力線に沿って伝わる、円を描いて揺れる Alfvén 波が1波長進んだ後の、速さと振幅 ÷ 厳密解。揺れが大きくても形は変わらない。</summary>
    /// <param name="cells">波長あたりの格子の数。</param>
    /// <param name="axis">波が進む軸。</param>
    public static (double Speed, double Amplitude) Alfven(Accelerator accelerator, int cells = 32, int axis = 0)
    {
        const double size = 0.1;
        var grid = new FieldGrid(axis == 0 ? cells : 1, axis == 1 ? cells : 1, axis == 2 ? cells : 1, 1.0 / cells, Ring);
        // 進む向き、横の向き2つの順に並べた成分を、軸の向きに合わせる。
        Vector3D Turned(double along, double first, double second) => axis switch { 0 => new(along, first, second), 1 => new(second, along, first), _ => new(first, second, along) };
        PlasmaState Start(Vector3D p)
        {
            var (sin, cos) = Math.SinCos(2 * Math.PI * (axis switch { 0 => p.X, 1 => p.Y, _ => p.Z }));
            return new(1, Turned(0, size * sin, size * cos), 0.1, Turned(1, -size * sin, -size * cos));
        }
        using var solver = new PlasmaSolver(accelerator, grid, Start);
        solver.Advance(1);
        double a = 0, b = 0;
        var state = solver.Read();
        for (var i = 0; i < cells; i++)
        {
            var (sin, cos) = Math.SinCos(2 * Math.PI * (i + 0.5) / cells);
            var v = axis switch { 0 => state[i].Velocity.Y, 1 => state[i].Velocity.Z, _ => state[i].Velocity.X };
            (a, b) = (a + v * sin, b + v * cos);
        }
        return (1 + Math.Atan2(-b, a) / (2 * Math.PI), 2 * Math.Sqrt(a * a + b * b) / cells / size);
    }

    /// <summary>Ryu–Jones (1995) の衝撃波管 2a で、7つの不連続面に挟まれた6つの一様な所の厳密解。密度、速度（3成分）、圧力、横向きの磁場（2成分）。</summary>
    /// <remarks>それぞれの面の両側で質量、運動量、エネルギー、磁束の流れがつり合う条件（49 本）を、別に連立して解いた値。残差は 2×10⁻¹⁵。</remarks>
    private static readonly double[][] tube =
    [
        [1.49034, 0.60588, 0.11235, 0.55686, 1.65577, 1.43832, 0.79906],
        [1.49034, 0.60588, 0.22157, 0.30125, 1.65577, 1.57165, 0.48702],
        [1.63430, 0.57538, 0.04760, 0.24734, 1.93167, 1.41256, 0.43772],
        [1.47345, 0.57538, 0.04760, 0.24734, 1.93167, 1.41256, 0.43772],
        [1.30895, 0.53432, -0.18411, 0.17554, 1.58437, 1.61028, 0.49899],
        [1.30895, 0.53432, -0.09457, -0.04729, 1.58437, 1.50784, 0.75392],
    ];

    /// <summary>不連続面の速さ。速い衝撃波、磁場の向きが変わる面、遅い衝撃波、接触面、遅い衝撃波、磁場の向きが変わる面、速い衝撃波。</summary>
    private static readonly double[] fronts = [-0.95784, 0.14373, 0.25969, 0.57538, 0.90212, 1.02745, 2.26379];

    /// <summary>衝撃波管の、不連続面に挟まれた6つの所の中央の値と厳密解との差の最大 ÷ その量の最大。</summary>
    public static double ShockTube(Accelerator accelerator, int cells = 1000)
    {
        const double time = 0.2;
        var unit = 1 / Math.Sqrt(4 * Math.PI);
        using var solver = new PlasmaSolver(accelerator, new(cells, 1, 1, 1.0 / cells, (FieldEdge.Open, FieldEdge.Periodic, FieldEdge.Periodic)), p => p.X < 0.5
            ? new(1.08, new(1.2, 0.01, 0.5), 0.95, unit * new Vector3D(2, 3.6, 2))
            : new(1, Vector3D.Zero, 1, unit * new Vector3D(2, 4, 2)));
        solver.Advance(time);
        var state = solver.Read();
        var worst = 0.0;
        for (var k = 0; k < tube.Length; k++)
        {
            var s = state[(int)((0.5 + time * (fronts[k] + fronts[k + 1]) / 2) * cells)];
            double[] values = [s.Density, s.Velocity.X, s.Velocity.Y, s.Velocity.Z, s.Pressure, s.Magnetic.Y, s.Magnetic.Z];
            for (var i = 0; i < values.Length; i++)
                worst = Math.Max(worst, Math.Abs(values[i] - tube[k][i]) / tube.Max(row => Math.Abs(row[i])));
        }
        return worst;
    }

    /// <summary>Orszag–Tang の渦。なめらかな流れから、衝撃波と乱れが生まれる。</summary>
    public static PlasmaSolver OrszagTang(Accelerator accelerator, int cells)
    {
        var field = 1 / Math.Sqrt(4 * Math.PI);
        return new(accelerator, new(cells, cells, 1, 1.0 / cells, Ring),
            p => new(25 / (36 * Math.PI), new(-Math.Sin(2 * Math.PI * p.Y), Math.Sin(2 * Math.PI * p.X), 0), 5 / (12 * Math.PI), Vector3D.Zero),
            potential: p => new(0, 0, field * (Math.Cos(4 * Math.PI * p.X) / (4 * Math.PI) + Math.Cos(2 * Math.PI * p.Y) / (2 * Math.PI))));
    }

    /// <summary>Orszag–Tang の渦の時刻 0.5 の圧力を、格子の数を倍にした時の圧力と比べた、差の平均 ÷ 圧力の平均。</summary>
    public static double Refinement(Accelerator accelerator, int cells)
    {
        double[] Pressure(int n)
        {
            using var solver = OrszagTang(accelerator, n);
            solver.Advance(0.5);
            return [.. solver.Read().Select(s => s.Pressure)];
        }
        var (coarse, fine) = (Pressure(cells), Pressure(2 * cells));
        var difference = coarse.Select((p, i) =>
        {
            var at = 2 * (i % cells) + 4 * cells * (i / cells);
            return Math.Abs(p - (fine[at] + fine[at + 1] + fine[at + 2 * cells] + fine[at + 2 * cells + 1]) / 4);
        }).Sum();
        return difference / coarse.Sum();
    }
}
