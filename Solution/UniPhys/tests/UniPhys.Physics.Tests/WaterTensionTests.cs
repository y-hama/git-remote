using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;

namespace UniPhys.Physics.Tests;

/// <summary>表面張力。無重力の水滴の内側の圧力と、揺れの周期を理論と比べる。</summary>
public sealed class WaterTensionTests : IDisposable
{
    private const double Sigma = 0.0728, Radius = 0.01;
    private readonly ComputeDevices devices = new(cpuOnly: true);

    public void Dispose() => devices.Dispose();

    /// <summary>無重力の箱の中の、軸の長さが Radius × stretch の回転楕円体の水滴。体積は半径 Radius の球と同じ。</summary>
    private WaterSolver<float, Fp32> Drop(int across, double stretch)
    {
        var grid = new FluidGrid(across, across, across, 3 * Radius / across);
        var middle = new Vector3D(1.5, 1.5, 1.5) * Radius;
        var (along, side) = (Radius * stretch, Radius / Math.Sqrt(stretch));
        double Fill(Vector3D p)
        {
            const int n = 6;
            var inside = 0;
            for (var k = 0; k < n * n * n; k++)
            {
                var q = p - middle + (new Vector3D(k % n, k / n % n, k / (n * n)) * (1.0 / n) + new Vector3D(1, 1, 1) * (0.5 / n - 0.5)) * grid.CellSize;
                if (Math.Pow(q.X / along, 2) + Math.Pow(q.Y / side, 2) + Math.Pow(q.Z / side, 2) < 1)
                    inside++;
            }
            return (double)inside / (n * n * n);
        }
        return new(devices.AcceleratorFor(DeviceRole.Physics), grid, FluidMaterial.Water with { SurfaceTension = Sigma }, Fill, _ => Vector3D.Zero);
    }

    [Theory]
    [InlineData(24)]
    [InlineData(36)]
    public void The_pressure_inside_a_drop_follows_Young_and_Laplace(int across)
    {
        using var solver = Drop(across, 1);
        // 初めの格子に写した形の凹凸が揺れて静まるまで待ち、その後の時間平均を比べる。
        solver.RunUntil(0.12);
        var (total, count) = (0.0, 0);
        while (solver.Time < 0.16)
        {
            solver.Step();
            total += solver.Read().Where(p => p.Density > 997).Average(p => p.Pressure);
            count++;
        }
        var ratio = total / count / (2 * Sigma / Radius);
        Console.WriteLine($"{across}: ratio {ratio:F4}");
        Assert.InRange(ratio, 0.95, 1.05);
    }

    [Theory]
    [InlineData(24)]
    public void A_stretched_drop_oscillates_with_the_period_of_Rayleigh(int across)
    {
        using var solver = Drop(across, 1.1);
        // 回転楕円体の2次の揺れ: ω² = 8σ / (ρR³)（Rayleigh 1879）。
        var period = 2 * Math.PI / Math.Sqrt(8 * Sigma / (998.2 * Math.Pow(Radius, 3)));
        double Shape()
        {
            var points = solver.Read();
            var grid = new FluidGrid(across, across, across, 3 * Radius / across);
            var (sum, mass) = (0.0, 0.0);
            for (var i = 0; i < points.Length; i++)
            {
                var q = grid.Center(i) - new Vector3D(1.5, 1.5, 1.5) * Radius;
                sum += points[i].Density * (q.X * q.X - (q.Y * q.Y + q.Z * q.Z) / 2);
                mass += points[i].Density;
            }
            return sum / mass;
        }
        var crossings = new List<double>();
        var (before, time) = (Shape(), 0.0);
        while (crossings.Count < 3 && solver.Time < 2 * period)
        {
            solver.Step();
            var now = Shape();
            if (Math.Sign(now) != Math.Sign(before))
                crossings.Add(time + (solver.Time - time) * before / (before - now));
            (before, time) = (now, solver.Time);
        }
        var found = crossings.Count < 3 ? double.NaN : crossings[2] - crossings[0];
        Console.WriteLine($"{across}: period {found:F4} s, theory {period:F4} s, ratio {found / period:F4}, crossings {string.Join(" ", crossings.Select(c => c.ToString("F4")))}");
        Assert.InRange(found / period, 0.95, 1.05);
    }
}
