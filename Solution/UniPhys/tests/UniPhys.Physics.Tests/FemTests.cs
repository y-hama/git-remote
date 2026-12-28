using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;

namespace UniPhys.Physics.Tests;

/// <summary>材料に固定した網目で解く弾性体（試作）。</summary>
public class FemTests
{
    private const double R = 0.2;
    private static readonly Vector3D Center = new(0.4, 0.5, 0.5);

    /// <summary>ゴムに近い材料（ポアソン比 0.49）の球を大きく潰しても、エネルギーが保たれる。</summary>
    [Theory]
    [InlineData(0.1)]
    [InlineData(1.0)]
    public void A_shaken_rubber_ball_keeps_its_energy(double amplitude)
    {
        using var devices = new ComputeDevices(cpuOnly: true);
        var (points, cells) = Ball(Center, R, 1.0 / 16);
        var material = new ElasticMaterial(1, 9 * 50.0 / 151, 148.0 / 302);
        using var solver = new FemSolver<float, Fp32>(devices.AcceleratorFor(DeviceRole.Physics), points, cells, material,
            p => new Vector3D(p.X - Center.X, -(p.Y - Center.Y) / 2, -(p.Z - Center.Z) / 2) * (amplitude / R));
        var start = solver.Energy();
        for (var k = 0; k < 15; k++)
        {
            solver.RunUntil(0.1 * (k + 1));
            Assert.InRange(solver.Energy() / start, 0.98, 1.02);
        }
    }

    /// <summary>力の働かない物体は、同じ速度で進み、変形しない。</summary>
    [Fact]
    public void A_free_body_moves_without_deforming()
    {
        using var devices = new ComputeDevices(cpuOnly: true);
        var (points, cells) = Ball(Center, R, 1.0 / 16);
        var velocity = new Vector3D(0.3, -0.2, 0.1);
        using var solver = new FemSolver<float, Fp32>(devices.AcceleratorFor(DeviceRole.Physics), points, cells, new ElasticMaterial(1000, 1e6, 0.45), _ => velocity);
        solver.RunUntil(0.5);
        Assert.All(solver.Displacements(), d => Assert.True((d - velocity * 0.5).Length < 1e-4, $"{d}"));
    }

    private static (Vector3D[], int[]) Ball(Vector3D center, double r, double h)
    {
        var k = Math.Max(2, (int)Math.Round(r / h)); var a = 0.5 * r; var layers = Math.Max(1, (int)Math.Round(0.45 * r / h));
        var found = new Dictionary<(long, long, long), int>(); var points = new List<Vector3D>(); var cells = new List<int>();
        int Node(Vector3D p) { var key = ((long)Math.Round(p.X * 1e9), (long)Math.Round(p.Y * 1e9), (long)Math.Round(p.Z * 1e9)); if (!found.TryGetValue(key, out var n)) { found[key] = n = points.Count; points.Add(p + center); } return n; }
        double G(int i) => -a + 2 * a * i / k;
        (int, int, int)[] corner = [(0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0), (0, 0, 1), (1, 0, 1), (1, 1, 1), (0, 1, 1)];
        for (var i = 0; i < k; i++) for (var j = 0; j < k; j++) for (var l = 0; l < k; l++)
            foreach (var (p, q, s) in corner) cells.Add(Node(new(G(i + p), G(j + q), G(l + s))));
        for (var axis = 0; axis < 3; axis++)
        for (var side = -1; side <= 1; side += 2)
        {
            int Point(int i, int j, int t) { var v = new double[3]; v[axis] = side * a; v[(axis + 1) % 3] = G(i); v[(axis + 2) % 3] = G(j); var p = new Vector3D(v[0], v[1], v[2]); return Node(p * (1 - (double)t / layers) + p * (r / p.Length * t / layers)); }
            for (var i = 0; i < k; i++) for (var j = 0; j < k; j++) for (var t = 0; t < layers; t++)
            {
                (int U, int V)[] q = [(i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1)];
                if (side < 0) Array.Reverse(q);
                foreach (var (u, v) in q) cells.Add(Point(u, v, t));
                foreach (var (u, v) in q) cells.Add(Point(u, v, t + 1));
            }
        }
        return ([.. points], [.. cells]);
    }
}
