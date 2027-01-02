using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics;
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

    private sealed class Floor(double friction) : IObstacles
    {
        public Vector3D Impulse;
        public IReadOnlyList<ObstacleForm> Forms { get; } = [new(SolidKind.Box, new(2, 2, 0.5), 3, new ContactRule(friction))];
        public ObstacleState State(int index) => new(new Pose(new(0.5, 0.5, -0.4), QuaternionD.Identity), default, default);
        public void Push(int index, Vector3D impulse, Vector3D at, Vector3D turn) => Impulse += impulse;
        public void Advance(double time) { }
    }

    private static FemSolver<float, Fp32> Onto(ComputeDevices devices, Floor floor, double height, Vector3D velocity, Vector3D gravity, double friction, out double mass)
    {
        var (points, cells) = Ball(new(0.5, 0.5, height), R, 1.0 / 24);
        var solver = new FemSolver<float, Fp32>(devices.AcceleratorFor(DeviceRole.Physics), points, cells, new ElasticMaterial(1, 450.0 / 151, 148.0 / 302),
            _ => velocity, gravity, floor, new ContactRule(friction), (new(-1, -1, -1), new(2, 2, 2)));
        mass = solver.Masses().Sum();
        return solver;
    }

    private static double Momentum(FemSolver<float, Fp32> solver, Func<Vector3D, double> along) => solver.Velocities().Zip(solver.Masses(), (v, m) => along(v) * m).Sum();

    /// <summary>床に当たった球は跳ね返り、運動量の変化は床が受けた力積と同じになる。</summary>
    [Fact]
    public void A_ball_bounces_off_the_floor_and_the_floor_takes_the_momentum()
    {
        using var devices = new ComputeDevices(cpuOnly: true);
        var floor = new Floor(0);
        using var solver = Onto(devices, floor, 0.33, new(0, 0, -0.2), default, 0, out var mass);
        var start = solver.Energy();
        solver.RunUntil(1.95);
        Assert.InRange(Momentum(solver, v => v.Z) / mass / 0.2, 0.9, 1.0);
        Assert.InRange(solver.Energy() / start, 0.95, 1.001);
        var change = Momentum(solver, v => v.Z) + mass * 0.2;
        Assert.Equal(change, -floor.Impulse.Z, change * 1e-3);
    }

    /// <summary>摩擦のある床を滑る球は、転がり始める。一様な球では、速さは初めの 5/7 になる。</summary>
    [Fact]
    public void A_sliding_ball_starts_to_roll()
    {
        using var devices = new ComputeDevices(cpuOnly: true);
        using var solver = Onto(devices, new Floor(0.5), 0.3, new(0.3, 0, 0), new(0, 0, -1), 0.5, out var mass);
        solver.RunUntil(1.0);
        Assert.InRange(Momentum(solver, v => v.X) / mass, 0.3 * 5 / 7 * 0.9, 0.3 * 5 / 7 * 1.03);
    }

    /// <summary>形（表面までの距離と向き）から作った網目は、体積がほぼ合い、揺らしてもエネルギーが保たれる。</summary>
    [Fact]
    public void A_mesh_made_from_a_shape_has_its_volume_and_keeps_its_energy()
    {
        static (double, Vector3D) Ring(Vector3D p)
        {
            var q = Math.Sqrt(p.X * p.X + p.Y * p.Y);
            var tube = new Vector3D(p.X, p.Y, 0) * ((q - 0.15) / Math.Max(q, 1e-9)) + new Vector3D(0, 0, p.Z);
            return (tube.Length - 0.06, tube * (1 / Math.Max(tube.Length, 1e-9)));
        }
        var mesh = FemMesh.From(Ring, new(-0.21, -0.21, -0.06), new(0.21, 0.21, 0.06), 0.033);
        Assert.InRange(mesh.Volume() / (2 * Math.PI * Math.PI * 0.15 * 0.0036), 0.97, 1.03);
        using var devices = new ComputeDevices(cpuOnly: true);
        using var solver = new FemSolver<float, Fp32>(devices.AcceleratorFor(DeviceRole.Physics), mesh.Points, mesh.Cells, new ElasticMaterial(1, 450.0 / 151, 148.0 / 302),
            p => new Vector3D(p.X, -p.Y / 2, -p.Z / 2) * 2);
        var start = solver.Energy();
        solver.RunUntil(0.5);
        Assert.InRange(solver.Energy() / start, 0.98, 1.02);
    }

    /// <summary>丸い形の網目は、表面の節点がすべて形の表面に乗る。出入りがあると、接触の固さが大きくずれる。</summary>
    [Theory]
    [InlineData(8)]
    [InlineData(12)]
    public void The_surface_of_a_round_mesh_lies_on_the_shape(int cells)
    {
        var h = R / cells;
        var mesh = FemMesh.From(p => (p.Length - R, p * (1 / Math.Max(p.Length, 1e-9))), new(-R, -R, -R), new(R, R, R), h);
        Assert.All(new FemSkin(mesh.Cells).Nodes, n => Assert.InRange(mesh.Points[n].Length - R, -1e-6, 1e-6));
    }

    /// <summary>水に沈めた球の動き出しの加速度は、広い水の中の理論 (ρ水 − ρ球) g / (ρ球 + ρ水/2) に近い。軽い球は浮き、重い球は沈む。</summary>
    [Theory]
    [InlineData(400.0)]
    [InlineData(1600.0)]
    public void A_ball_in_water_starts_to_move_with_buoyancy_and_added_mass(double density)
    {
        using var devices = new ComputeDevices(cpuOnly: true);
        var accelerator = devices.AcceleratorFor(DeviceRole.Physics);
        const double radius = 0.05, width = 0.4;
        var center = new Vector3D(0.2, 0.2, 0.17);
        var h = width / 32;
        var mesh = FemMesh.From(p => ((p - center).Length - radius, (p - center) * (1 / Math.Max((p - center).Length, 1e-9))),
            center - new Vector3D(radius, radius, radius), center + new Vector3D(radius, radius, radius), h);
        var gravity = new Vector3D(0, 0, -9.80665);
        using var solver = new FemSolver<float, Fp32>(accelerator, mesh.Points, mesh.Cells, new ElasticMaterial(density, 4e5, 0.4), _ => default, gravity) { PieceSize = h };
        var grid = new FluidGrid(32, 32, 32, h, FluidEdge.Wall, FluidEdge.Wall, FluidEdge.Wall);
        using var water = new WaterSolver<float, Fp32>(accelerator, grid, FluidMaterial.Water with { Viscosity = 0 }, p => p.Z < 0.3 && (p - center).Length > radius ? 1 : 0, _ => default, gravity, longest: 0.002, soft: solver);
        var mass = solver.Masses();
        double Rise() => solver.Velocities().Zip(mass, (v, m) => v.Z * m).Sum() / mass.Sum();
        water.RunUntil(0.01);
        var before = Rise();
        water.RunUntil(0.05);
        var theory = (998.2 - density) / (density + 998.2 / 2) * 9.80665;
        Assert.InRange((Rise() - before) / 0.04 / theory, 0.9, 1.1);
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
