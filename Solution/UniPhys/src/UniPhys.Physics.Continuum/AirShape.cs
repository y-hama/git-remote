using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>
/// 物体1つの、媒質の力に要る形。座標は形の座標（回す前）で、原点は体積の中心（浮力と回転の中心）。
/// 表面の点は <see cref="BatchWater.Surface"/> と同じ。
/// </summary>
public sealed record AirShape(WettedShape<double> Shape, Vector3D Center, (Vector3D Arm, Vector3D Area)[] Panels)
{
    public static AirShape Of(SolidKind kind, Vector3D size, Vector3D centroid, double volume)
    {
        var surface = BatchWater.Surface(kind, size).Select(p => (p.Point - centroid, p.Area)).ToArray();
        var area = surface.Sum(p => p.Area.Length);
        return new(new() { Kind = (int)kind, Size = new(size.X, size.Y, size.Z), Volume = volume, Area = area }, centroid, surface);
    }

    internal static AirShape Of(RigidGeometry shape)
    {
        if (shape.Exact is var (solid, _) && solid.Form.Kind != SolidKind.Sampled)
            return Of(solid.Form.Kind, solid.Form.Size, solid.Center, solid.Volume);
        // 式で表せない形は、慣性が同じ直方体とみなす。
        var (m, i) = (shape.Mass, shape.Inertia);
        double Half(double own, double one, double other) => Math.Sqrt(Math.Max(3 * (one + other - own) / (2 * m), 1e-12));
        var (x, y, z) = (i * Vector3D.UnitX, i * Vector3D.UnitY, i * Vector3D.UnitZ);
        var half = new Vector3D(Half(x.X, y.Y, z.Z), Half(y.Y, z.Z, x.X), Half(z.Z, x.X, y.Y));
        return Of(SolidKind.Box, half, Vector3D.Zero, 8 * half.X * half.Y * half.Z);
    }

    private readonly struct Turned((Vector3D Arm, Vector3D Area)[] panels, QuaternionD turn, WettedShape<double> shape, double re) : IPanels<double>
    {
        public int Count => panels.Length;

        public void Get(int index, out Vec3<double> arm, out Vec3<double> area)
        {
            var (a, n) = panels[index];
            var (at, to) = (turn.Rotate(a), turn.Rotate(n));
            (arm, area) = (new(at.X, at.Y, at.Z), new(to.X, to.Y, to.Z));
        }

        public double Drag(int index)
        {
            var n = panels[index].Area;
            var normal = n * (1 / Math.Max(n.Length, 1e-30));
            return Aerodynamics<double, Fp64>.PanelDrag(shape, new(normal.X, normal.Y, normal.Z), re);
        }
    }

    /// <summary>向き turn の時の、軸の向きを入れた形。</summary>
    public WettedShape<double> Wet(QuaternionD turn)
    {
        static Vec3<double> V(Vector3D v) => new(v.X, v.Y, v.Z);
        return Shape with { AxisX = V(turn.Rotate(Vector3D.UnitX)), AxisY = V(turn.Rotate(Vector3D.UnitY)), AxisZ = V(turn.Rotate(Vector3D.UnitZ)) };
    }

    /// <summary>向き turn の時に受ける力と、体積の中心のまわりのモーメント。velocity は、その中心の、媒質に対する速度。浮力は含まない。</summary>
    public (Vector3D Force, Vector3D Moment) Act(QuaternionD turn, Surroundings<double> around, Vector3D velocity, Vector3D angular)
    {
        var size = Shape.Size;
        // 円柱の抗力の危機を見る、直径を長さにしたレイノルズ数。
        var re = around.Density * velocity.Length * 2 * size.X / Math.Max(around.Viscosity, 1e-30);
        var shaped = Wet(turn);
        Aerodynamics<double, Fp64>.Act(shaped, around, new(velocity.X, velocity.Y, velocity.Z), new(angular.X, angular.Y, angular.Z), new Turned(Panels, turn, shaped, re), out var f, out var m);
        return (new(f.X, f.Y, f.Z), new(m.X, m.Y, m.Z));
    }

    public static MediumData<double> Data(Medium medium, Vector3D low = default, Vector3D high = default) => new()
    {
        Kind = (int)medium.Kind, Temperature = medium.Temperature, Pressure = medium.Pressure, Density = medium.Density, Viscosity = medium.Viscosity,
        Roughness = medium.Roughness, Flow = new(medium.Flow.X, medium.Flow.Y, medium.Flow.Z), Low = new(low.X, low.Y, low.Z), High = new(high.X, high.Y, high.Z),
    };
}
