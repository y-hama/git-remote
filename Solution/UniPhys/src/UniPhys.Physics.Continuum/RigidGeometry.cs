using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>変形しない物体の形と質量。座標は変形していない時の位置。</summary>
internal abstract class RigidGeometry
{
    /// <summary>触れているかを判断する基準の長さ。</summary>
    public abstract double Scale { get; }
    /// <summary>物体を囲む球の中心と半径。</summary>
    public abstract Vector3D Center { get; }
    public abstract double Radius { get; }
    public abstract double Mass { get; }
    public abstract Vector3D MassCenter { get; }
    /// <summary>重心のまわりの慣性モーメント。</summary>
    public abstract Matrix Inertia { get; }
    /// <summary>式で表した形。無ければ null。</summary>
    public virtual (SolidShape Shape, Pose Pose)? Exact => null;
    /// <summary>距離を、表面の三角形から求める形か。</summary>
    public virtual bool Faceted => false;
    /// <summary>式で表せない形と触れる時に調べる、表面の点。</summary>
    public abstract IReadOnlyList<SurfacePoint> Surface { get; }

    /// <summary>表面からの符号付きの距離（外側が正）と、外向きの単位法線。遠くて分からない時の法線は 0。</summary>
    public abstract (double Distance, Vector3D Normal) Look(Vector3D p);
    /// <summary>初めの速度の場が持つ運動量と、origin のまわりの角運動量。</summary>
    public abstract (Vector3D Momentum, Vector3D Spin) Motion(Func<Vector3D, Vector3D> velocity, Vector3D origin);
    public abstract IEnumerable<(Vector3D Position, double Mass, double Volume)> Pieces { get; }

    public static RigidGeometry Of(ContinuumBody body, double cellSize) => body.Exact is null ? new RigidShape(body, cellSize) : new ExactGeometry(body);

    /// <summary>速度の場の、p のまわりの回転（角速度）。</summary>
    protected static Vector3D TurnAt(Func<Vector3D, Vector3D> velocity, Vector3D p, double d)
    {
        Vector3D Slope(Vector3D axis) => (velocity(p + axis * d) - velocity(p - axis * d)) * (0.5 / d);
        var (x, y, z) = (Slope(Vector3D.UnitX), Slope(Vector3D.UnitY), Slope(Vector3D.UnitZ));
        return new Vector3D(y.Z - z.Y, z.X - x.Z, x.Y - y.X) * 0.5;
    }
}

/// <summary>式で厳密に表した形。初めの速度の場は、剛体の運動であるとする。</summary>
internal sealed class ExactGeometry : RigidGeometry
{
    private readonly SolidShape shape;
    private readonly Pose pose, inverse;
    private readonly double density;
    private readonly Lazy<List<SurfacePoint>> surface;

    public ExactGeometry(ContinuumBody body)
    {
        (shape, pose) = body.Exact!.Value;
        (inverse, density) = (pose.Inverse(), body.Material.Density);
        MassCenter = pose.Transform(shape.Center);
        Inertia = (shape.Inertia * Mass).Turned(pose.Rotation);
        surface = new(Sample);
    }

    public override double Scale => shape.Scale;
    public override Vector3D Center => pose.Position;
    public override double Radius => shape.Radius;
    public override double Mass => density * shape.Volume;
    public override Vector3D MassCenter { get; }
    public override Matrix Inertia { get; }
    public override (SolidShape Shape, Pose Pose)? Exact => (shape, pose);
    public override IReadOnlyList<SurfacePoint> Surface => surface.Value;
    public override IEnumerable<(Vector3D Position, double Mass, double Volume)> Pieces => [(MassCenter, Mass, shape.Volume)];

    public override (double Distance, Vector3D Normal) Look(Vector3D p)
    {
        var (d, n) = shape.Look(inverse.Transform(p));
        return (d, pose.Rotation.Rotate(n));
    }

    public override (Vector3D Momentum, Vector3D Spin) Motion(Func<Vector3D, Vector3D> velocity, Vector3D origin)
    {
        var momentum = velocity(MassCenter) * Mass;
        return (momentum, Vector3D.Cross(MassCenter - origin, momentum) + Inertia * TurnAt(velocity, MassCenter, shape.Scale));
    }

    /// <summary>輪郭の線の上の点。中が平らな面は、相手の表面の点の側から調べる。</summary>
    private List<SurfacePoint> Sample()
    {
        var found = new List<SurfacePoint>();
        void Add(Vector3D local, Vector3D normal) => found.Add(new(pose.Transform(local), pose.Rotation.Rotate(normal), shape.Scale * shape.Scale));
        foreach (var rim in shape.Rims)
        {
            var n = rim.Kind switch { RimKind.Point => 1, RimKind.Line => 16, _ => 48 };
            for (var i = 0; i <= (rim.Kind == RimKind.Line ? n : n - 1); i++)
            {
                var (at, r) = (rim.At((double)i / n), rim.Radius((double)i / n));
                if (r == 0)
                {
                    Add(at, shape.Look(at * 1.001).Normal);
                    continue;
                }
                // 線を囲む球の表面のうち、形の表面にあたる点。
                const int directions = 200;
                for (var k = 0; k < directions; k++)
                {
                    var z = 1 - (2 * k + 1.0) / directions;
                    var (q, a) = (Math.Sqrt(1 - z * z), k * 2.399963229728653);
                    var out3 = new Vector3D(q * Math.Cos(a), q * Math.Sin(a), z);
                    var (d, normal) = shape.Look(at + out3 * r);
                    if (d > -0.05 * shape.Scale)
                        Add(at + out3 * r - normal * d, normal);
                }
            }
        }
        return found;
    }
}
