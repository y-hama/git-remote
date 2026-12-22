using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>水の中の、変形しない固体（SI 単位）。座標の原点は重心とする。</summary>
/// <param name="distance">表面からの符号付きの距離（外側が正）。引数は物体の座標。</param>
/// <param name="min">形を囲む直方体の角（物体の座標）。</param>
/// <param name="max">その反対側の角。</param>
/// <param name="mass">質量。0 なら動かない。</param>
/// <param name="inertia">重心のまわりの慣性モーメント（物体の座標）。</param>
public sealed class WaterBody(Func<Vector3D, double> distance, Vector3D min, Vector3D max, double mass, Matrix inertia)
{
    public Func<Vector3D, double> Distance { get; } = distance;
    public Vector3D Min { get; } = min;
    public Vector3D Max { get; } = max;
    public double Mass { get; } = mass;
    public Matrix Inertia { get; } = inertia;
    public Vector3D Position { get; set; }
    public QuaternionD Orientation { get; set; } = QuaternionD.Identity;
    public Vector3D Velocity { get; set; }
    public Vector3D Angular { get; set; }
    /// <summary>重力と水のほかに、重心に働く力。</summary>
    public Vector3D Force { get; set; }

    /// <summary>角力積を角速度の変化に直す行列（ワールドの向き）。</summary>
    internal Matrix Softness => Mass == 0 ? default : Inertia.Inverse().Turned(Orientation);

    /// <summary>球。</summary>
    public static WaterBody Ball(double radius, double density)
    {
        var mass = density * 4 / 3 * Math.PI * radius * radius * radius;
        return new(p => p.Length - radius, new(-radius, -radius, -radius), new(radius, radius, radius), mass, new Matrix(1, 1, 1, 0, 0, 0) * (0.4 * mass * radius * radius));
    }

    /// <summary>直方体。</summary>
    /// <param name="half">辺の長さの半分。</param>
    public static WaterBody Box(Vector3D half, double density)
    {
        var mass = density * 8 * half.X * half.Y * half.Z;
        var (a, b, c) = (half.X * half.X, half.Y * half.Y, half.Z * half.Z);
        double Distance(Vector3D p)
        {
            var q = new Vector3D(Math.Abs(p.X) - half.X, Math.Abs(p.Y) - half.Y, Math.Abs(p.Z) - half.Z);
            var outside = new Vector3D(Math.Max(q.X, 0), Math.Max(q.Y, 0), Math.Max(q.Z, 0)).Length;
            return outside + Math.Min(Math.Max(q.X, Math.Max(q.Y, q.Z)), 0);
        }
        return new(Distance, -half, half, mass, new Matrix(b + c, c + a, a + b, 0, 0, 0) * (mass / 3));
    }
}
