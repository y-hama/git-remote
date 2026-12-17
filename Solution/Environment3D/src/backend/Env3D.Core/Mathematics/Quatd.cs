namespace Env3D.Core.Mathematics;

/// <summary>回転を表す単位四元数 (倍精度)。W がスカラー部。</summary>
public readonly record struct Quatd(double X, double Y, double Z, double W)
{
    public static readonly Quatd Identity = new(0, 0, 0, 1);

    public static Quatd FromAxisAngle(Vec3d axis, double angle)
    {
        var n = axis.Normalized();
        double s = Math.Sin(angle / 2);
        return new Quatd(n.X * s, n.Y * s, n.Z * s, Math.Cos(angle / 2));
    }

    public static Quatd operator *(Quatd a, Quatd b) => new(
        a.W * b.X + a.X * b.W + a.Y * b.Z - a.Z * b.Y,
        a.W * b.Y - a.X * b.Z + a.Y * b.W + a.Z * b.X,
        a.W * b.Z + a.X * b.Y - a.Y * b.X + a.Z * b.W,
        a.W * b.W - a.X * b.X - a.Y * b.Y - a.Z * b.Z);

    public Quatd Conjugate => new(-X, -Y, -Z, W);
    public double Norm => Math.Sqrt(X * X + Y * Y + Z * Z + W * W);
    public Quatd Normalized() { var n = Norm; return new(X / n, Y / n, Z / n, W / n); }

    /// <summary>ベクトルを回転する。</summary>
    public Vec3d Rotate(Vec3d v)
    {
        var u = new Vec3d(X, Y, Z);
        var t = 2.0 * Vec3d.Cross(u, v);
        return v + W * t + Vec3d.Cross(u, t);
    }

    /// <summary>角速度 omega (ワールド座標) で dt だけ回転させる (厳密な回転を合成)。</summary>
    public Quatd Integrate(Vec3d omega, double dt)
    {
        double w = omega.Length;
        if (w * dt == 0) return this;
        return (FromAxisAngle(omega / w, w * dt) * this).Normalized();
    }

    public Mat3d ToMatrix() => Mat3d.FromQuaternion(this);
}
