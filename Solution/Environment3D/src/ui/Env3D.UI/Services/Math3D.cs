namespace Env3D.UI.Services;

/// <summary>3 次元ベクトル (倍精度)。</summary>
public readonly record struct V3(double X, double Y, double Z)
{
    public static V3 operator +(V3 a, V3 b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    public static V3 operator -(V3 a, V3 b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
    public static V3 operator *(V3 a, double s) => new(a.X * s, a.Y * s, a.Z * s);
    public double Dot(V3 b) => X * b.X + Y * b.Y + Z * b.Z;
    public V3 Cross(V3 b) => new(Y * b.Z - Z * b.Y, Z * b.X - X * b.Z, X * b.Y - Y * b.X);
    public double Length => Math.Sqrt(Dot(this));
    public V3 Norm() { var l = Length; return l > 0 ? this * (1 / l) : new V3(0, 0, 0); }
    public double[] ToArray() => [X, Y, Z];
    public static V3 From(IReadOnlyList<double> a) => new(a[0], a[1], a[2]);
    public double this[int i] => i == 0 ? X : i == 1 ? Y : Z;
}

/// <summary>四元数 (x, y, z, w)。</summary>
public readonly record struct Q4(double X, double Y, double Z, double W)
{
    public static readonly Q4 Identity = new(0, 0, 0, 1);
    public static Q4 From(IReadOnlyList<double> a) => new(a[0], a[1], a[2], a[3]);
    public double[] ToArray() => [X, Y, Z, W];
    public static Q4 operator *(Q4 a, Q4 b) => new(
        a.W * b.X + a.X * b.W + a.Y * b.Z - a.Z * b.Y,
        a.W * b.Y - a.X * b.Z + a.Y * b.W + a.Z * b.X,
        a.W * b.Z + a.X * b.Y - a.Y * b.X + a.Z * b.W,
        a.W * b.W - a.X * b.X - a.Y * b.Y - a.Z * b.Z);
    public Q4 Conj() => new(-X, -Y, -Z, W);
    public Q4 Normalized() { var l = Math.Sqrt(X * X + Y * Y + Z * Z + W * W); return l > 0 ? new(X / l, Y / l, Z / l, W / l) : Identity; }
    public static Q4 Axis(V3 axis, double angle) { var s = Math.Sin(angle / 2); var n = axis.Norm(); return new(n.X * s, n.Y * s, n.Z * s, Math.Cos(angle / 2)); }
    public V3 Rotate(V3 v) { var p = this * new Q4(v.X, v.Y, v.Z, 0) * Conj(); return new(p.X, p.Y, p.Z); }
}

/// <summary>カメラの状態 (設計 02 §4)。向きはヨーとピッチ。前方 -Z、上 +Y、右 +X。</summary>
public sealed record Camera(V3 Position, double Yaw, double Pitch, double FovYDeg, double Distance)
{
    public const double MaxPitch = Math.PI / 2 - 1e-3;
    public const double MinDistance = 1e-12, MaxDistance = 1e22;
    private static double Clamp(double x, double lo, double hi) => Math.Min(hi, Math.Max(lo, x));

    public V3 Forward { get { var cp = Math.Cos(Pitch); return new(-Math.Sin(Yaw) * cp, Math.Sin(Pitch), -Math.Cos(Yaw) * cp); } }
    public V3 Right => new(Math.Cos(Yaw), 0, -Math.Sin(Yaw));
    public V3 Up => Right.Cross(Forward);
    public V3 Pivot => Position + Forward * Distance;

    public Q4 Rotation
    {
        get
        {
            double cy = Math.Cos(Yaw / 2), sy = Math.Sin(Yaw / 2), cp = Math.Cos(Pitch / 2), sp = Math.Sin(Pitch / 2);
            return new(cy * sp, sy * cp, -sy * sp, cy * cp);
        }
    }

    public static Camera FromPose(V3 position, Q4 q, double fovYDeg, double distance)
    {
        var fx = -(2 * (q.X * q.Z + q.W * q.Y));
        var fy = -(2 * (q.Y * q.Z - q.W * q.X));
        var fz = -(1 - 2 * (q.X * q.X + q.Y * q.Y));
        return new Camera(position, Math.Atan2(-fx, -fz), Clamp(Math.Asin(Clamp(fy, -1, 1)), -MaxPitch, MaxPitch), fovYDeg, Clamp(distance, MinDistance, MaxDistance));
    }

    /// <summary>画面上の点 (u, v は 0〜1、左上が原点) を通る光線の方向。</summary>
    public V3 RayDirection(double u, double v, double aspect)
    {
        var tan = Math.Tan(FovYDeg * Math.PI / 360);
        var sx = (u * 2 - 1) * tan * aspect;
        var sy = (1 - v * 2) * tan;
        return (Forward + Right * sx + Up * sy).Norm();
    }

    /// <summary>世界の点の画面座標 (u, v)。カメラの後ろなら null。</summary>
    public (double U, double V)? Project(V3 p, double aspect)
    {
        var d = p - Position;
        var z = d.Dot(Forward);
        if (z <= 0) return null;
        var tan = Math.Tan(FovYDeg * Math.PI / 360);
        return ((d.Dot(Right) / z / (tan * aspect) + 1) / 2, (1 - d.Dot(Up) / z / tan) / 2);
    }
}
