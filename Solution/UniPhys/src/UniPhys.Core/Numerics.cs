namespace UniPhys.Core;

public readonly record struct Vector3D(double X, double Y, double Z)
{
    public static readonly Vector3D Zero = new(0, 0, 0);
    public static readonly Vector3D One = new(1, 1, 1);
    public static readonly Vector3D UnitX = new(1, 0, 0);
    public static readonly Vector3D UnitY = new(0, 1, 0);
    public static readonly Vector3D UnitZ = new(0, 0, 1);

    public static Vector3D operator +(Vector3D a, Vector3D b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    public static Vector3D operator -(Vector3D a, Vector3D b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
    public static Vector3D operator -(Vector3D a) => new(-a.X, -a.Y, -a.Z);
    public static Vector3D operator *(Vector3D a, double s) => new(a.X * s, a.Y * s, a.Z * s);
    public static Vector3D operator *(double s, Vector3D a) => a * s;

    public double Length => Math.Sqrt(Dot(this, this));
    public bool IsFinite => double.IsFinite(X) && double.IsFinite(Y) && double.IsFinite(Z);
    public Vector3D Normalized() => this * (1 / Length);

    public static double Dot(Vector3D a, Vector3D b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;
    public static Vector3D Cross(Vector3D a, Vector3D b) =>
        new(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);

    /// <summary>成分ごとの小さい方。</summary>
    public static Vector3D Min(Vector3D a, Vector3D b) => new(Math.Min(a.X, b.X), Math.Min(a.Y, b.Y), Math.Min(a.Z, b.Z));
    /// <summary>成分ごとの大きい方。</summary>
    public static Vector3D Max(Vector3D a, Vector3D b) => new(Math.Max(a.X, b.X), Math.Max(a.Y, b.Y), Math.Max(a.Z, b.Z));
}

public readonly record struct QuaternionD(double X, double Y, double Z, double W)
{
    public static readonly QuaternionD Identity = new(0, 0, 0, 1);

    public double Length => Math.Sqrt(X * X + Y * Y + Z * Z + W * W);
    public bool IsFinite => double.IsFinite(X) && double.IsFinite(Y) && double.IsFinite(Z) && double.IsFinite(W);
    public QuaternionD Conjugate() => new(-X, -Y, -Z, W);

    public QuaternionD Normalized()
    {
        var s = 1 / Length;
        return new(X * s, Y * s, Z * s, W * s);
    }

    public static QuaternionD FromAxisAngle(Vector3D axis, double radians)
    {
        var v = axis.Normalized() * Math.Sin(radians / 2);
        return new(v.X, v.Y, v.Z, Math.Cos(radians / 2));
    }

    /// <summary>X、Y、Z の順にワールド軸まわりで回す角度 [rad] から作る。</summary>
    public static QuaternionD FromEuler(Vector3D e) =>
        FromAxisAngle(Vector3D.UnitZ, e.Z) * FromAxisAngle(Vector3D.UnitY, e.Y) * FromAxisAngle(Vector3D.UnitX, e.X);

    public Vector3D ToEuler()
    {
        var sin = 2 * (W * Y - Z * X);
        // 真上・真下を向くと X と Z の区別が無くなるため、X を 0 とする。
        if (Math.Abs(sin) > 1 - 1e-12)
            return new(0, Math.CopySign(Math.PI / 2, sin), 2 * Math.Atan2(Z, W) is var z && z > Math.PI ? z - 2 * Math.PI : z);
        return new(Math.Atan2(2 * (W * X + Y * Z), 1 - 2 * (X * X + Y * Y)), Math.Asin(sin),
            Math.Atan2(2 * (W * Z + X * Y), 1 - 2 * (Y * Y + Z * Z)));
    }

    /// <summary>b の回転の後に a の回転を行う合成。</summary>
    public static QuaternionD operator *(QuaternionD a, QuaternionD b) => new(
        a.W * b.X + a.X * b.W + a.Y * b.Z - a.Z * b.Y,
        a.W * b.Y - a.X * b.Z + a.Y * b.W + a.Z * b.X,
        a.W * b.Z + a.X * b.Y - a.Y * b.X + a.Z * b.W,
        a.W * b.W - a.X * b.X - a.Y * b.Y - a.Z * b.Z);

    public Vector3D Rotate(Vector3D v)
    {
        var u = new Vector3D(X, Y, Z);
        var t = 2 * Vector3D.Cross(u, v);
        return v + W * t + Vector3D.Cross(u, t);
    }
}

/// <summary>位置と回転。右手系、Z 軸が上。</summary>
public readonly record struct Pose(Vector3D Position, QuaternionD Rotation)
{
    public static readonly Pose Identity = new(Vector3D.Zero, QuaternionD.Identity);

    public bool IsValid => Position.IsFinite && Rotation.IsFinite && Rotation.Length > 1e-9;
    public Vector3D Transform(Vector3D p) => Position + Rotation.Rotate(p);

    /// <summary>親の姿勢 a の中に置かれた姿勢 b をワールド座標で表す。</summary>
    public static Pose operator *(Pose a, Pose b) =>
        new(a.Transform(b.Position), (a.Rotation * b.Rotation).Normalized());

    public Pose Inverse()
    {
        var r = Rotation.Conjugate();
        return new(-r.Rotate(Position), r);
    }
}
