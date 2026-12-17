namespace Env3D.Core.Mathematics;

/// <summary>3 次元ベクトル (単精度)。描画用 (カメラ中心座標に変換してから使う)。</summary>
public readonly record struct Vec3f(float X, float Y, float Z)
{
    public static readonly Vec3f Zero = new(0, 0, 0);
    public static Vec3f operator +(Vec3f a, Vec3f b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    public static Vec3f operator -(Vec3f a, Vec3f b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
    public static Vec3f operator -(Vec3f a) => new(-a.X, -a.Y, -a.Z);
    public static Vec3f operator *(Vec3f a, float s) => new(a.X * s, a.Y * s, a.Z * s);
    public static Vec3f operator *(float s, Vec3f a) => new(a.X * s, a.Y * s, a.Z * s);
    public static Vec3f operator /(Vec3f a, float s) => new(a.X / s, a.Y / s, a.Z / s);
    public static float Dot(Vec3f a, Vec3f b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;
    public static Vec3f Cross(Vec3f a, Vec3f b) => new(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);
    public float Length => MathF.Sqrt(Dot(this, this));
    public Vec3f Normalized() { var l = Length; return l > 0 ? this / l : Zero; }
    public Vec3d ToDouble() => new(X, Y, Z);

    /// <summary>倍精度の点を、倍精度のカメラ位置を引いてから単精度にする (要件 §2.1)。</summary>
    public static Vec3f CameraRelative(Vec3d point, Vec3d camera) => (point - camera).ToSingle();
}
