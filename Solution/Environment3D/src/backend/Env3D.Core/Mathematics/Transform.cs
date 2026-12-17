namespace Env3D.Core.Mathematics;

/// <summary>位置・回転・拡大。拡大は配置時の形状用で、物理は剛体の拡大を扱わない (設計 01 §2.1)。</summary>
public readonly record struct Transform(Vec3d Position, Quatd Rotation, Vec3d Scale)
{
    public static readonly Transform Identity = new(Vec3d.Zero, Quatd.Identity, new Vec3d(1, 1, 1));
    public Vec3d TransformPoint(Vec3d local) => Position + Rotation.Rotate(new Vec3d(local.X * Scale.X, local.Y * Scale.Y, local.Z * Scale.Z));
}
