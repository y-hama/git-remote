namespace Env3D.Core.Mathematics;

/// <summary>軸に平行な箱 (倍精度)。</summary>
public readonly record struct Aabb(Vec3d Min, Vec3d Max)
{
    public static readonly Aabb Empty = new(new Vec3d(double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity),
                                           new Vec3d(double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity));
    public bool IsEmpty => Min.X > Max.X;
    public Vec3d Center => (Min + Max) * 0.5;
    public Vec3d Size => Max - Min;
    public Aabb Union(Aabb o) => new(new(Math.Min(Min.X, o.Min.X), Math.Min(Min.Y, o.Min.Y), Math.Min(Min.Z, o.Min.Z)),
                                     new(Math.Max(Max.X, o.Max.X), Math.Max(Max.Y, o.Max.Y), Math.Max(Max.Z, o.Max.Z)));
    public Aabb Union(Vec3d p) => Union(new Aabb(p, p));
    public bool Contains(Vec3d p) => p.X >= Min.X && p.X <= Max.X && p.Y >= Min.Y && p.Y <= Max.Y && p.Z >= Min.Z && p.Z <= Max.Z;
    public bool Intersects(Aabb o) => Min.X <= o.Max.X && Max.X >= o.Min.X && Min.Y <= o.Max.Y && Max.Y >= o.Min.Y && Min.Z <= o.Max.Z && Max.Z >= o.Min.Z;
}
