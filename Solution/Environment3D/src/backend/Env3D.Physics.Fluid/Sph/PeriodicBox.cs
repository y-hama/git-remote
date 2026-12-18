using Env3D.Core.Mathematics;

namespace Env3D.Physics.Fluid.Sph;

/// <summary>周期境界の箱 (Min から Size。X/Y/Z はその向きが周期か)。</summary>
public readonly record struct PeriodicBox(Vec3d Min, Vec3d Size, bool X = true, bool Y = true, bool Z = true)
{
    /// <summary>差 d を最も近い像との差にする。</summary>
    public Vec3d Delta(Vec3d d) => new(
        X ? d.X - Size.X * Math.Round(d.X / Size.X) : d.X,
        Y ? d.Y - Size.Y * Math.Round(d.Y / Size.Y) : d.Y,
        Z ? d.Z - Size.Z * Math.Round(d.Z / Size.Z) : d.Z);

    /// <summary>位置を箱の中へ戻す。</summary>
    public Vec3d Wrap(Vec3d x)
    {
        var r = x - Min;
        return Min + new Vec3d(
            X ? r.X - Size.X * Math.Floor(r.X / Size.X) : r.X,
            Y ? r.Y - Size.Y * Math.Floor(r.Y / Size.Y) : r.Y,
            Z ? r.Z - Size.Z * Math.Floor(r.Z / Size.Z) : r.Z);
    }
}
