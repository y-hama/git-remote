using Env3D.Core.Ids;
using Env3D.Core.Mathematics;

namespace Env3D.Geometry.Shapes;

/// <summary>
/// 世界に置いた形状 (形状 + 配置)。拡大は配置中の調整用で、局所座標へ光線を変換して扱う (設計 03 §1)。
/// </summary>
public sealed class ShapeInstance(EntityId entity, IShape shape, Transform transform)
{
    public EntityId Entity { get; } = entity;
    public IShape Shape { get; } = shape;
    public Transform Transform { get; } = transform;

    /// <summary>世界座標の光線との交差。t は世界の光線のパラメータ、法線は世界座標 (正規化済み)。</summary>
    public bool Intersect(in Ray worldRay, double tMin, double tMax, out RayHit hit)
    {
        var tr = Transform;
        var inv = tr.Rotation.Conjugate;
        var s = tr.Scale;
        var o = inv.Rotate(worldRay.Origin - tr.Position);
        var d = inv.Rotate(worldRay.Direction);
        var local = new Ray(new Vec3d(o.X / s.X, o.Y / s.Y, o.Z / s.Z), new Vec3d(d.X / s.X, d.Y / s.Y, d.Z / s.Z));
        if (!Shape.Intersect(local, tMin, tMax, out var lh)) { hit = default; return false; }
        // 法線は拡大の逆転置で変換する
        var nl = new Vec3d(lh.Normal.X / s.X, lh.Normal.Y / s.Y, lh.Normal.Z / s.Z);
        hit = new RayHit(lh.T, tr.Rotation.Rotate(nl).Normalized());
        return true;
    }

    /// <summary>世界座標の外接箱。</summary>
    public Aabb WorldBounds
    {
        get
        {
            var b = Shape.LocalBounds;
            if (double.IsInfinity(b.Min.X) || double.IsInfinity(b.Max.X) || double.IsInfinity(b.Min.Z))
                return new Aabb(new Vec3d(double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity),
                                new Vec3d(double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity));
            var r = Aabb.Empty;
            for (int i = 0; i < 8; i++)
            {
                var c = new Vec3d((i & 1) == 0 ? b.Min.X : b.Max.X, (i & 2) == 0 ? b.Min.Y : b.Max.Y, (i & 4) == 0 ? b.Min.Z : b.Max.Z);
                r = r.Union(Transform.TransformPoint(c));
            }
            return r;
        }
    }
}

/// <summary>光線と世界の形状の集まり。S03 は総当たり (BVH は S04)。</summary>
public static class RayQuery
{
    /// <summary>最も近い交点の形状を返す (なければ null)。同じ距離なら EntityId の小さい方 (決定的)。</summary>
    public static (ShapeInstance Instance, RayHit Hit)? Closest(IEnumerable<ShapeInstance> instances, in Ray ray, double tMin = 1e-12, double tMax = double.PositiveInfinity)
    {
        ShapeInstance? best = null; RayHit bestHit = default; double bestT = tMax;
        // EntityId の順に調べ、より近いもの (t が厳密に小さいもの) だけで置き換える
        foreach (var inst in instances.OrderBy(i => i.Entity.Value))
        {
            if (inst.Intersect(ray, tMin, bestT, out var h)) { best = inst; bestHit = h; bestT = h.T; }
        }
        return best is null ? null : (best, bestHit);
    }

    /// <summary>
    /// BVH (LBVH) を使う版。結果は Closest (総当たり) と同じ: 最も近いもの、同じ距離なら EntityId の小さい方。
    /// bvh は instances の世界の境界箱から作ったもの (Lbvh.Build(instances.Select(i => i.WorldBounds)))。
    /// </summary>
    public static (ShapeInstance Instance, RayHit Hit)? Closest(IReadOnlyList<ShapeInstance> instances, Bvh.Lbvh bvh, in Ray ray,
        double tMin = 1e-12, double tMax = double.PositiveInfinity)
    {
        ShapeInstance? best = null; RayHit bestHit = default; double bestT = tMax;
        var r = ray;
        bvh.Traverse(ray, tMax, (item, _) =>
        {
            var inst = instances[item];
            // 同じ距離の候補も比べるため、上限を 1 ulp 広げて調べる
            double limit = best is null ? bestT : Math.BitIncrement(bestT);
            if (inst.Intersect(r, tMin, limit, out var h) &&
                (h.T < bestT || (h.T == bestT && best is not null && inst.Entity.Value < best.Entity.Value)))
            {
                best = inst; bestHit = h; bestT = h.T;
            }
            return bestT;
        });
        return best is null ? null : (best, bestHit);
    }
}
