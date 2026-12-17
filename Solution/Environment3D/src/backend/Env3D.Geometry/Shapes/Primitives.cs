using Env3D.Core.Mathematics;

namespace Env3D.Geometry.Shapes;

/// <summary>中心が原点の球。</summary>
public sealed record SphereShape(double Radius) : IShape
{
    public string Kind => "sphere";
    public Aabb LocalBounds => new(new Vec3d(-Radius, -Radius, -Radius), new Vec3d(Radius, Radius, Radius));

    public bool Intersect(in Ray ray, double tMin, double tMax, out RayHit hit)
    {
        hit = default;
        var o = ray.Origin; var d = ray.Direction;
        if (!Quadratic.SolveRaySphere(o, d, Radius, false, out var t0, out var t1)) return false;
        double t = t0 > tMin && t0 < tMax ? t0 : t1 > tMin && t1 < tMax ? t1 : double.NaN;
        if (double.IsNaN(t)) return false;
        hit = new RayHit(t, ray.At(t).Normalized());
        return true;
    }
}

/// <summary>中心が原点、軸に平行な箱 (半辺長)。</summary>
public sealed record BoxShape(Vec3d HalfExtents) : IShape
{
    public string Kind => "box";
    public Aabb LocalBounds => new(-HalfExtents, HalfExtents);

    public bool Intersect(in Ray ray, double tMin, double tMax, out RayHit hit)
    {
        hit = default;
        double tNear = double.NegativeInfinity, tFar = double.PositiveInfinity;
        int nearAxis = -1, farAxis = -1;
        double nearSign = 0, farSign = 0;
        for (int a = 0; a < 3; a++)
        {
            double o = a == 0 ? ray.Origin.X : a == 1 ? ray.Origin.Y : ray.Origin.Z;
            double d = a == 0 ? ray.Direction.X : a == 1 ? ray.Direction.Y : ray.Direction.Z;
            double h = a == 0 ? HalfExtents.X : a == 1 ? HalfExtents.Y : HalfExtents.Z;
            if (d == 0)
            {
                if (o < -h || o > h) return false;
                continue;
            }
            double t1 = (-h - o) / d, t2 = (h - o) / d;
            double s1 = -1, s2 = 1;
            if (t1 > t2) { (t1, t2) = (t2, t1); (s1, s2) = (s2, s1); }
            if (t1 > tNear) { tNear = t1; nearAxis = a; nearSign = s1; }
            if (t2 < tFar) { tFar = t2; farAxis = a; farSign = s2; }
            if (tNear > tFar) return false;
        }
        if (tNear > tMin && tNear < tMax && nearAxis >= 0) { hit = new RayHit(tNear, AxisNormal(nearAxis, nearSign)); return true; }
        if (tFar > tMin && tFar < tMax && farAxis >= 0) { hit = new RayHit(tFar, AxisNormal(farAxis, farSign)); return true; }
        return false;
    }

    private static Vec3d AxisNormal(int axis, double sign) => axis switch
    {
        0 => new Vec3d(sign, 0, 0),
        1 => new Vec3d(0, sign, 0),
        _ => new Vec3d(0, 0, sign),
    };
}

/// <summary>軸が局所 Y の円柱 (両端にふた)。</summary>
public sealed record CylinderShape(double Radius, double HalfHeight) : IShape
{
    public string Kind => "cylinder";
    public Aabb LocalBounds => new(new Vec3d(-Radius, -HalfHeight, -Radius), new Vec3d(Radius, HalfHeight, Radius));

    public bool Intersect(in Ray ray, double tMin, double tMax, out RayHit hit)
    {
        hit = default;
        var o = ray.Origin; var d = ray.Direction;
        double best = tMax; Vec3d n = default; bool found = false;
        // 側面: x² + z² = r²、|y| ≤ h
        if (Quadratic.SolveRaySphere(o, d, Radius, true, out var t0, out var t1))
        {
            foreach (var t in new[] { t0, t1 })
            {
                if (t <= tMin || t >= best) continue;
                var p = ray.At(t);
                if (Math.Abs(p.Y) > HalfHeight) continue;
                best = t; n = new Vec3d(p.X, 0, p.Z).Normalized(); found = true;
            }
        }
        // ふた: y = ±h、x² + z² ≤ r²
        if (d.Y != 0)
        {
            foreach (var s in new[] { -1.0, 1.0 })
            {
                double t = (s * HalfHeight - o.Y) / d.Y;
                if (t <= tMin || t >= best) continue;
                var p = ray.At(t);
                if (p.X * p.X + p.Z * p.Z > Radius * Radius) continue;
                best = t; n = new Vec3d(0, s, 0); found = true;
            }
        }
        if (found) hit = new RayHit(best, n);
        return found;
    }
}

/// <summary>軸が局所 Y のカプセル (円柱部の半高さ + 両端の半球)。</summary>
public sealed record CapsuleShape(double Radius, double HalfHeight) : IShape
{
    public string Kind => "capsule";
    public Aabb LocalBounds => new(new Vec3d(-Radius, -HalfHeight - Radius, -Radius), new Vec3d(Radius, HalfHeight + Radius, Radius));

    public bool Intersect(in Ray ray, double tMin, double tMax, out RayHit hit)
    {
        hit = default;
        var o = ray.Origin; var d = ray.Direction;
        double best = tMax; Vec3d n = default; bool found = false;
        if (Quadratic.SolveRaySphere(o, d, Radius, true, out var t0, out var t1))
        {
            foreach (var t in new[] { t0, t1 })
            {
                if (t <= tMin || t >= best) continue;
                var p = ray.At(t);
                if (Math.Abs(p.Y) > HalfHeight) continue;
                best = t; n = new Vec3d(p.X, 0, p.Z).Normalized(); found = true;
            }
        }
        foreach (var s in new[] { -1.0, 1.0 })
        {
            var c = new Vec3d(0, s * HalfHeight, 0);
            var oc = o - c;
            if (!Quadratic.SolveRaySphere(oc, d, Radius, false, out var u0, out var u1)) continue;
            foreach (var t in new[] { u0, u1 })
            {
                if (t <= tMin || t >= best) continue;
                var p = ray.At(t);
                if (s * (p.Y - c.Y) < 0) continue;   // 半球の外側 (円柱部の側) は除く
                best = t; n = (p - c).Normalized(); found = true;
            }
        }
        if (found) hit = new RayHit(best, n);
        return found;
    }
}

/// <summary>局所 Y を法線とする無限平面 y = 0 (表は +Y)。両側から当たり、法線は常に +Y。</summary>
public sealed record PlaneShape : IShape
{
    public string Kind => "plane";
    public Aabb LocalBounds => new(new Vec3d(double.NegativeInfinity, 0, double.NegativeInfinity), new Vec3d(double.PositiveInfinity, 0, double.PositiveInfinity));

    public bool Intersect(in Ray ray, double tMin, double tMax, out RayHit hit)
    {
        hit = default;
        if (ray.Direction.Y == 0) return false;
        double t = -ray.Origin.Y / ray.Direction.Y;
        if (t <= tMin || t >= tMax) return false;
        hit = new RayHit(t, new Vec3d(0, 1, 0));
        return true;
    }
}
