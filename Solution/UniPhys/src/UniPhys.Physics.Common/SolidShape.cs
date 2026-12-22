using System.Collections.Immutable;
using UniPhys.Core;

namespace UniPhys.Physics;

/// <summary>輪郭の線の種類。</summary>
public enum RimKind { Point, Line, Circle }

/// <summary>
/// 形の輪郭を作る線。t は 0〜1。線の上の点を中心とする半径 Radius(t) の球は、形の内側に収まって表面に接する。
/// 稜線や縁の円では半径が 0、球の中心や円柱の軸では 0 より大きい。
/// </summary>
public sealed record Rim(RimKind Kind, Func<double, Vector3D> At, Func<double, double> Radius)
{
    public static Rim Point(Vector3D p, double radius) => new(RimKind.Point, _ => p, _ => radius);
    public static Rim Line(Vector3D a, Vector3D b, double from = 0, double to = 0) => new(RimKind.Line, t => a + (b - a) * t, t => from + (to - from) * t);
    public static Rim Circle(double z, double r, double radius = 0) => new(RimKind.Circle, t => new(r * Math.Cos(2 * Math.PI * t), r * Math.Sin(2 * Math.PI * t), z), _ => radius);
}

/// <summary>
/// 式で厳密に表せる形。剛体の接触で、角や縁の位置を格子の幅でぼかさないために使う。座標は形の中心を原点とする。
/// </summary>
/// <param name="Look">表面までの符号付きの距離（外側が正）と、外向きの単位法線。</param>
/// <param name="Reach">向き n について、形の中での n·p の最大値。</param>
/// <param name="Center">重心。</param>
/// <param name="Inertia">重心のまわりの慣性モーメント ÷ 質量。</param>
/// <param name="Faces">平らな面の外向きの法線。</param>
/// <param name="Scale">最も薄い所の厚さの半分。</param>
/// <param name="Radius">原点を中心として形を囲む球の半径。</param>
public sealed record SolidShape(Func<Vector3D, (double Distance, Vector3D Normal)> Look, Func<Vector3D, double> Reach, ImmutableArray<Rim> Rims, ImmutableArray<Vector3D> Faces,
    bool Convex, double Volume, Vector3D Center, Matrix Inertia, double Scale, double Radius)
{
    /// <summary>カーネルで同じ形を表すための、種類と大きさ（ObstacleForm と同じ決まり）。</summary>
    public (SolidKind Kind, Vector3D Size) Form { get; private init; }

    private static Matrix Diagonal(double x, double y, double z) => new(x, y, z, 0, 0, 0);

    public static SolidShape Sphere(double r) => new(p => p.Length is > 0 and var d ? (d - r, p * (1 / d)) : (-r, Vector3D.UnitZ), n => r * n.Length,
        [Rim.Point(Vector3D.Zero, r)], [], true, 4 * Math.PI / 3 * r * r * r, Vector3D.Zero, Diagonal(0.4 * r * r, 0.4 * r * r, 0.4 * r * r), r, r) { Form = (SolidKind.Sphere, new(r, 0, 0)) };

    public static SolidShape Box(Vector3D half)
    {
        var (a, b, c) = (half.X, half.Y, half.Z);
        (double, Vector3D) Look(Vector3D p)
        {
            double x = Math.Abs(p.X) - a, y = Math.Abs(p.Y) - b, z = Math.Abs(p.Z) - c;
            Vector3D Sign(double u, double v, double w) => new(Math.CopySign(u, p.X), Math.CopySign(v, p.Y), Math.CopySign(w, p.Z));
            if (x <= 0 && y <= 0 && z <= 0)
                return x >= y && x >= z ? (x, Sign(1, 0, 0)) : y >= z ? (y, Sign(0, 1, 0)) : (z, Sign(0, 0, 1));
            var outside = new Vector3D(Math.Max(x, 0), Math.Max(y, 0), Math.Max(z, 0));
            var d = outside.Length;
            return (d, Sign(outside.X / d, outside.Y / d, outside.Z / d));
        }
        var rims = ImmutableArray.CreateBuilder<Rim>();
        for (var i = 0; i < 4; i++)
        {
            var (u, v) = (i % 2 * 2 - 1, i / 2 * 2 - 1);
            rims.Add(Rim.Line(new(-a, u * b, v * c), new(a, u * b, v * c)));
            rims.Add(Rim.Line(new(u * a, -b, v * c), new(u * a, b, v * c)));
            rims.Add(Rim.Line(new(u * a, v * b, -c), new(u * a, v * b, c)));
        }
        return new(Look, n => Math.Abs(n.X) * a + Math.Abs(n.Y) * b + Math.Abs(n.Z) * c, rims.ToImmutable(),
            [Vector3D.UnitX, -Vector3D.UnitX, Vector3D.UnitY, -Vector3D.UnitY, Vector3D.UnitZ, -Vector3D.UnitZ], true, 8 * a * b * c, Vector3D.Zero,
            Diagonal((b * b + c * c) / 3, (c * c + a * a) / 3, (a * a + b * b) / 3), Math.Min(a, Math.Min(b, c)), half.Length) { Form = (SolidKind.Box, half) };
    }

    /// <param name="h">高さの半分。軸は Z。</param>
    public static SolidShape Cylinder(double r, double h) => new(p =>
        {
            var (q, side) = Side(p);
            double x = q - r, z = Math.Abs(p.Z) - h, up = Math.CopySign(1, p.Z);
            if (x <= 0 && z <= 0)
                return x >= z ? (x, side) : (z, new(0, 0, up));
            var (u, w) = (Math.Max(x, 0), Math.Max(z, 0));
            var d = Math.Sqrt(u * u + w * w);
            return (d, side * (u / d) + new Vector3D(0, 0, up * w / d));
        },
        n => r * Math.Sqrt(n.X * n.X + n.Y * n.Y) + h * Math.Abs(n.Z), [Rim.Circle(-h, r), Rim.Circle(h, r), Rim.Line(new(0, 0, -h), new(0, 0, h), r, r)], [Vector3D.UnitZ, -Vector3D.UnitZ], true,
        2 * Math.PI * r * r * h, Vector3D.Zero, Diagonal(r * r / 4 + h * h / 3, r * r / 4 + h * h / 3, r * r / 2), Math.Min(r, h), Math.Sqrt(r * r + h * h)) { Form = (SolidKind.Cylinder, new(r, h, 0)) };

    /// <param name="h">高さの半分。頂点が +Z、底が −Z にある。</param>
    public static SolidShape Cone(double r, double h)
    {
        var slant = Math.Sqrt(r * r + 4 * h * h);
        // 側面の法線は (半径方向, Z) = (cos, sin)。
        var (cos, sin) = (2 * h / slant, r / slant);
        (double, Vector3D) Look(Vector3D p)
        {
            var (q, side) = Side(p);
            var below = -h - p.Z;
            var off = q * cos + (p.Z - h) * sin;
            if (below <= 0 && off <= 0)
                return below >= off ? (below, new(0, 0, -1)) : (off, side * cos + new Vector3D(0, 0, sin));
            // 底の円と側面のうち、近い方の点からの距離。
            var x = Math.Min(q, r);
            var (bx, bz) = (q - x, p.Z + h);
            var t = Math.Clamp((r - q) * sin + (p.Z + h) * cos, 0, slant);
            var (sx, sz) = (q - (r - t * sin), p.Z - (-h + t * cos));
            var (base2, side2) = (bx * bx + bz * bz, sx * sx + sz * sz);
            var (dx, dz) = below > 0 && base2 <= side2 ? (bx, bz) : (sx, sz);
            var d = Math.Sqrt(dx * dx + dz * dz);
            return d > 0 ? (d, side * (dx / d) + new Vector3D(0, 0, dz / d)) : (0, side * cos + new Vector3D(0, 0, sin));
        }
        // 軸の上の点から側面までの距離。底に触れる球より下では、球が底から出る。
        var low = -h + 2 * h * sin / (1 + sin);
        return new(Look, n => Math.Max(h * n.Z, r * Math.Sqrt(n.X * n.X + n.Y * n.Y) - h * n.Z),
            [Rim.Circle(-h, r), Rim.Point(new(0, 0, h), 0), Rim.Line(new(0, 0, low), new(0, 0, h), (h - low) * sin, 0)], [-Vector3D.UnitZ], true,
            2 * Math.PI / 3 * r * r * h, new(0, 0, -h / 2), Diagonal(0.15 * r * r + 0.15 * h * h, 0.15 * r * r + 0.15 * h * h, 0.3 * r * r),
            Math.Min(r, h), Math.Sqrt(r * r + h * h)) { Form = (SolidKind.Cone, new(r, h, 0)) };
    }

    public static SolidShape Torus(double major, double minor) => new(p =>
        {
            var (q, side) = Side(p);
            var (x, z) = (q - major, p.Z);
            var d = Math.Sqrt(x * x + z * z);
            return d > 0 ? (d - minor, side * (x / d) + new Vector3D(0, 0, z / d)) : (-minor, new(0, 0, 1));
        },
        n => major * Math.Sqrt(n.X * n.X + n.Y * n.Y) + minor * n.Length, [Rim.Circle(0, major, minor)], [], false, 2 * Math.PI * Math.PI * major * minor * minor, Vector3D.Zero,
        Diagonal(major * major / 2 + 0.625 * minor * minor, major * major / 2 + 0.625 * minor * minor, major * major + 0.75 * minor * minor), minor, major + minor) { Form = (SolidKind.Torus, new(major, minor, 0)) };

    /// <summary>Z 軸からの距離と、軸から離れる向き。</summary>
    private static (double, Vector3D) Side(Vector3D p)
    {
        var q = Math.Sqrt(p.X * p.X + p.Y * p.Y);
        return (q, q > 0 ? new(p.X / q, p.Y / q, 0) : Vector3D.UnitX);
    }
}
