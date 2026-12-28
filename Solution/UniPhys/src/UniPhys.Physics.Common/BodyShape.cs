using UniPhys.Core;

namespace UniPhys.Physics;

/// <summary>シーンの物体の形。ワールド座標の点が内側にあるかで表す。</summary>
/// <param name="Min">物体を囲む直方体の角。</param>
/// <param name="Max">物体を囲む直方体の、反対側の角。</param>
/// <param name="Center">一様に満たした時の重心。</param>
/// <param name="HalfThickness">最も薄い所の厚さの半分。格子の幅を決めるのに使う。</param>
/// <param name="Exact">形を厳密に表す式と、その置き方。式が無い形（メッシュ、つぶれた球など）では null。</param>
public sealed record BodyShape(Func<Vector3D, bool> Contains, Vector3D Min, Vector3D Max, Vector3D Center, double HalfThickness, (SolidShape Shape, Pose Pose)? Exact = null)
{
    /// <summary>メッシュの形の、ワールド座標の三角形。式やほかの形では null。</summary>
    public Mesh? Faces { get; init; }

    /// <param name="meshes">メッシュのファイル名から、読み込み済みのメッシュを返す。</param>
    /// <returns>形の特性が無いか、メッシュが選ばれていなければ null。</returns>
    public static BodyShape? Of(SceneObject node, Pose world, Func<string, Mesh?> meshes)
    {
        if (node.Trait(TraitKeys.Shape) is not { } shape)
            return null;
        // 内側かどうかは、拡縮も含めて「単位形状」の座標に戻して調べる。単位形状は描画（ShapeData）と同じ。
        Func<Vector3D, bool> unit;
        Vector3D half;
        var (middle, thin) = (Vector3D.Zero, 1.0);
        var round = false;
        switch (shape.Text("kind"))
        {
            case "sphere":
                (unit, half, round) = (p => Vector3D.Dot(p, p) < 1, Vector3D.One * shape.Real("radius"), true);
                break;
            case "box":
                (unit, half) = (p => Math.Abs(p.X) < 1 && Math.Abs(p.Y) < 1 && Math.Abs(p.Z) < 1, shape.Vector("size") * 0.5);
                break;
            case "cylinder":
                (unit, half) = (p => p.X * p.X + p.Y * p.Y < 1 && Math.Abs(p.Z) < 1, new(shape.Real("radius"), shape.Real("radius"), shape.Real("height") / 2));
                break;
            case "cone":
                (unit, half) = (p => Math.Abs(p.Z) < 1 && p.X * p.X + p.Y * p.Y < (1 - p.Z) * (1 - p.Z) / 4, new(shape.Real("radius"), shape.Real("radius"), shape.Real("height") / 2));
                middle = new(0, 0, -0.5);
                break;
            case "cord":
                (unit, half) = (p => Math.Abs(p.X) < 1 && p.Y * p.Y + p.Z * p.Z < 1, new(shape.Real("length") / 2, shape.Real("radius"), shape.Real("radius")));
                break;
            case "torus":
                var tube = shape.Real("minorRadius") / shape.Real("majorRadius");
                unit = p =>
                {
                    var q = Math.Sqrt(p.X * p.X + p.Y * p.Y) - 1;
                    return q * q + p.Z * p.Z < tube * tube;
                };
                (half, thin) = (Vector3D.One * shape.Real("majorRadius"), tube);
                break;
            default:
                if (meshes(shape.Text("file")) is not { } mesh)
                    return null;
                var inside = new MeshInterior(mesh);
                var size = inside.Max - inside.Min;
                var thinnest = Math.Min(size.X * node.Scale.X, Math.Min(size.Y * node.Scale.Y, size.Z * node.Scale.Z)) / 2;
                var s = node.Scale;
                // 裏返す拡縮では、三角形の向きも返して、外向きを保つ。
                var faces = new Mesh([.. mesh.Vertices.Select(v => world.Transform(new(v.X * s.X, v.Y * s.Y, v.Z * s.Z)))],
                    s.X * s.Y * s.Z > 0 ? mesh.Triangles : [.. mesh.Triangles.Select(t => (t.A, t.C, t.B))]);
                return Create(inside.Contains, inside.Min, inside.Max, inside.Center, node.Scale, world, thinnest, false) with { Faces = faces };
        }
        half = new(half.X * node.Scale.X, half.Y * node.Scale.Y, half.Z * node.Scale.Z);
        var reach = shape.Text("kind") == "torus" ? new Vector3D(1 + thin, 1 + thin, thin) : Vector3D.One;
        // 円や球は、つぶれると距離を簡単な式で表せない。
        var even = Math.Abs(half.X - half.Y) < 1e-9 * half.X;
        var same = even && Math.Abs(half.X - half.Z) < 1e-9 * half.X;
        var exact = shape.Text("kind") switch
        {
            "box" => SolidShape.Box(half),
            "sphere" when same => SolidShape.Sphere(half.X),
            "cylinder" when even => SolidShape.Cylinder(half.X, half.Z),
            "cone" when even => SolidShape.Cone(half.X, half.Z),
            "torus" when same => SolidShape.Torus(half.X, thin * half.X),
            _ => null,
        };
        return Create(unit, -reach, reach, middle, half, world, thin * Math.Min(half.X, Math.Min(half.Y, half.Z)), round) with { Exact = exact is null ? null : (exact, world) };
    }

    /// <param name="low">単位形状を囲む直方体。</param>
    /// <param name="scale">単位形状の座標の1が表す長さ。</param>
    private static BodyShape Create(Func<Vector3D, bool> unit, Vector3D low, Vector3D high, Vector3D middle, Vector3D scale, Pose world, double thickness, bool round)
    {
        Vector3D Stretch(Vector3D p) => new(p.X * scale.X, p.Y * scale.Y, p.Z * scale.Z);
        var back = world.Rotation.Conjugate();
        var inverse = new Vector3D(1 / scale.X, 1 / scale.Y, 1 / scale.Z);
        bool Contains(Vector3D p)
        {
            var q = back.Rotate(p - world.Position);
            return unit(new(q.X * inverse.X, q.Y * inverse.Y, q.Z * inverse.Z));
        }
        var center = world.Transform(Stretch((low + high) * 0.5));
        var half = Stretch((high - low) * 0.5);
        var (x, y, z) = (world.Rotation.Rotate(new(half.X, 0, 0)), world.Rotation.Rotate(new(0, half.Y, 0)), world.Rotation.Rotate(new(0, 0, half.Z)));
        // 回した直方体、または楕円体を囲む直方体。
        double Extent(double a, double b, double c) => round ? Math.Sqrt(a * a + b * b + c * c) : Math.Abs(a) + Math.Abs(b) + Math.Abs(c);
        var reach = new Vector3D(Extent(x.X, y.X, z.X), Extent(x.Y, y.Y, z.Y), Extent(x.Z, y.Z, z.Z));
        return new(Contains, center - reach, center + reach, world.Transform(Stretch(middle)), thickness);
    }
}

/// <summary>閉じたメッシュの内側かどうかを、Z 方向の線が面を横切る回数で調べる。</summary>
internal sealed class MeshInterior
{
    private readonly Mesh mesh;
    private readonly List<int>[] bins;
    private readonly int side;
    private readonly double binX, binY;

    public MeshInterior(Mesh mesh)
    {
        this.mesh = mesh;
        Min = new(mesh.Vertices.Min(v => v.X), mesh.Vertices.Min(v => v.Y), mesh.Vertices.Min(v => v.Z));
        Max = new(mesh.Vertices.Max(v => v.X), mesh.Vertices.Max(v => v.Y), mesh.Vertices.Max(v => v.Z));
        side = Math.Clamp((int)Math.Sqrt(mesh.Triangles.Length), 1, 512);
        (binX, binY) = (side / (Max.X - Min.X), side / (Max.Y - Min.Y));
        bins = [.. Enumerable.Range(0, side * side).Select(_ => new List<int>())];
        var (volume, sum) = (0.0, Vector3D.Zero);
        for (var t = 0; t < mesh.Triangles.Length; t++)
        {
            var (a, b, c) = Corners(t);
            var part = Vector3D.Dot(a, Vector3D.Cross(b, c)) / 6;
            volume += part;
            sum += (a + b + c) * (part / 4);
            for (var j = Bin(Math.Min(a.Y, Math.Min(b.Y, c.Y)) - Min.Y, binY); j <= Bin(Math.Max(a.Y, Math.Max(b.Y, c.Y)) - Min.Y, binY); j++)
            for (var i = Bin(Math.Min(a.X, Math.Min(b.X, c.X)) - Min.X, binX); i <= Bin(Math.Max(a.X, Math.Max(b.X, c.X)) - Min.X, binX); i++)
                bins[j * side + i].Add(t);
        }
        Center = sum * (1 / volume);
    }

    public Vector3D Min { get; }
    public Vector3D Max { get; }
    public Vector3D Center { get; }

    public bool Contains(Vector3D p)
    {
        if (p.X <= Min.X || p.Y <= Min.Y || p.Z <= Min.Z || p.X >= Max.X || p.Y >= Max.Y || p.Z >= Max.Z)
            return false;
        var inside = false;
        foreach (var t in bins[Bin(p.Y - Min.Y, binY) * side + Bin(p.X - Min.X, binX)])
        {
            var (a, b, c) = Corners(t);
            // XY 平面に写した三角形の中か。辺を共有する三角形の一方だけに数えるよう、符号は同じ辺で必ず逆になる。
            var (u, v, w) = (Side(b, c, p), Side(c, a, p), Side(a, b, p));
            if (u != v || v != w)
                continue;
            var n = Vector3D.Cross(b - a, c - a);
            if (n.Z != 0 && a.Z - ((p.X - a.X) * n.X + (p.Y - a.Y) * n.Y) / n.Z > p.Z)
                inside = !inside;
        }
        return inside;
    }

    private int Bin(double at, double scale) => Math.Clamp((int)(at * scale), 0, side - 1);

    private (Vector3D A, Vector3D B, Vector3D C) Corners(int t)
    {
        var (a, b, c) = mesh.Triangles[t];
        return (mesh.Vertices[a], mesh.Vertices[b], mesh.Vertices[c]);
    }

    /// <summary>XY 平面で、点 p が辺 a→b の左にあるか。a と b を入れ替えると、必ず逆の答えになる。</summary>
    private static bool Side(Vector3D a, Vector3D b, Vector3D p)
    {
        var flip = a.X > b.X || a.X == b.X && a.Y > b.Y;
        if (flip)
            (a, b) = (b, a);
        return (b.X - a.X) * (p.Y - a.Y) - (b.Y - a.Y) * (p.X - a.X) > 0 != flip;
    }
}
