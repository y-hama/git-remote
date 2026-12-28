namespace UniPhys.Core;

/// <summary>ひも（形状の「ひも」）の形。長さの向きは、物体の X 軸。</summary>
public static class CordGeometry
{
    /// <summary>まっすぐな時の、節点の並び。分ける数は、区間が太さより短くならない範囲で、最大 60。</summary>
    public static Vector3D[] Line(double length, double radius, Pose world)
    {
        var count = Math.Clamp((int)(length / (2 * radius)), 4, 60);
        return [.. Enumerable.Range(0, count + 1).Select(i => world.Transform(new(length * ((double)i / count - 0.5), 0, 0)))];
    }

    /// <summary>節点を順につないだ、太さ radius の管の表面。</summary>
    public static Surface Tube(IReadOnlyList<Vector3D> points, double radius, int sides = 8)
    {
        var vertices = new Vector3D[points.Count * sides + 2];
        var across = Vector3D.Zero;
        for (var i = 0; i < points.Count; i++)
        {
            var along = points[Math.Min(i + 1, points.Count - 1)] - points[Math.Max(i - 1, 0)];
            along = along.Length > 0 ? along.Normalized() : Vector3D.UnitX;
            // 前の輪の向きを今の軸に直角な面へ移し、管がねじれて見えないようにする。
            across -= along * Vector3D.Dot(across, along);
            if (across.Length < 0.1)
            {
                across = Vector3D.Cross(along, Math.Abs(along.Z) < 0.9 ? Vector3D.UnitZ : Vector3D.UnitY);
            }
            across = across.Normalized();
            var other = Vector3D.Cross(along, across);
            for (var k = 0; k < sides; k++)
            {
                var angle = 2 * Math.PI * k / sides;
                vertices[i * sides + k] = points[i] + (across * Math.Cos(angle) + other * Math.Sin(angle)) * radius;
            }
        }
        var (first, last) = (points.Count * sides, points.Count * sides + 1);
        (vertices[first], vertices[last]) = (points[0], points[^1]);
        var triangles = new List<(int, int, int)>();
        var corners = new List<(int, int, int)>();
        for (var i = 0; i + 1 < points.Count; i++)
        for (var k = 0; k < sides; k++)
        {
            var (a, b) = (i * sides + k, i * sides + (k + 1) % sides);
            var (c, d) = (a + sides, b + sides);
            foreach (var t in new[] { (a, b, d), (a, d, c) })
            {
                triangles.Add(t);
                corners.Add(t);
            }
        }
        for (var k = 0; k < sides; k++)
        {
            triangles.Add((first, (k + 1) % sides, k));
            triangles.Add((last, first - sides + k, first - sides + (k + 1) % sides));
            corners.Add((-1, -1, -1));
            corners.Add((-1, -1, -1));
        }
        return new(new([.. triangles], [.. corners], points.Count * sides), vertices);
    }
}
