namespace UniPhys.Core;

/// <summary>
/// 2つの形の間を埋める部分。両方の形に触れながら転がる球が、入り込めない所にあたる。
/// 表面は、球の跡でできた、くぼんだ丸い面になり、どちらの形の面にもなめらかにつながる。
/// </summary>
internal sealed class Bridge
{
    /// <summary>両方の形に触れる球の、中心の並び。</summary>
    private readonly NearestSurface centers;
    private readonly NearestSurface a, b;
    private readonly double radius, flat, slip;

    public Vector3D Low { get; }
    public Vector3D High { get; }

    /// <param name="radius">球の半径。大きいほど太くつながり、2つの形の凸包に近づく。</param>
    /// <param name="step">できた面を写し取る格子の幅。ずれをこの 1/50 ほどにする。</param>
    public Bridge(NearestSurface a, NearestSurface b, double radius, double step)
    {
        // 物体1つの浅い凹みは、つなぐ面と一緒に埋める。残すと、つなぐ面に溝が入る。
        (this.a, this.b, this.radius, slip) = (a, b, radius, 0.3 * radius);
        // 2つの面がほとんど同じ向きなら、埋める厚さは格子より十分に薄い。
        flat = Math.Max(1 - 0.4 * step / radius, 0.5);
        var reach = Vector3D.One * radius;
        // 中心を間隔 h で並べると、球の跡の面は h² / 8r だけ波打つ。
        var h = Math.Min(Math.Sqrt(0.16 * radius * step), radius / 3);
        var (from, to) = (Vector3D.Max(a.Low, b.Low) - reach, Vector3D.Min(a.High, b.High) + reach);
        var points = new List<Vector3D>();
        if (to.X > from.X && to.Y > from.Y && to.Z > from.Z)
        {
            var size = to - from;
            Collect((from + to) * 0.5, Math.Max(size.X, Math.Max(size.Y, size.Z)) / 2, h, points);
        }
        centers = new(points);
        // 埋める部分は、2つの形を囲む直方体からも、球の届く範囲からも出ない。
        (Low, High) = Empty ? default : (Vector3D.Max(Vector3D.Min(a.Low, b.Low), centers.Low - reach * 2), Vector3D.Min(Vector3D.Max(a.High, b.High), centers.High + reach * 2));
    }

    public bool Empty => centers.Empty;

    /// <summary>点が、埋める部分の中にあるか。2つの形の中では、どちらの答えにもなる。</summary>
    /// <remarks>球が入り込めるなら、点に最も近い球の中心は、両方の形に触れる所か、片方の形の最も近い点から真っすぐ離れた所にある。</remarks>
    public bool Contains(Vector3D p) => !centers.Within(p, radius) && (a.Within(p, radius) || b.Within(p, radius)) && Blocked(a, b, p) && Blocked(b, a, p);

    /// <summary>点のそばで one だけに触れる球が、two にぶつかるか。one 自身にぶつかるなら、one の凹みなので埋めない。点が one から遠く、そのような球が無ければ true。</summary>
    private bool Blocked(NearestSurface one, NearestSurface two, Vector3D p)
    {
        var foot = one.Of(p)!.Value;
        var away = p - foot;
        if (away.Length >= radius || away.Length == 0)
            return true;
        var center = foot + away * ((one.Contains(p) ? -radius : radius) / away.Length);
        return two.Within(center, radius * (1 - 1e-9)) && !one.Within(center, radius - slip);
    }

    /// <summary>表面の点での、外への向き。</summary>
    public Vector3D Normal(Vector3D p)
    {
        // 並べた中心の間にある、点に最も近い中心を求める。
        var center = centers.Of(p)!.Value;
        for (var i = 0; i < 3; i++)
        {
            var along = Vector3D.Cross(center - a.Of(center)!.Value, center - b.Of(center)!.Value);
            if (along.Length == 0)
                break;
            along = along.Normalized();
            if (Corner(center + along * Vector3D.Dot(p - center, along), radius) is not { } next || (next - p).Length > (center - p).Length)
                break;
            center = next;
        }
        return (center - p).Normalized();
    }

    /// <summary>両方の形に触れる球の中心を、立方体を分けながら探す。</summary>
    private void Collect(Vector3D center, double half, double h, List<Vector3D> points)
    {
        var reach = half * Math.Sqrt(3);
        if (Math.Abs(a.Distance(center) - radius) > reach || Math.Abs(b.Distance(center) - radius) > reach)
            return;
        if (2 * half > h)
            for (var i = 0; i < 8; i++)
                Collect(center + new Vector3D((i & 1) - 0.5, (i >> 1 & 1) - 0.5, (i >> 2) - 0.5) * half, half / 2, h, points);
        else if (Corner(center, 2 * reach) is { } corner && !a.Contains(corner) && !b.Contains(corner))
            points.Add(corner);
    }

    /// <summary>両方の形からの距離が、どちらも半径に等しい点。</summary>
    private Vector3D? Corner(Vector3D start, double reach)
    {
        var c = start;
        for (var i = 0; i < 20; i++)
        {
            var (u, v) = (c - a.Of(c)!.Value, c - b.Of(c)!.Value);
            var (da, db) = (u.Length, v.Length);
            if (da == 0 || db == 0)
                return null;
            var (ea, eb) = (radius - da, radius - db);
            if (Math.Abs(ea) + Math.Abs(eb) < 1e-7 * radius)
                return Vector3D.Dot(u, v) < flat * da * db ? c : null;
            (u, v) = (u * (1 / da), v * (1 / db));
            var dot = Vector3D.Dot(u, v);
            var det = 1 - dot * dot;
            if (det < 1e-6)
                return null;
            c += u * ((ea - dot * eb) / det) + v * ((eb - dot * ea) / det);
            if ((c - start).Length > reach)
                return null;
        }
        return null;
    }
}
