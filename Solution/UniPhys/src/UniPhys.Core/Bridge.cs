namespace UniPhys.Core;

/// <summary>
/// 2つの形の間を埋める部分。形の外を転がる球が、入り込めない所にあたる。
/// 表面は、球の跡でできた、くぼんだ丸い面になり、どちらの形の面にもなめらかにつながる。
/// </summary>
internal sealed class Bridge
{
    /// <summary>形に2か所以上で触れる球の、中心の並び。</summary>
    private readonly NearestSurface centers;
    /// <summary>そのうち、両方の形に触れるもの。</summary>
    private readonly NearestSurface links;
    private readonly NearestSurface shape, a, b;
    private readonly double radius, step, flat;

    public Vector3D Low { get; }
    public Vector3D High { get; }

    /// <param name="shape">a と b を合わせたもの。</param>
    /// <param name="radius">球の半径。大きいほど太くつながり、2つの形の凸包に近づく。</param>
    /// <param name="step">できた面を写し取る格子の幅。ずれをこの 1/50 ほどにする。</param>
    public Bridge(NearestSurface shape, NearestSurface a, NearestSurface b, double radius, double step)
    {
        (this.shape, this.a, this.b, this.radius, this.step) = (shape, a, b, radius, step);
        // 2つの面がほとんど同じ向きなら、埋める厚さは格子より十分に薄い。
        flat = Math.Max(1 - 0.4 * step / radius, 0.5);
        var reach = Vector3D.One * radius;
        // 中心を間隔 h で並べると、球の跡の面は h² / 8r だけ波打つ。
        var h = Math.Min(Math.Sqrt(0.16 * radius * step), radius / 3);
        var size = shape.High - shape.Low + reach * 2;
        var points = new System.Collections.Concurrent.ConcurrentBag<Vector3D>();
        Collect((shape.Low + shape.High) * 0.5, Math.Max(size.X, Math.Max(size.Y, size.Z)) / 2, h, points, 2);
        // 並べて調べた順によらず、同じ結果にする。
        Vector3D[] found = [.. points.OrderBy(p => p.X).ThenBy(p => p.Y).ThenBy(p => p.Z)];
        centers = new(found);
        links = new([.. found.Where(c => a.Within(c, radius * (1 + 1e-4)) && b.Within(c, radius * (1 + 1e-4)))]);
        // 埋める部分は、2つの形を囲む直方体からも、球の届く範囲からも出ない。
        (Low, High) = Empty ? default : (Vector3D.Max(shape.Low, centers.Low - reach * 2), Vector3D.Min(shape.High, centers.High + reach * 2));
    }

    /// <summary>両方の形に触れる球が無く、間を埋める所が無いか。</summary>
    public bool Empty => links.Empty;

    /// <summary>点が、球の入り込めない所にあるか。形の中では、どちらの答えにもなる。</summary>
    /// <remarks>球が入り込めるなら、点に最も近い球の中心は、2か所以上で触れる所か、形の最も近い点から真っすぐ離れた所にある。</remarks>
    public bool Contains(Vector3D p)
    {
        if (centers.Within(p, radius) || !shape.Within(p, radius))
            return false;
        var inside = shape.Contains(p);
        // 表面から離れた奥は、詳しく調べない。
        if (inside && !shape.Within(p, 2 * step))
            return false;
        var foot = shape.Of(p)!.Value;
        var away = p - foot;
        return away.Length == 0 || shape.Within(foot + away * ((inside ? -radius : radius) / away.Length), radius - 0.4 * step);
    }

    /// <summary>点が、両方の形に触れる球の跡のそばにあるか。</summary>
    public bool Links(Vector3D p) => links.Within(p, radius + 2 * step);

    /// <summary>球の跡にあたる点での、外への向き。球の跡でなければ null。</summary>
    public Vector3D? Normal(Vector3D p)
    {
        // 並べた中心の間にある、点に最も近い中心を求める。
        var center = centers.Of(p)!.Value;
        for (var i = 0; i < 2 && Corner(center + (p - center) * (1e-3 * step / Math.Max((p - center).Length, step)), 0.5 * step, step) is var (_, first, second); i++)
        {
            var along = Vector3D.Cross(center - first, center - second);
            if (along.Length == 0)
                break;
            along = along.Normalized();
            if (Corner(center + along * Vector3D.Dot(p - center, along), 0.5 * step, radius) is not var (next, _, _) || (next - p).Length >= (center - p).Length)
                break;
            center = next;
        }
        return Math.Abs((center - p).Length - radius) < 0.05 * radius ? (center - p).Normalized() : null;
    }

    /// <summary>形に2か所以上で触れる球の中心を、立方体を分けながら探す。</summary>
    /// <param name="split">並べて調べる段の数。</param>
    private void Collect(Vector3D center, double half, double h, System.Collections.Concurrent.ConcurrentBag<Vector3D> points, int split)
    {
        var reach = half * Math.Sqrt(3);
        if (!shape.Within(center, radius + reach) || shape.Within(center, Math.Max(radius - reach, 0)))
            return;
        if (2 * half > h)
        {
            void Next(int i) => Collect(center + new Vector3D((i & 1) - 0.5, (i >> 1 & 1) - 0.5, (i >> 2) - 0.5) * half, half / 2, h, points, split - 1);
            if (split > 0)
                Parallel.For(0, 8, Next);
            else
                for (var i = 0; i < 8; i++)
                    Next(i);
        }
        // 2つの形が対称に並ぶと、中心の並びは立方体の境にちょうど重なる。隣も含めて見て、見落とさないようにする。
        else if (Corner(center, 1.5 * half, 2 * reach) is var (corner, _, _) && !shape.Contains(corner))
            points.Add(corner);
    }

    /// <summary>形に2か所で触れる球の中心と、触れる点。</summary>
    /// <param name="spread">start のまわりで、触れる点の候補を探す幅。</param>
    /// <param name="reach">start から動いてよい長さ。</param>
    private (Vector3D Center, Vector3D First, Vector3D Second)? Corner(Vector3D start, double spread, double reach)
    {
        // まわりの点から見て最も近い所のうち、向きが最も違う2つから始める。
        var first = shape.Of(start)!.Value;
        var (second, least) = (first, flat);
        var ahead = (start - first).Normalized();
        for (var i = 0; i < 4; i++)
        {
            // 立方体の、互いに隣り合わない4つの角。
            var foot = shape.Of(start + new Vector3D(i is 0 or 3 ? 1 : -1, i is 1 or 3 ? 1 : -1, i is 2 or 3 ? 1 : -1) * spread)!.Value;
            var same = Vector3D.Dot((start - foot).Normalized(), ahead);
            if (same < least)
                (second, least) = (foot, same);
        }
        if (least == flat)
            return null;
        var center = start;
        for (var i = 0; i < 20; i++)
        {
            // 2つの点からの距離が、どちらも半径に等しくなる所へ動かす。
            for (var k = 0; k < 3; k++)
            {
                var (u, v) = (center - first, center - second);
                var (du, dv) = (u.Length, v.Length);
                if (du == 0 || dv == 0)
                    return null;
                (u, v) = (u * (1 / du), v * (1 / dv));
                var dot = Vector3D.Dot(u, v);
                var det = 1 - dot * dot;
                if (det < 1e-6)
                    return null;
                var (eu, ev) = (radius - du, radius - dv);
                center += u * ((eu - dot * ev) / det) + v * ((ev - dot * eu) / det);
            }
            if (!((center - start).Length <= reach))
                return null;
            var foot = shape.Of(center)!.Value;
            if ((center - foot).Length > radius * (1 - 1e-6))
                return Vector3D.Dot(center - first, center - second) < flat * radius * radius ? (center, first, second) : null;
            // 近い方の触れる点を、新しい点に置き換える。
            if ((foot - first).Length < (foot - second).Length)
                first = foot;
            else
                second = foot;
        }
        return null;
    }
}
