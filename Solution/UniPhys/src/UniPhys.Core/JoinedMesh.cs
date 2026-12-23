namespace UniPhys.Core;

/// <summary>物体それぞれの形を残したまま、隣り合う物体の間だけを丸い面でつないだメッシュ。離れた物体も、最も近い物とつながる。</summary>
public static class JoinedMesh
{
    /// <summary>触れているとみなすすき間 [細い方の物体の半径]。</summary>
    private const double touching = 0.01;

    /// <param name="objects">物体ごとの、閉じたメッシュの集まり。1つの物体の中のメッシュどうしは、重なったまま合わせるだけにする。</param>
    /// <param name="step">格子の幅（OutlineMesh と同じ）。</param>
    /// <param name="links">必ずつなぐ物体の組（関節でつながる物など）。</param>
    /// <param name="strength">つなぐ太さの倍率。大きいほど凸包に、0 に近いほど輪郭に近づく。</param>
    public static Mesh Of(IReadOnlyList<IReadOnlyList<Mesh>> objects, double step, IReadOnlyList<(int A, int B)>? links = null, double strength = 1)
    {
        var parts = objects.Select(o => o.Count == 1 ? o[0] : Together(o)).ToArray();
        var trees = parts.Select(p => new NearestSurface(p)).ToArray();
        var widths = parts.Select(Width).ToArray();
        var made = Pairs(trees, parts, widths, links ?? []).AsParallel().AsOrdered().Select(pair =>
        {
            var (i, j, gap, middle) = pair;
            var (thin, thick) = (Math.Min(widths[i], widths[j]), Math.Max(widths[i], widths[j]));
            // 触れている所は、2つの太さの平均に合わせて丸める。離れている時は、半径 thin の2つの球を細い首でつなぐ大きさにする。
            var radius = Math.Max(strength * (Math.Sqrt(thin * thick) + gap + gap * gap / (4 * thin)), 2 * step);
            var size = (Vector3D.Max(trees[i].High, trees[j].High) - Vector3D.Min(trees[i].Low, trees[j].Low)).Length;
            var both = new NearestSurface(Together([parts[i], parts[j]]));
            for (; radius < 4 * size; radius *= 1.4)
                if (new Bridge(both, trees[i], trees[j], radius, step) is var bridge && (gap == 0 || !bridge.Empty && bridge.Contains(middle)))
                    return (Bridge: bridge.Empty ? null : bridge, Hull: (Mesh?)null);
            // 遠く離れた細い物は、2つを包む凸包でつなぐ。
            return (Bridge: null, Hull: ConvexHull.Of([.. parts[i].Vertices, .. parts[j].Vertices]));
        }).ToArray();
        return OutlineMesh.Of([.. objects.SelectMany(o => o), .. made.Select(m => m.Hull).OfType<Mesh>()], step, [.. made.Select(m => m.Bridge).OfType<Bridge>()]);
    }

    private static Mesh Together(IReadOnlyList<Mesh> meshes)
    {
        var (vertices, triangles) = (new List<Vector3D>(), new List<(int, int, int)>());
        foreach (var mesh in meshes)
        {
            var first = vertices.Count;
            vertices.AddRange(mesh.Vertices);
            triangles.AddRange(mesh.Triangles.Select(t => (t.A + first, t.B + first, t.C + first)));
        }
        return new([.. vertices], [.. triangles]);
    }

    /// <summary>同じ長さと体積の円柱とみなした時の半径。</summary>
    private static double Width(Mesh mesh)
    {
        var hull = ConvexHull.Of([.. mesh.Vertices]);
        var (volume, center) = hull.Fill();
        return Math.Sqrt(volume / (2 * Math.PI * hull.Vertices.Max(v => (v - center).Length)));
    }

    /// <summary>つなぐ組と、そのすき間、すき間の中央。links と、触れている物どうしのすべてと、全体を1つにするのに必要な、最も近い物どうし。</summary>
    private static List<(int A, int B, double Gap, Vector3D Middle)> Pairs(NearestSurface[] trees, Mesh[] parts, double[] widths, IReadOnlyList<(int A, int B)> links)
    {
        var group = Enumerable.Range(0, parts.Length).ToArray();
        var pairs = new List<(int, int, double, Vector3D)>();
        void Join(int i, int j, double gap, Vector3D middle)
        {
            pairs.Add((i, j, gap <= Close(i, j) ? 0 : gap, middle));
            var (from, to) = (group[i], group[j]);
            for (var k = 0; k < group.Length; k++)
                if (group[k] == from)
                    group[k] = to;
        }
        double Close(int i, int j) => touching * Math.Min(widths[i], widths[j]);

        var sure = links.Where(l => l.A != l.B).Select(l => (A: Math.Min(l.A, l.B), B: Math.Max(l.A, l.B))).ToHashSet();
        foreach (var (i, j) in sure)
        {
            var (gap, middle) = Gap(trees[i], trees[j], parts[i], parts[j], Close(i, j));
            Join(i, j, gap, middle);
        }
        // 直方体どうしのすき間が狭い組から順に、正しいすき間を調べる。
        var queue = new PriorityQueue<(int A, int B, double? Gap, Vector3D Middle), double>();
        for (var i = 0; i < parts.Length; i++)
            for (var j = i + 1; j < parts.Length; j++)
                if (!sure.Contains((i, j)))
                    queue.Enqueue((i, j, null, default), Vector3D.Max(Vector3D.Zero, Vector3D.Max(trees[i].Low - trees[j].High, trees[j].Low - trees[i].High)).Length);
        while (queue.TryDequeue(out var pair, out var least))
        {
            var (i, j, known, middle) = pair;
            if (group[i] == group[j] && least > Close(i, j))
                continue;
            if (known is { } gap)
                Join(i, j, gap, middle);
            else
            {
                (gap, middle) = Gap(trees[i], trees[j], parts[i], parts[j], Close(i, j));
                queue.Enqueue((i, j, gap, middle), gap);
            }
        }
        return pairs;
    }

    /// <summary>2つの面のすき間と、その中央。</summary>
    private static (double Gap, Vector3D Middle) Gap(NearestSurface a, NearestSurface b, Mesh one, Mesh two, double close)
    {
        var from = one.Vertices.Select(v => (At: v, Gap: b.Distance(v))).ToArray();
        var back = two.Vertices.Select(v => (At: v, Gap: a.Distance(v))).ToArray();
        var (p, q) = (from.MinBy(v => v.Gap).At, back.MinBy(v => v.Gap).At);
        if (b.Contains(p) || a.Contains(q))
            return (0, p);
        if (a.Distance(q) < b.Distance(p))
            p = a.Of(q)!.Value;
        // 互いに最も近い点をたどる。
        for (var i = 0; i < 50; i++)
        {
            q = b.Of(p)!.Value;
            p = a.Of(q)!.Value;
        }
        var gap = (p - q).Length;
        // 平らな面が向き合う時は、同じくらい近い所の真ん中を使う。輪と棒のように、真ん中が形の中に入る時は使わない。
        Vector3D[] facing = [.. from.Where(v => v.Gap <= gap + close).Select(v => (v.At + b.Of(v.At)!.Value) * 0.5), .. back.Where(v => v.Gap <= gap + close).Select(v => (v.At + a.Of(v.At)!.Value) * 0.5), (p + q) * 0.5];
        var middle = facing.Aggregate(Vector3D.Zero, (sum, v) => sum + v) * (1.0 / facing.Length);
        return (gap, a.Contains(middle) || b.Contains(middle) ? (p + q) * 0.5 : middle);
    }
}
