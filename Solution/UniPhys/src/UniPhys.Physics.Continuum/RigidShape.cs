using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>表面の1点。</summary>
/// <param name="Position">変形していない時の位置。</param>
/// <param name="Normal">外向きの単位法線。</param>
/// <param name="Area">この点が受け持つ面積。</param>
internal readonly record struct SurfacePoint(Vector3D Position, Vector3D Normal, double Area);

/// <summary>
/// 変形しない物体の形。質量は GPR と同じ格子に分けて持ち、表面は「内側かどうか」の境目を格子の線の上で求める。
/// </summary>
internal sealed class RigidShape : RigidGeometry
{
    /// <summary>距離を持つ範囲。表面からの距離で、格子の幅を1とする。</summary>
    private const double band = 2;

    private readonly ContinuumBody body;
    private readonly double h;
    private readonly int x0, y0, z0, nx, ny, nz;
    private readonly bool[] inside;
    private readonly double[] distance;

    /// <summary>格子の1つの中の物体。Offset は重心、Mass は質量。</summary>
    public List<(Vector3D Position, double Mass, double Volume)> Elements { get; } = [];
    public override IEnumerable<(Vector3D Position, double Mass, double Volume)> Pieces => Elements;
    private readonly List<SurfacePoint> surface = [];
    public override IReadOnlyList<SurfacePoint> Surface => surface;
    public override Vector3D Center { get; }
    public override double Scale => h;
    public override bool Faceted => body.Faces is not null;
    public override double Radius { get; }
    public override double Mass { get; }
    public override Vector3D MassCenter { get; }
    public override Matrix Inertia { get; }

    public RigidShape(ContinuumBody body, double cellSize)
    {
        (this.body, h) = (body, cellSize);
        const int margin = 4;
        int Low(double v) => (int)Math.Floor(v / h) - margin;
        int Count(double high, int low) => (int)Math.Ceiling(high / h) + margin - low + 1;
        (x0, y0, z0) = (Low(body.Min.X), Low(body.Min.Y), Low(body.Min.Z));
        (nx, ny, nz) = (Count(body.Max.X, x0), Count(body.Max.Y, y0), Count(body.Max.Z, z0));
        inside = new bool[nx * ny * nz];
        Parallel.For(0, nz, k =>
        {
            for (var j = 0; j < ny; j++)
            for (var i = 0; i < nx; i++)
                inside[Index(i, j, k)] = Inside(Node(i, j, k));
        });
        FindElements();
        FindSurface();
        FindVertices();
        distance = FindDistance();
        Center = (body.Min + body.Max) * 0.5;
        Radius = Surface.Max(p => (p.Position - Center).Length);
        Mass = Elements.Sum(e => e.Mass);
        var center = MassCenter = Elements.Aggregate(Vector3D.Zero, (sum, e) => sum + e.Position * e.Mass) * (1 / Mass);
        Inertia = Elements.Aggregate(new Matrix(), (sum, e) => sum + Matrix.Inertia(e.Position - center, e.Mass, OwnInertia(e.Mass, e.Volume)));
    }

    /// <summary>格子の1つが、自分の重心のまわりに持つ慣性。占める部分を立方体とみなす。</summary>
    private static double OwnInertia(double mass, double volume) => mass * Math.Pow(volume, 2.0 / 3) / 6;

    public override (Vector3D Momentum, Vector3D Spin) Motion(Func<Vector3D, Vector3D> velocity, Vector3D origin)
    {
        var (momentum, spin) = (Vector3D.Zero, Vector3D.Zero);
        foreach (var e in Elements)
        {
            var v = velocity(e.Position);
            momentum += v * e.Mass;
            // 格子の中の回転は、速度の場の渦から求める。
            spin += Vector3D.Cross(e.Position - origin, v) * e.Mass + TurnAt(velocity, e.Position, 0.25 * h) * OwnInertia(e.Mass, e.Volume);
        }
        return (momentum, spin);
    }

    /// <summary>表面からの符号付きの距離（外側が正）と、外向きの単位法線。表面から離れた所では、距離の代わりに ±band 格子分を返す。</summary>
    public override (double Distance, Vector3D Normal) Look(Vector3D p)
    {
        double x = p.X / h - x0, y = p.Y / h - y0, z = p.Z / h - z0;
        int i = (int)Math.Floor(x), j = (int)Math.Floor(y), k = (int)Math.Floor(z);
        if (i < 1 || j < 1 || k < 1 || i > nx - 3 || j > ny - 3 || k > nz - 3)
            return (band * h, Vector3D.Zero);
        var near = distance[Index(i, j, k)];
        if (Math.Abs(near) >= band * h)
            return (near, Vector3D.Zero);
        // 3次の補間。値と傾きを同じ式から求める。
        Span<double> wx = stackalloc double[8], wy = stackalloc double[8], wz = stackalloc double[8];
        Weights(x - i, wx);
        Weights(y - j, wy);
        Weights(z - k, wz);
        var (value, gx, gy, gz) = (0.0, 0.0, 0.0, 0.0);
        for (var c = 0; c < 4; c++)
        for (var b = 0; b < 4; b++)
        {
            var (line, slope) = (0.0, 0.0);
            var row = Index(i - 1, j + b - 1, k + c - 1);
            for (var a = 0; a < 4; a++)
            {
                line += wx[a] * distance[row + a];
                slope += wx[a + 4] * distance[row + a];
            }
            value += line * wy[b] * wz[c];
            gx += slope * wy[b] * wz[c];
            gy += line * wy[b + 4] * wz[c];
            gz += line * wy[b] * wz[c + 4];
        }
        // 格子の補間は、角や縁の近くで面がずれる。三角形があれば、表面の近くは、そこから正確に求める。離れた所では、格子の値で足りる。
        if (Math.Abs(value) < 0.75 * h && body.Faces?.Face(p) is var (q, face))
        {
            var away = p - q;
            var d = away.Length;
            if (d < 1e-6 * h)
                return (Vector3D.Dot(away, face), face);
            // 内外は面の向きで分かる。面にほぼ沿う向きの時と、面の向きが役に立たないほど離れた時だけ、線で数える。
            var ahead = Vector3D.Dot(away, face);
            var side = (Math.Abs(ahead) > 0.5 * d && d < 0.1 * h ? ahead < 0 : Math.Abs(value) > 0.4 * h ? value < 0 : body.Faces.Contains(p)) ? -1 : 1;
            return (side * d, away * (side / d));
        }
        var g = new Vector3D(gx, gy, gz);
        return g.Length < 1e-9 * h ? (value, Vector3D.Zero) : (value, g.Normalized());
    }

    /// <summary>Catmull–Rom 補間の重みと、その微分。</summary>
    private static void Weights(double t, Span<double> w)
    {
        w[0] = ((-t + 2) * t - 1) * t / 2;
        w[1] = ((3 * t - 5) * t * t + 2) / 2;
        w[2] = ((-3 * t + 4) * t + 1) * t / 2;
        w[3] = (t - 1) * t * t / 2;
        w[4] = ((-3 * t + 4) * t - 1) / 2;
        w[5] = (9 * t - 10) * t / 2;
        w[6] = ((-9 * t + 8) * t + 1) / 2;
        w[7] = (3 * t - 2) * t / 2;
    }

    /// <summary>距離の格子。点の位置は origin から測る。</summary>
    public DistanceSamples Samples(Vector3D origin) => new(Node(0, 0, 0) - origin, h, nx, ny, nz, [.. distance.Select(d => (float)d)]);

    private int Index(int i, int j, int k) => (k * ny + j) * nx + i;
    private Vector3D Node(int i, int j, int k) => new((i + x0) * h, (j + y0) * h, (k + z0) * h);

    private bool Inside(Vector3D p) =>
        p.X >= body.Min.X && p.Y >= body.Min.Y && p.Z >= body.Min.Z && p.X <= body.Max.X && p.Y <= body.Max.Y && p.Z <= body.Max.Z && body.Contains(p);

    private void FindElements()
    {
        var volume = h * h * h;
        InLayers(Elements, 0, nz, (k, found) =>
        {
            for (var j = 0; j < ny; j++)
            for (var i = 0; i < nx; i++)
            {
                var (center, fill) = body.Share(Node(i, j, k), h);
                if (fill > 0)
                    found.Add((center, fill * volume * body.Material.Density, fill * volume));
            }
        });
    }

    /// <summary>層ごとに並列に調べ、層の順に並べる。並列に動かしても順番が変わらない。</summary>
    private static void InLayers<TItem>(List<TItem> to, int from, int end, Action<int, List<TItem>> look)
    {
        var layers = new List<TItem>[end - from];
        Parallel.For(from, end, k => look(k, layers[k - from] = []));
        foreach (var layer in layers)
            to.AddRange(layer);
    }

    /// <summary>内側の点と外側の点の間の、表面の位置。</summary>
    private Vector3D Crossing(Vector3D within, Vector3D without)
    {
        for (var i = 0; i < 40; i++)
        {
            var middle = (within + without) * 0.5;
            if (Inside(middle)) within = middle;
            else without = middle;
        }
        return (within + without) * 0.5;
    }

    /// <summary>p を通り direction に沿う線の上で、p に近い表面の位置。前後 reach の範囲に無ければ null。</summary>
    private Vector3D? Nearby(Vector3D p, Vector3D direction, double reach)
    {
        Vector3D low = p - direction * reach, high = p + direction * reach;
        return Inside(low) && !Inside(high) ? Crossing(low, high) : null;
    }

    /// <summary>表面の点 p のすぐ周りの4点から求めた外向きの法線。角や縁では rough を返す。</summary>
    private Vector3D NormalAt(Vector3D p, Vector3D rough)
    {
        var near = 1e-3 * h;
        var side = Vector3D.Cross(rough, Math.Abs(rough.X) < 0.7 ? Vector3D.UnitX : Vector3D.UnitY).Normalized();
        var other = Vector3D.Cross(rough, side);
        if (Nearby(p + side * near, rough, 5 * near) is not { } a || Nearby(p - side * near, rough, 5 * near) is not { } b ||
            Nearby(p + other * near, rough, 5 * near) is not { } c || Nearby(p - other * near, rough, 5 * near) is not { } d)
            return rough;
        return Vector3D.Cross(a - b, c - d).Normalized();
    }

    private void FindSurface()
    {
        InLayers(surface, 1, nz - 1, (k, found) =>
        {
            for (var j = 1; j < ny - 1; j++)
            for (var i = 1; i < nx - 1; i++)
            {
                var here = inside[Index(i, j, k)];
                for (var axis = 0; axis < 3; axis++)
                {
                    var (i2, j2, k2) = (i + (axis == 0 ? 1 : 0), j + (axis == 1 ? 1 : 0), k + (axis == 2 ? 1 : 0));
                    if (here == inside[Index(i2, j2, k2)])
                        continue;
                    var (from, to) = (Node(i, j, k), Node(i2, j2, k2));
                    var p = here ? Crossing(from, to) : Crossing(to, from);
                    var rough = Rough(p);
                    var n = NormalAt(p, rough);
                    // axis に沿う線は断面積 h² ごとに1本あるので、向きの成分を掛けて足すと表面積になる。
                    found.Add(new(p, n, h * h * Math.Abs(axis == 0 ? n.X : axis == 1 ? n.Y : n.Z)));
                }
            }
        });
        if (Surface.Count == 0)
            throw new ArgumentException("物体が格子より小さく、形を表せない");
    }

    /// <summary>
    /// 三角形の頂点と、とがった縁の点を加える。平らな面に置いた多面体は頂点で触れるが、格子の線が面を横切る点は頂点まで届かないため、
    /// これが無いと支える範囲が狭くなったり、最も低い点を見落としたりする。
    /// </summary>
    private void FindVertices()
    {
        if (body.Faces?.Sharp(Math.Cos(Math.PI / 6), h) is not { } sharp)
            return;
        // 細かいメッシュの頂点は、間引く。一番外側の点が残るように、外から順に選ぶ。
        var spacing = 0.5 * h;
        var middle = (body.Min + body.Max) * 0.5;
        var taken = new Dictionary<(long, long, long), List<Vector3D>>();
        (long X, long Y, long Z) Cell(Vector3D p) => ((long)Math.Floor(p.X / spacing), (long)Math.Floor(p.Y / spacing), (long)Math.Floor(p.Z / spacing));
        foreach (var (point, normal) in sharp.OrderByDescending(p => (p.Point - middle).Length))
        {
            var (x, y, z) = Cell(point);
            var near = false;
            for (var k = z - 1; k <= z + 1 && !near; k++)
            for (var j = y - 1; j <= y + 1 && !near; j++)
            for (var i = x - 1; i <= x + 1 && !near; i++)
                near = taken.TryGetValue((i, j, k), out var others) && others.Any(o => (o - point).Length < spacing);
            if (near)
                continue;
            if (!taken.TryGetValue((x, y, z), out var list))
                taken[(x, y, z)] = list = [];
            list.Add(point);
            surface.Add(new(point, normal, 0.25 * h * h));
        }
    }

    /// <summary>周りの点が内側かどうかから求めた、おおよその外向き。</summary>
    private Vector3D Rough(Vector3D p)
    {
        var sum = Vector3D.Zero;
        const int n = 3;
        for (var c = -n; c <= n; c++)
        for (var b = -n; b <= n; b++)
        for (var a = -n; a <= n; a++)
        {
            var d = new Vector3D(a, b, c);
            if ((a, b, c) != (0, 0, 0) && d.Length <= n + 0.5)
                sum += Inside(p + d * (0.02 * h)) ? -d : d;
        }
        return sum.Length < 1e-9 ? Vector3D.UnitZ : sum.Normalized();
    }

    private double[] FindDistance()
    {
        // 最も近い表面の点を選び、そこから真の最短の点へ寄せる。
        var nearest = new int[inside.Length];
        var best = new double[inside.Length];
        Array.Fill(nearest, -1);
        Array.Fill(best, double.PositiveInfinity);
        const int reach = 4;
        for (var s = 0; s < Surface.Count; s++)
        {
            var p = Surface[s].Position;
            var (ci, cj, ck) = ((int)Math.Round(p.X / h) - x0, (int)Math.Round(p.Y / h) - y0, (int)Math.Round(p.Z / h) - z0);
            for (var k = Math.Max(0, ck - reach); k <= Math.Min(nz - 1, ck + reach); k++)
            for (var j = Math.Max(0, cj - reach); j <= Math.Min(ny - 1, cj + reach); j++)
            for (var i = Math.Max(0, ci - reach); i <= Math.Min(nx - 1, ci + reach); i++)
            {
                var at = Index(i, j, k);
                var d = (Node(i, j, k) - p).Length;
                if (d < best[at])
                    (best[at], nearest[at]) = (d, s);
            }
        }
        var result = new double[inside.Length];
        Parallel.For(0, nz, k =>
        {
            for (var j = 0; j < ny; j++)
            for (var i = 0; i < nx; i++)
            {
                var at = Index(i, j, k);
                var sign = inside[at] ? -1 : 1;
                result[at] = sign * (nearest[at] < 0 ? 2 * band * h : body.Faces?.Distance(Node(i, j, k)) ?? Closest(Node(i, j, k), Surface[nearest[at]]));
            }
        });
        return result;
    }

    private double Closest(Vector3D node, SurfacePoint start)
    {
        var shortest = (node - start.Position).Length;
        var (p, n) = (start.Position, start.Normal);
        for (var i = 0; i < 3; i++)
        {
            // 接平面の上で node の真下にあたる点から、表面へ戻す。
            var foot = node - n * Vector3D.Dot(node - p, n);
            if (Nearby(foot, n, h) is not { } next)
                break;
            var d = (node - next).Length;
            if (d >= shortest)
                break;
            var gain = shortest - d;
            (shortest, p) = (d, next);
            if (gain < 1e-7 * h)
                break;
            n = NormalAt(p, n);
        }
        return shortest;
    }
}
