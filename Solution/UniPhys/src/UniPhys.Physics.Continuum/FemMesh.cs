using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>材料に固定した網目（8節点の要素）。節点の順序は <see cref="FemSolver{T, TReal}"/> と同じ。</summary>
public sealed record FemMesh(Vector3D[] Points, int[] Cells)
{
    /// <summary>要素の角の、3辺の作る体積 ÷ 辺の長さの積の下限。直方体は 1、つぶれると 0。</summary>
    private const double Quality = 0.2;

    private static readonly (int X, int Y, int Z)[] Corners = [(0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0), (0, 0, 1), (1, 0, 1), (1, 1, 1), (0, 1, 1)];
    /// <summary>角ごとの、そこから出る3辺の先（右手系の順）。</summary>
    private static readonly (int A, int B, int C)[] Frames = [(1, 3, 4), (2, 0, 5), (3, 1, 6), (0, 2, 7), (7, 5, 0), (4, 6, 1), (5, 7, 2), (6, 4, 3)];

    /// <summary>
    /// 形から網目を作る。囲む直方体を幅 h 以下の格子に分け、半分以上が形の中にある格子を要素にして、外側の節点を表面へ寄せる。
    /// 寄せると要素がつぶれる所があれば、表面に1層を足して、外側の節点をすべて表面に置く（<see cref="Layered"/>）。形はどんなものでも、表面までの距離と向きが分かればよい。
    /// </summary>
    /// <param name="look">点から表面までの符号付きの距離（外側が正）と、外向きの単位法線。</param>
    public static FemMesh From(Func<Vector3D, (double Distance, Vector3D Normal)> look, Vector3D min, Vector3D max, double h)
    {
        var size = max - min;
        int nx = Math.Max(1, (int)Math.Ceiling(size.X / h - 1e-9)), ny = Math.Max(1, (int)Math.Ceiling(size.Y / h - 1e-9)), nz = Math.Max(1, (int)Math.Ceiling(size.Z / h - 1e-9));
        var step = new Vector3D(size.X / nx, size.Y / ny, size.Z / nz);
        Vector3D At(double i, double j, double k) => min + new Vector3D(i * step.X, j * step.Y, k * step.Z);

        var found = new Dictionary<(int, int, int), int>();
        var points = new List<Vector3D>();
        var cells = new List<int>();
        for (var k = 0; k < nz; k++)
        for (var j = 0; j < ny; j++)
        for (var i = 0; i < nx; i++)
        {
            // 格子の中の 4×4×4 の点のうち、形の中にある数。
            var inside = 0;
            for (var s = 0; s < 64; s++)
                if (look(At(i + (s % 4 + 0.5) / 4, j + (s / 4 % 4 + 0.5) / 4, k + (s / 16 + 0.5) / 4)).Distance < 0)
                    inside++;
            if (inside < 32)
                continue;
            foreach (var (x, y, z) in Corners)
            {
                var key = (i + x, j + y, k + z);
                if (!found.TryGetValue(key, out var n))
                {
                    found[key] = n = points.Count;
                    points.Add(At(i + x, j + y, k + z));
                }
                cells.Add(n);
            }
        }
        if (cells.Count == 0)
            throw new ArgumentException("形が要素より薄く、網目を作れません。要素の幅を小さくしてください。", nameof(h));

        // 1つの要素にしか属さない面が表面である。
        int[][] sides = [[0, 3, 2, 1], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]];
        var faces = new Dictionary<(int, int, int, int), (int Count, int[] Nodes)>();
        for (var e = 0; e < cells.Count / 8; e++)
            foreach (var side in sides)
            {
                int[] nodes = [.. side.Select(a => cells[8 * e + a])];
                var sorted = nodes.Order().ToArray();
                var key = (sorted[0], sorted[1], sorted[2], sorted[3]);
                faces[key] = (faces.GetValueOrDefault(key).Count + 1, nodes);
            }
        var surface = faces.Values.Where(f => f.Count == 1).SelectMany(f => f.Nodes).ToHashSet();

        var aim = points.ToArray();
        foreach (var n in surface)
            aim[n] = Onto(look, aim[n], 4);
        // 表面の節点を寄せ、内側の節点は辺でつながる節点の平均へならす。
        var neighbors = Neighbors(points.Count, cells);
        var moved = points.ToArray();
        foreach (var n in surface)
            moved[n] = aim[n];
        for (var turn = 0; turn < 10; turn++)
            for (var n = 0; n < moved.Length; n++)
                if (!surface.Contains(n))
                    moved[n] = neighbors[n].Aggregate(new Vector3D(), (sum, m) => sum + moved[m]) * (1.0 / neighbors[n].Count);

        // つぶれた要素の節点を、元の格子の位置へ半分ずつ戻す。元の格子はつぶれていないので、必ず終わる。
        var share = Enumerable.Repeat(1.0, points.Count).ToArray();
        Vector3D Now(int n) => points[n] + (moved[n] - points[n]) * share[n];
        for (var turn = 0; ; turn++)
        {
            var bad = new HashSet<int>();
            for (var e = 0; e < cells.Count / 8; e++)
                if (Crushed(cells, e, Now))
                    for (var b = 0; b < 8; b++)
                        bad.Add(cells[8 * e + b]);
            if (bad.Count == 0)
                break;
            foreach (var n in bad)
                share[n] = turn < 8 ? share[n] * 0.6 : 0;
        }
        // 表面の節点を戻した所は、形が表面から出入りする（丸い形では、接触の固さが大きくずれる）。表面に1層を足して作り直す。
        var off = surface.Any(n => share[n] < 1 && Math.Abs(look(Now(n)).Distance) > 0.01 * h);
        if (off && Layered(look, points, cells, [.. faces.Values.Where(f => f.Count == 1).Select(f => f.Nodes)], aim) is { } layered)
            return layered;
        return new([.. Enumerable.Range(0, points.Count).Select(Now)], [.. cells]);
    }

    /// <summary>
    /// 格子の表面に要素を1層足し、外側の節点をすべて形の表面に置く。格子の段の角は、1つの要素の2つの面がどちらも表面になるとつぶれるが、
    /// 層を足すと、どの要素も表面の面が1つだけになる。外側の節点は表面に沿ってならし（形の角は動かさない）、内側の節点は周りの平均に置く。
    /// それでもつぶれる要素があれば null。
    /// </summary>
    private static FemMesh? Layered(Func<Vector3D, (double Distance, Vector3D Normal)> look, List<Vector3D> points, List<int> core, int[][] faces, Vector3D[] aim)
    {
        var surface = faces.SelectMany(f => f).Distinct().Order().ToArray();
        var around = surface.ToDictionary(n => n, _ => new HashSet<int>());
        foreach (var face in faces)
            for (var a = 0; a < 4; a++)
            {
                around[face[a]].Add(face[(a + 1) % 4]);
                around[face[(a + 1) % 4]].Add(face[a]);
            }
        var at = aim.ToList();
        var smooth = surface.Where(n => around[n].All(m => Vector3D.Dot(look(aim[n]).Normal, look(aim[m]).Normal) > 0.7)).ToArray();
        var skin = aim.ToArray();
        for (var turn = 0; turn < 30; turn++)
            foreach (var n in smooth)
                skin[n] = Onto(look, around[n].Aggregate(new Vector3D(), (sum, m) => sum + skin[m]) * (1.0 / around[n].Count), 2);

        var outer = new Dictionary<int, int>();
        var cells = new List<int>(core);
        foreach (var n in surface)
        {
            outer[n] = at.Count;
            at.Add(skin[n]);
            at[n] = points[n];
        }
        foreach (var face in faces)
        {
            cells.AddRange(face);
            cells.AddRange(face.Select(n => outer[n]));
        }
        var neighbors = Neighbors(at.Count, cells);
        for (var turn = 0; turn < 30; turn++)
            for (var n = 0; n < points.Count; n++)
                at[n] = neighbors[n].Aggregate(new Vector3D(), (sum, m) => sum + at[m]) * (1.0 / neighbors[n].Count);
        for (var e = 0; e < cells.Count / 8; e++)
            if (Crushed(cells, e, n => at[n]))
                return null;
        return new([.. at], [.. cells]);
    }

    private static Vector3D Onto(Func<Vector3D, (double Distance, Vector3D Normal)> look, Vector3D p, int turns)
    {
        for (var turn = 0; turn < turns; turn++)
        {
            var (distance, normal) = look(p);
            p -= normal * distance;
        }
        return p;
    }

    /// <summary>節点ごとの、要素の辺でつながる節点。</summary>
    private static HashSet<int>[] Neighbors(int count, List<int> cells)
    {
        var neighbors = Enumerable.Range(0, count).Select(_ => new HashSet<int>()).ToArray();
        for (var e = 0; e < cells.Count / 8; e++)
            for (var a = 0; a < 8; a++)
            {
                var (p, q, r) = Frames[a];
                foreach (var b in new[] { p, q, r })
                    neighbors[cells[8 * e + a]].Add(cells[8 * e + b]);
            }
        return neighbors;
    }

    private static bool Crushed(List<int> cells, int e, Func<int, Vector3D> at)
    {
        for (var a = 0; a < 8; a++)
        {
            var (p, q, r) = Frames[a];
            var o = at(cells[8 * e + a]);
            Vector3D u = at(cells[8 * e + p]) - o, v = at(cells[8 * e + q]) - o, w = at(cells[8 * e + r]) - o;
            if (!(Vector3D.Dot(u, Vector3D.Cross(v, w)) >= Quality * u.Length * v.Length * w.Length))
                return true;
        }
        return false;
    }

    /// <summary>網目が占める体積。</summary>
    public double Volume()
    {
        double total = 0;
        for (var e = 0; e < Cells.Length / 8; e++)
            for (var g = 0; g < 8; g++)
            {
                var (x, y, z) = Corners[g];
                Vector3D at = new Vector3D(2 * x - 1, 2 * y - 1, 2 * z - 1) * (1 / Math.Sqrt(3)), u = default, v = default, w = default;
                for (var a = 0; a < 8; a++)
                {
                    var (i, j, k) = Corners[a];
                    double sx = 2 * i - 1, sy = 2 * j - 1, sz = 2 * k - 1, fx = 1 + sx * at.X, fy = 1 + sy * at.Y, fz = 1 + sz * at.Z;
                    var p = Points[Cells[8 * e + a]];
                    u += p * (sx * fy * fz / 8);
                    v += p * (sy * fx * fz / 8);
                    w += p * (sz * fx * fy / 8);
                }
                total += Vector3D.Dot(u, Vector3D.Cross(v, w));
            }
        return total;
    }
}
