using Env3D.Core.Mathematics;

namespace Env3D.Physics.Deformable.Bodies;

/// <summary>
/// 変形体どうしの接触 (設計 05 §3.3、S05-T10)。一方の表面の頂点を、他方の表面の三角形と比べる (両向き)。
/// 頂点が三角形の裏側 (内側) にあり、その深さが厚み (表面の辺の長さ程度) 以内なら、頂点と三角形の 3 頂点を
/// 位置の拘束で押し戻す (三角形の点は重心座標で配分)。摩擦は SoftContacts と同じ位置の上での静止・動摩擦。
/// 近い三角形は、三角形の箱を登録した空間ハッシュで探す。同じ物体の表面どうし (自己接触) は扱わない。
/// </summary>
internal sealed class SoftSoftContacts
{
    private SoftBodies? _for;
    private int[][] _nodes = [];      // 物体ごとの表面の頂点
    private double _cell, _thickness;
    private readonly Dictionary<(int, int, int), List<int>> _grid = [];

    public int ContactCount { get; private set; }

    /// <summary>直近のサブステップで接していた (頂点, 相手の三角形の頂点, 重心座標の重み) (熱のやり取りに使う)。</summary>
    public List<(int Node, int T0, int T1, int T2, Vec3d W)> HeatContacts { get; } = [];

    private void Prepare(SoftBodies soft)
    {
        if (ReferenceEquals(_for, soft)) return;
        _for = soft;
        _nodes = [.. soft.Bodies.Select(b => b.Surface.Distinct().Order().ToArray())];
        // 格子と厚み: 表面の辺の長さの平均
        double sum = 0; int n = 0;
        foreach (var b in soft.Bodies)
            for (int k = 0; k + 2 < b.Surface.Length; k += 3)
                for (int e = 0; e < 3; e++) { sum += (soft.X[b.Surface[k + e]] - soft.X[b.Surface[k + (e + 1) % 3]]).Length; n++; }
        double edge = n > 0 ? sum / n : 1;
        _cell = 2 * edge;
        _thickness = edge;
    }

    public void Solve(BodiesState b, Vec3d[] sxOld)
    {
        var soft = b.Soft;
        int count = 0;
        HeatContacts.Clear();
        if (soft.Bodies.Length < 2) { ContactCount = 0; return; }
        Prepare(soft);
        var boxes = soft.Bodies.Select(body => Bounds(soft, body)).ToArray();
        for (int a = 0; a < soft.Bodies.Length; a++)
            for (int c = 0; c < soft.Bodies.Length; c++)
            {
                if (a == c) continue;
                // 箱が (厚みを足して) 重ならなければ調べない
                var (loA, hiA) = boxes[a]; var (loC, hiC) = boxes[c];
                double m = _thickness;
                if (loA.X > hiC.X + m || loC.X > hiA.X + m || loA.Y > hiC.Y + m || loC.Y > hiA.Y + m || loA.Z > hiC.Z + m || loC.Z > hiA.Z + m) continue;
                count += NodesAgainstSurface(b, a, c, sxOld);
            }
        ContactCount = count;
    }

    private static (Vec3d Lo, Vec3d Hi) Bounds(SoftBodies soft, SoftBodies.Body body)
    {
        var lo = new Vec3d(double.MaxValue, double.MaxValue, double.MaxValue); var hi = -lo;
        for (int i = body.NodeStart; i < body.NodeStart + body.NodeCount; i++)
        {
            var x = soft.X[i];
            lo = new(Math.Min(lo.X, x.X), Math.Min(lo.Y, x.Y), Math.Min(lo.Z, x.Z));
            hi = new(Math.Max(hi.X, x.X), Math.Max(hi.Y, x.Y), Math.Max(hi.Z, x.Z));
        }
        return (lo, hi);
    }

    private (int, int, int) Cell(Vec3d p) => ((int)Math.Floor(p.X / _cell), (int)Math.Floor(p.Y / _cell), (int)Math.Floor(p.Z / _cell));

    /// <summary>物体 a の表面の頂点を、物体 c の表面の三角形で押し戻す。</summary>
    private int NodesAgainstSurface(BodiesState b, int a, int c, Vec3d[] sxOld)
    {
        var soft = b.Soft;
        var surf = soft.Bodies[c].Surface;
        // c の三角形を格子に登録 (箱 + 厚み)
        foreach (var l in _grid.Values) l.Clear();
        for (int k = 0; k + 2 < surf.Length; k += 3)
        {
            var p0 = soft.X[surf[k]]; var p1 = soft.X[surf[k + 1]]; var p2 = soft.X[surf[k + 2]];
            var lo = new Vec3d(Math.Min(p0.X, Math.Min(p1.X, p2.X)), Math.Min(p0.Y, Math.Min(p1.Y, p2.Y)), Math.Min(p0.Z, Math.Min(p1.Z, p2.Z))) - new Vec3d(_thickness, _thickness, _thickness);
            var hi = new Vec3d(Math.Max(p0.X, Math.Max(p1.X, p2.X)), Math.Max(p0.Y, Math.Max(p1.Y, p2.Y)), Math.Max(p0.Z, Math.Max(p1.Z, p2.Z))) + new Vec3d(_thickness, _thickness, _thickness);
            var (x0, y0, z0) = Cell(lo); var (x1, y1, z1) = Cell(hi);
            for (int x = x0; x <= x1; x++)
                for (int y = y0; y <= y1; y++)
                    for (int z = z0; z <= z1; z++)
                    {
                        if (!_grid.TryGetValue((x, y, z), out var list)) _grid[(x, y, z)] = list = [];
                        list.Add(k);
                    }
        }
        var matA = soft.Bodies[a].Material; var matC = soft.Bodies[c].Material;
        double muS = 0.5 * (matA.StaticFriction + matC.StaticFriction), muK = 0.5 * (matA.DynamicFriction + matC.DynamicFriction);
        int count = 0;
        foreach (int i in _nodes[a])
        {
            double wi = soft.InvMass[i];
            if (!_grid.TryGetValue(Cell(soft.X[i]), out var cand) || cand.Count == 0) continue;
            // いちばん近い三角形
            double best = double.PositiveInfinity; int bk = -1; Vec3d bq = default, bw = default;
            foreach (int k in cand)
            {
                var q = ClosestOnTriangle(soft.X[i], soft.X[surf[k]], soft.X[surf[k + 1]], soft.X[surf[k + 2]], out var bary);
                double d2 = (soft.X[i] - q).LengthSquared;
                if (d2 < best) { best = d2; bk = k; bq = q; bw = bary; }
            }
            if (bk < 0) continue;
            int t0 = surf[bk], t1 = surf[bk + 1], t2 = surf[bk + 2];
            var n = Vec3d.Cross(soft.X[t1] - soft.X[t0], soft.X[t2] - soft.X[t0]);
            double nl = n.Length;
            if (nl < 1e-300) continue;
            n *= 1 / nl;
            double d = Vec3d.Dot(soft.X[i] - bq, n);
            if (d >= 0 || d < -_thickness) continue;   // 外側、または深すぎる (反対側の面などの取り違えを避ける)
            // 最も近い点が三角形の辺や角のとき、頂点は面の延長の下にあっても外側のことがある (箱の角の横など)。
            // 最も近い点への向きが面の法線とほぼ平行なときだけ内側とみなす
            if (-d < 0.9 * Math.Sqrt(best)) continue;
            double w = wi + bw.X * bw.X * soft.InvMass[t0] + bw.Y * bw.Y * soft.InvMass[t1] + bw.Z * bw.Z * soft.InvMass[t2];
            if (w <= 0) continue;
            double dl = -d / w;
            Push(soft, i, t0, t1, t2, bw, n * dl);
            HeatContacts.Add((i, t0, t1, t2, bw));
            count++;
            // 摩擦: 三角形の点に対する頂点の接線方向のずれ
            var q1 = soft.X[t0] * bw.X + soft.X[t1] * bw.Y + soft.X[t2] * bw.Z;
            var q0 = sxOld[t0] * bw.X + sxOld[t1] * bw.Y + sxOld[t2] * bw.Z;
            var dp = (soft.X[i] - sxOld[i]) - (q1 - q0);
            var dpt = dp - n * Vec3d.Dot(dp, n);
            double len = dpt.Length;
            if (len < 1e-300) continue;
            double dlt = len / w;
            if (dlt > muS * dl) dlt = Math.Min(dlt, muK * dl);
            Push(soft, i, t0, t1, t2, bw, dpt * (-dlt / len));
        }
        return count;
    }

    /// <summary>頂点に +p·w、三角形の頂点に −p·b·w をかける (運動量を保つ)。</summary>
    private static void Push(SoftBodies soft, int i, int t0, int t1, int t2, Vec3d bw, Vec3d p)
    {
        soft.X[i] += p * soft.InvMass[i];
        soft.X[t0] -= p * (bw.X * soft.InvMass[t0]);
        soft.X[t1] -= p * (bw.Y * soft.InvMass[t1]);
        soft.X[t2] -= p * (bw.Z * soft.InvMass[t2]);
    }

    /// <summary>三角形上の最も近い点 (Ericson, Real-Time Collision Detection 5.1.5)。bary は (a, b, c) の重み。</summary>
    internal static Vec3d ClosestOnTriangle(Vec3d p, Vec3d a, Vec3d b, Vec3d c, out Vec3d bary)
    {
        var ab = b - a; var ac = c - a; var ap = p - a;
        double d1 = Vec3d.Dot(ab, ap), d2 = Vec3d.Dot(ac, ap);
        if (d1 <= 0 && d2 <= 0) { bary = new(1, 0, 0); return a; }
        var bp = p - b;
        double d3 = Vec3d.Dot(ab, bp), d4 = Vec3d.Dot(ac, bp);
        if (d3 >= 0 && d4 <= d3) { bary = new(0, 1, 0); return b; }
        double vc = d1 * d4 - d3 * d2;
        if (vc <= 0 && d1 >= 0 && d3 <= 0) { double v = d1 / (d1 - d3); bary = new(1 - v, v, 0); return a + ab * v; }
        var cp = p - c;
        double d5 = Vec3d.Dot(ab, cp), d6 = Vec3d.Dot(ac, cp);
        if (d6 >= 0 && d5 <= d6) { bary = new(0, 0, 1); return c; }
        double vb = d5 * d2 - d1 * d6;
        if (vb <= 0 && d2 >= 0 && d6 <= 0) { double w = d2 / (d2 - d6); bary = new(1 - w, 0, w); return a + ac * w; }
        double va = d3 * d6 - d5 * d4;
        if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0)
        {
            double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
            bary = new(0, 1 - w, w);
            return b + (c - b) * w;
        }
        double denom = 1 / (va + vb + vc);
        double vv = vb * denom, ww = vc * denom;
        bary = new(1 - vv - ww, vv, ww);
        return a + ab * vv + ac * ww;
    }
}
