using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Geometry.Mesh;

namespace Env3D.Physics.Deformable.Bodies;

/// <summary>
/// 形の符号付き距離 (局所座標、外が正) と、接触に使う特徴点 (設計 05 §3.3)。
/// 接触は「一方の特徴点 (半径付きの点) を他方の符号付き距離で調べる」を両向きに行う。
/// 特徴点: 球 = 中心 (半径 R)、カプセル = 軸の両端 (半径 R)、箱 = 8 頂点、円柱 = 上下の縁の 16 点ずつ、メッシュ = 頂点。
/// 箱どうしの辺と辺の接触は拾わない (近似。05 §5 の「接触点の削減」に含める)。
/// </summary>
public static class ShapeSdf
{
    public static bool HasSdf(ShapeComponent s) => s.Kind is "sphere" or "box" or "capsule" or "cylinder" or "plane";

    /// <summary>符号付き距離と外向きの法線 (局所)。</summary>
    public static double Distance(ShapeComponent s, Vec3d p, out Vec3d n)
    {
        switch (s.Kind)
        {
            case "sphere":
            {
                double l = p.Length;
                n = l > 1e-300 ? p * (1 / l) : new Vec3d(0, 1, 0);
                return l - s.Radius;
            }
            case "capsule":
            {
                var c = new Vec3d(0, Math.Clamp(p.Y, -s.HalfHeight, s.HalfHeight), 0);
                var d = p - c; double l = d.Length;
                n = l > 1e-300 ? d * (1 / l) : new Vec3d(1, 0, 0);
                return l - s.Radius;
            }
            case "box":
            {
                var h = s.HalfExtents;
                var q = new Vec3d(Math.Abs(p.X) - h.X, Math.Abs(p.Y) - h.Y, Math.Abs(p.Z) - h.Z);
                if (q.X > 0 || q.Y > 0 || q.Z > 0)
                {
                    var o = new Vec3d(Math.Max(q.X, 0) * Math.Sign(p.X), Math.Max(q.Y, 0) * Math.Sign(p.Y), Math.Max(q.Z, 0) * Math.Sign(p.Z));
                    double l = o.Length;
                    n = o * (1 / l);
                    return l;
                }
                // 内側: いちばん近い面
                if (q.X >= q.Y && q.X >= q.Z) { n = new Vec3d(p.X >= 0 ? 1 : -1, 0, 0); return q.X; }
                if (q.Y >= q.Z) { n = new Vec3d(0, p.Y >= 0 ? 1 : -1, 0); return q.Y; }
                n = new Vec3d(0, 0, p.Z >= 0 ? 1 : -1); return q.Z;
            }
            case "cylinder":
            {
                double rxz = Math.Sqrt(p.X * p.X + p.Z * p.Z);
                var radial = rxz > 1e-300 ? new Vec3d(p.X / rxz, 0, p.Z / rxz) : new Vec3d(1, 0, 0);
                double dr = rxz - s.Radius, dy = Math.Abs(p.Y) - s.HalfHeight;
                var axial = new Vec3d(0, p.Y >= 0 ? 1 : -1, 0);
                if (dr > 0 && dy > 0)
                {
                    double l = Math.Sqrt(dr * dr + dy * dy);
                    n = (radial * dr + axial * dy) * (1 / l);
                    return l;
                }
                if (dr > dy) { n = radial; return dr; }
                n = axial; return dy;
            }
            case "plane":
                n = new Vec3d(0, 1, 0);
                return p.Y;
            default:
                n = new Vec3d(0, 1, 0);
                return double.PositiveInfinity;
        }
    }

    /// <summary>箱のいちばん近い面の法線 (外の点でも辺・角の斜めの向きにしない)。角どうしが重なる積み重ねで横に押さないため。</summary>
    public static Vec3d BoxFaceNormal(ShapeComponent s, Vec3d p)
    {
        var h = s.HalfExtents;
        double qx = Math.Abs(p.X) - h.X, qy = Math.Abs(p.Y) - h.Y, qz = Math.Abs(p.Z) - h.Z;
        if (qx >= qy && qx >= qz) return new Vec3d(p.X >= 0 ? 1 : -1, 0, 0);
        if (qy >= qz) return new Vec3d(0, p.Y >= 0 ? 1 : -1, 0);
        return new Vec3d(0, 0, p.Z >= 0 ? 1 : -1);
    }

    /// <summary>点 c (相手の重心など) の向きにある箱の面の法線 (各軸を半分の大きさで割って最大の軸)。</summary>
    public static Vec3d BoxFaceToward(ShapeComponent s, Vec3d c)
    {
        var h = s.HalfExtents;
        double ax = Math.Abs(c.X) / h.X, ay = Math.Abs(c.Y) / h.Y, az = Math.Abs(c.Z) / h.Z;
        if (ax >= ay && ax >= az) return new Vec3d(c.X >= 0 ? 1 : -1, 0, 0);
        if (ay >= az) return new Vec3d(0, c.Y >= 0 ? 1 : -1, 0);
        return new Vec3d(0, 0, c.Z >= 0 ? 1 : -1);
    }

    /// <summary>特徴点 (局所、半径)。</summary>
    public static (Vec3d P, double R)[] Features(ShapeComponent s, MeshAsset? mesh)
    {
        switch (s.Kind)
        {
            case "sphere": return [(Vec3d.Zero, s.Radius)];
            case "capsule": return [(new Vec3d(0, s.HalfHeight, 0), s.Radius), (new Vec3d(0, -s.HalfHeight, 0), s.Radius)];
            case "box":
            {
                var h = s.HalfExtents;
                var f = new (Vec3d, double)[8];
                for (int i = 0; i < 8; i++) f[i] = (new Vec3d((i & 1) == 0 ? -h.X : h.X, (i & 2) == 0 ? -h.Y : h.Y, (i & 4) == 0 ? -h.Z : h.Z), 0);
                return f;
            }
            case "cylinder":
            {
                const int k = 16;
                var f = new (Vec3d, double)[2 * k];
                for (int i = 0; i < k; i++)
                {
                    double a = 2 * Math.PI * i / k;
                    f[i] = (new Vec3d(s.Radius * Math.Cos(a), s.HalfHeight, s.Radius * Math.Sin(a)), 0);
                    f[k + i] = (new Vec3d(s.Radius * Math.Cos(a), -s.HalfHeight, s.Radius * Math.Sin(a)), 0);
                }
                return f;
            }
            case "mesh" when mesh is not null: return [.. mesh.Vertices.Select(v => (v, 0.0))];
            default: return [];
        }
    }
}

/// <summary>1 つの接触。X を +N へ、Y を −N へ押す。添字は動く物体なら 0 以上、固定物なら −1−j。</summary>
internal struct Contact
{
    public int X, Y;
    /// <summary>接触点 (各物体の主軸系、重心から)。</summary>
    public Vec3d LocalX, LocalY;
    public Vec3d N;
    public double LambdaN, LambdaT;
    /// <summary>接触前の法線方向の相対速度 (反発に使う)。</summary>
    public double VnPre;
    public double E, MuS, MuK;
    /// <summary>反発の段で加えた法線の力積。</summary>
    public double JN;
    /// <summary>法線の補正量 (組の中でまとめてかける前の値)。</summary>
    public double Pending;
}

/// <summary>
/// 剛体の接触・摩擦・反発 (設計 05 §3.3、Müller ら 2020 §3.5)。
/// 広域判定はステップごとに軸並べ (x 軸で並べて重なりを調べる、余裕は速度 × dt)、狭域判定はサブステップごと。
/// 位置: 貫通を戻す (法線)、静止摩擦 (接線のずれを μs λn まで戻す)。速度: 動摩擦 (μk |fn| h まで減速) と反発 (e、遅いときは 0)。
/// </summary>
internal sealed class ContactSolver
{
    private readonly List<(int A, int B)> _pairs = [];
    private readonly List<Contact> _contacts = [];
    private (Vec3d P, double R)[][] _features = [];
    private (Vec3d P, double R)[][] _staticFeatures = [];
    private BodiesState? _for;

    public int ContactCount => _contacts.Count;
    internal IReadOnlyList<Contact> ContactList => _contacts;
    public IReadOnlyList<(int A, int B)> Pairs => _pairs;

    /// <summary>接触の候補を捨てる (すべて保存系で、接触を数えないとき)。</summary>
    public void ClearPairs() { _pairs.Clear(); _lastJ = []; }

    private void Prepare(BodiesState b)
    {
        if (ReferenceEquals(_for, b) && _features.Length == b.Count) return;
        _for = b;
        _features = [.. Enumerable.Range(0, b.Count).Select(i => ShapeSdf.Features(b.Shapes[i], b.Meshes[i]))];
        _staticFeatures = [.. b.Statics.Select(s => ShapeSdf.Features(s.Shape, s.Mesh))];
        // 形の原点からの外接球の半径 (特徴点の凸包が形を覆うため)
        _bound = [.. _features.Select(f => f.Length == 0 ? double.PositiveInfinity : f.Max(x => x.P.Length + x.R))];
    }

    private double[] _bound = [];

    /// <summary>2 つの箱が分離軸 (15 本) で離れているか。</summary>
    private bool BoxesSeparated(BodiesState b, int i, int j)
    {
        var qa = _orient[i]; var qb = _orient[j];
        var ha = b.Shapes[i].HalfExtents; var hb = b.Shapes[j].HalfExtents;
        Span<Vec3d> A = [qa.Rotate(new Vec3d(1, 0, 0)), qa.Rotate(new Vec3d(0, 1, 0)), qa.Rotate(new Vec3d(0, 0, 1))];
        Span<Vec3d> B = [qb.Rotate(new Vec3d(1, 0, 0)), qb.Rotate(new Vec3d(0, 1, 0)), qb.Rotate(new Vec3d(0, 0, 1))];
        var t = _origin[j] - _origin[i];
        bool Sep(Vec3d L, ReadOnlySpan<Vec3d> A, ReadOnlySpan<Vec3d> B)
        {
            double l2 = L.LengthSquared;
            if (l2 < 1e-20) return false;
            double ra = ha.X * Math.Abs(Vec3d.Dot(A[0], L)) + ha.Y * Math.Abs(Vec3d.Dot(A[1], L)) + ha.Z * Math.Abs(Vec3d.Dot(A[2], L));
            double rb = hb.X * Math.Abs(Vec3d.Dot(B[0], L)) + hb.Y * Math.Abs(Vec3d.Dot(B[1], L)) + hb.Z * Math.Abs(Vec3d.Dot(B[2], L));
            double m = 1e-9 * Math.Sqrt(l2);
            return Math.Abs(Vec3d.Dot(t, L)) > ra + rb + m;
        }
        for (int k = 0; k < 3; k++) if (Sep(A[k], A, B) || Sep(B[k], A, B)) return true;
        for (int k = 0; k < 3; k++) for (int l = 0; l < 3; l++) if (Sep(Vec3d.Cross(A[k], B[l]), A, B)) return true;
        return false;
    }

    /// <summary>y の形の符号付き距離で、x の外接球が y から離れているか。</summary>
    private bool Apart(BodiesState b, int x, int y)
    {
        var sy = b.Shapes[y];
        if (!ShapeSdf.HasSdf(sy)) return false;
        return ShapeSdf.Distance(sy, _orient[y].Conjugate.Rotate(_origin[x] - _origin[y]), out _) > _bound[x] + 1e-9;
    }
    private Vec3d[] _origin = [];
    private Quatd[] _orient = [];

    // ---- 物体へのアクセス (動く物体 i ≥ 0、固定物 −1−j) ----

    internal static Vec3d Pos(BodiesState b, int i) => i >= 0 ? b.Position[i] : b.Statics[-1 - i].Position;
    internal static Quatd Rot(BodiesState b, int i) => i >= 0 ? b.Rotation[i] : b.Statics[-1 - i].Rotation;
    internal static ShapeComponent Shape(BodiesState b, int i) => i >= 0 ? b.Shapes[i] : b.Statics[-1 - i].Shape;
    internal static PhysicalMaterialComponent Mat(BodiesState b, int i) => i >= 0 ? b.Materials[i] : b.Statics[-1 - i].Material;

    /// <summary>形の局所 → 世界。動く物体は主軸系から形の局所へ戻す。</summary>
    private static (Vec3d P, Quatd Q) ShapePose(BodiesState b, int i)
    {
        if (i < 0) return (Pos(b, i), Rot(b, i));
        var (p, q) = b.Pose(i);
        return (p, q);
    }

    private static Vec3d ApplyInvInertia(BodiesState b, int i, Vec3d v)
    {
        if (i < 0) return Vec3d.Zero;
        var q = b.Rotation[i];
        var l = q.Conjugate.Rotate(v);
        var inv = b.InvInertia[i];
        return q.Rotate(new Vec3d(l.X * inv.X, l.Y * inv.Y, l.Z * inv.Z));
    }

    private static double InvMass(BodiesState b, int i) => i >= 0 ? b.InvMass[i] : 0;

    internal static double W(BodiesState b, int i, Vec3d r, Vec3d n)
    {
        if (i < 0) return 0;
        var rn = Vec3d.Cross(r, n);
        return b.InvMass[i] + Vec3d.Dot(rn, ApplyInvInertia(b, i, rn));
    }

    private static void Accumulate(BodiesState b, int i, Vec3d r, Vec3d p, int bA, ref Vec3d dxA, ref Vec3d dthA, ref Vec3d dxB, ref Vec3d dthB)
    {
        if (i < 0) return;
        var dx = p * b.InvMass[i];
        var dth = ApplyInvInertia(b, i, Vec3d.Cross(r, p));
        if (i == bA) { dxA += dx; dthA += dth; } else { dxB += dx; dthB += dth; }
    }

    private static void ApplyDelta(BodiesState b, int i, Vec3d dx, Vec3d dth, bool[] corrected)
    {
        if (i < 0) return;
        b.Position[i] += dx;
        var q = b.Rotation[i];
        var dq = new Quatd(dth.X, dth.Y, dth.Z, 0) * q;
        b.Rotation[i] = new Quatd(q.X + 0.5 * dq.X, q.Y + 0.5 * dq.Y, q.Z + 0.5 * dq.Z, q.W + 0.5 * dq.W).Normalized();
        corrected[i] = true;
    }

    /// <summary>位置の補正 (Müller 2020 式 6〜9)。</summary>
    internal static void ApplyPositional(BodiesState b, int i, Vec3d r, Vec3d p)
    {
        if (i < 0) return;
        b.Position[i] += p * b.InvMass[i];
        var dw = ApplyInvInertia(b, i, Vec3d.Cross(r, p));
        var q = b.Rotation[i];
        var dq = new Quatd(dw.X, dw.Y, dw.Z, 0) * q;
        b.Rotation[i] = new Quatd(q.X + 0.5 * dq.X, q.Y + 0.5 * dq.Y, q.Z + 0.5 * dq.Z, q.W + 0.5 * dq.W).Normalized();
    }

    internal static void ApplyImpulse(BodiesState b, int i, Vec3d r, Vec3d p)
    {
        if (i < 0) return;
        b.Velocity[i] += p * b.InvMass[i];
        b.AngularVelocity[i] += ApplyInvInertia(b, i, Vec3d.Cross(r, p));
    }

    private static Vec3d VelAt(BodiesState b, int i, Vec3d r) => i < 0 ? Vec3d.Zero : b.Velocity[i] + Vec3d.Cross(b.AngularVelocity[i], r);

    // ---- 広域判定 ----

    /// <summary>重なりうる組を作る (ステップごと)。margin は速度 × dt に足す余裕。</summary>
    public void Broadphase(BodiesState b, double dt)
    {
        Prepare(b);
        _pairs.Clear();
        int n = b.Count;
        var lo = new double[n]; var hi = new double[n]; var order = new int[n];
        var box = new Aabb[n];
        for (int i = 0; i < n; i++)
        {
            double r = b.Size(i) + b.Velocity[i].Length * dt + b.Size(i) * 0.1;
            var c = b.Position[i];
            box[i] = new Aabb(c - new Vec3d(r, r, r), c + new Vec3d(r, r, r));
            lo[i] = box[i].Min.X; hi[i] = box[i].Max.X; order[i] = i;
        }
        Array.Sort(order, (x, y) => lo[x] != lo[y] ? lo[x].CompareTo(lo[y]) : x.CompareTo(y));
        for (int a = 0; a < n; a++)
        {
            int i = order[a];
            for (int c = a + 1; c < n && lo[order[c]] <= hi[i]; c++)
            {
                int j = order[c];
                if (Overlap(box[i], box[j])) _pairs.Add((Math.Min(i, j), Math.Max(i, j)));
            }
        }
        for (int s = 0; s < b.Statics.Count; s++)
        {
            var sb = StaticBounds(b.Statics[s]);
            for (int i = 0; i < n; i++)
                if (Overlap(box[i], sb)) _pairs.Add((i, -1 - s));
        }
        _pairs.Sort((p, q) => p.A != q.A ? p.A.CompareTo(q.A) : q.B.CompareTo(p.B));   // 決定的な順
        _lastJ = new double[_pairs.Count];
    }

    private static bool Overlap(Aabb a, Aabb b) =>
        a.Min.X <= b.Max.X && b.Min.X <= a.Max.X && a.Min.Y <= b.Max.Y && b.Min.Y <= a.Max.Y && a.Min.Z <= b.Max.Z && b.Min.Z <= a.Max.Z;

    private static Aabb StaticBounds(StaticCollider s)
    {
        if (s.Shape.Kind == "plane")
            return new Aabb(new Vec3d(double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity), new Vec3d(double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity));
        double r = s.Shape.Kind switch
        {
            "sphere" => s.Shape.Radius,
            "box" => s.Shape.HalfExtents.Length,
            "cylinder" => Math.Sqrt(s.Shape.Radius * s.Shape.Radius + s.Shape.HalfHeight * s.Shape.HalfHeight),
            "capsule" => s.Shape.Radius + s.Shape.HalfHeight,
            "mesh" when s.Mesh is { } m => Math.Max(m.Bounds.Max.Length, m.Bounds.Min.Length),
            _ => double.PositiveInfinity,
        };
        return new Aabb(s.Position - new Vec3d(r, r, r), s.Position + new Vec3d(r, r, r));
    }

    // ---- 狭域判定 (サブステップごと) ----

    public void Narrowphase(BodiesState b, Vec3d[] vOld, Vec3d[] wOld, Vec3d[] xOld, Quatd[] qOld)
    {
        _contacts.Clear();
        _groups.Clear();
        _groupPair.Clear();
        if (_lastJ.Length != _pairs.Count) _lastJ = new double[_pairs.Count];
        int np = _pairs.Count;
        if (_origin.Length < b.Count) { _origin = new Vec3d[b.Count]; _orient = new Quatd[b.Count]; }
        for (int i = 0; i < b.Count; i++) (_origin[i], _orient[i]) = b.Pose(i);
        int chunks = np < 512 ? 1 : Math.Min(Environment.ProcessorCount * 4, np / 128);
        while (_chunkContacts.Count < chunks) { _chunkContacts.Add([]); _chunkGroups.Add([]); }
        void Run(int k)
        {
            var list = _chunkContacts[k]; var groups = _chunkGroups[k];
            list.Clear(); groups.Clear();
            int from = (int)((long)np * k / chunks), to = (int)((long)np * (k + 1) / chunks);
            for (int g = from; g < to; g++)
            {
                var (a, c) = _pairs[g];
                if (a >= 0 && c >= 0)
                {
                    // 外接球が離れていれば接触しない (広域判定はステップごとで余裕が大きいため、ここで多くを捨てる)
                    var d = _origin[a] - _origin[c];
                    double rr = _bound[a] + _bound[c] + 1e-9;
                    if (d.LengthSquared > rr * rr) continue;
                    // 一方の形から、もう一方の外接球の中心までの距離が半径より大きければ接触しない
                    if (Apart(b, a, c) || Apart(b, c, a)) continue;
                    if (b.Shapes[a].Kind == "box" && b.Shapes[c].Kind == "box" && BoxesSeparated(b, a, c)) continue;
                }
                else if (a >= 0 && b.Statics[-1 - c].Shape.Kind == "plane")
                {
                    var s = b.Statics[-1 - c];
                    if (Vec3d.Dot(s.Rotation.Rotate(new Vec3d(0, 1, 0)), _origin[a] - s.Position) > _bound[a] + 1e-9) continue;
                }
                int start = list.Count;
                AddContacts(list, b, a, c, vOld, wOld, xOld, qOld);
                AddContacts(list, b, c, a, vOld, wOld, xOld, qOld);
                if (list.Count > start) groups.Add((start, list.Count - start, g));
            }
        }
        if (chunks == 1) Run(0); else Parallel.For(0, chunks, Run);
        // 決まった順につなぐ (並列でも結果は同じ)
        for (int k = 0; k < chunks; k++)
        {
            int off = _contacts.Count;
            foreach (var (s, cnt, g) in _chunkGroups[k]) _groups.Add((s + off, cnt, g));
            _contacts.AddRange(_chunkContacts[k]);
        }
        _groupPair.AddRange(_pairs);
    }

    private readonly List<List<Contact>> _chunkContacts = [];
    private readonly List<List<(int, int, int)>> _chunkGroups = [];

    /// <summary>同じ組の接触のまとまり (摩擦は組ごとに、合計の押し付けで判定する)。</summary>
    private readonly List<(int Start, int Count, int Pair)> _groups = [];
    private readonly List<(int, int)> _groupPair = [];
    /// <summary>組ごとの、前のサブステップの法線の力積の合計 (λn/h + 反発の力積)。静止摩擦の判定に使う。</summary>
    private double[] _lastJ = [];

    /// <summary>サブステップの始めの、形の局所 → 世界。</summary>
    private static (Vec3d P, Quatd Q) ShapePoseOld(BodiesState b, int i, Vec3d[] xOld, Quatd[] qOld)
    {
        if (i < 0) return (Pos(b, i), Rot(b, i));
        var q = (qOld[i] * b.Frame[i].Conjugate).Normalized();
        return (xOld[i] - q.Rotate(b.Com[i]), q);
    }

    /// <summary>x の特徴点を y の符号付き距離で調べる。</summary>
    private void AddContacts(List<Contact> output, BodiesState b, int x, int y, Vec3d[] vOld, Vec3d[] wOld, Vec3d[] xOld, Quatd[] qOld)
    {
        var sy = Shape(b, y);
        if (!ShapeSdf.HasSdf(sy)) return;
        var feats = x >= 0 ? _features[x] : _staticFeatures[-1 - x];
        if (feats.Length == 0) return;
        var (px, qx) = ShapePose(b, x);
        var (py, qy) = ShapePose(b, y);
        var (pxo, qxo) = ShapePoseOld(b, x, xOld, qOld);
        var (pyo, qyo) = ShapePoseOld(b, y, xOld, qOld);
        var mx = Mat(b, x); var my = Mat(b, y);
        foreach (var (f, r) in feats)
        {
            var pw = px + qx.Rotate(f);
            var pl = qy.Conjugate.Rotate(pw - py);
            double d = ShapeSdf.Distance(sy, pl, out var nl);
            if (d - r > 1e-12) continue;
            // 法線: サブステップの始めに外にあったなら、そのときの位置で決める (角どうしが重なるときの向きの曖昧さを避ける)。
            // 箱はそのとき最も近い面を選び、深さもその面に沿って測る (同じ大きさの箱を積むと角が側面のちょうど上に乗り、最も近い面では深さ 0 になるため)
            var plOld = qyo.Conjugate.Rotate(pxo + qxo.Rotate(f) - pyo);
            bool wasOutside = ShapeSdf.Distance(sy, plOld, out var nlOld) > 0;
            if (sy.Kind == "box")
            {
                // 前に外なら その位置で、前から中なら相手の重心の向きで (面の大きさで割って) 面を選ぶ
                var cx = qy.Conjugate.Rotate(px - py);
                nl = wasOutside ? ShapeSdf.BoxFaceNormal(sy, plOld) : ShapeSdf.BoxFaceToward(sy, cx);
                d = Vec3d.Dot(pl, nl) - Math.Abs(Vec3d.Dot(sy.HalfExtents, nl));
                if (ShapeSdf.Distance(sy, pl, out _) - r > 1e-12) continue;   // 箱から離れていれば接触しない
            }
            else if (wasOutside) nl = nlOld;
            if (d - r >= 0) continue;
            var n = qy.Rotate(nl);
            var onX = pw - n * r;
            var onY = pw - n * d;
            var ct = new Contact
            {
                X = x, Y = y, N = n,
                LocalX = ToBody(b, x, onX), LocalY = ToBody(b, y, onY),
                E = Math.Min(mx.Restitution, my.Restitution),
                MuS = Math.Sqrt(mx.StaticFriction * my.StaticFriction),
                MuK = Math.Sqrt(mx.DynamicFriction * my.DynamicFriction),
            };
            var rx = onX - Pos(b, x); var ry = onY - Pos(b, y);
            var vx = x >= 0 ? vOld[x] + Vec3d.Cross(wOld[x], rx) : Vec3d.Zero;
            var vy = y >= 0 ? vOld[y] + Vec3d.Cross(wOld[y], ry) : Vec3d.Zero;
            ct.VnPre = Vec3d.Dot(n, vx - vy);
            output.Add(ct);
        }
    }

    /// <summary>世界の点 → 物体の主軸系 (重心から)。固定物は形の局所。</summary>
    internal static Vec3d ToBody(BodiesState b, int i, Vec3d w) => Rot(b, i).Conjugate.Rotate(w - Pos(b, i));
    internal static Vec3d FromBody(BodiesState b, int i, Vec3d l) => Pos(b, i) + Rot(b, i).Rotate(l);
    internal static Vec3d FromBodyOld(BodiesState b, int i, Vec3d l, Vec3d[] xOld, Quatd[] qOld) =>
        i < 0 ? FromBody(b, i, l) : xOld[i] + qOld[i].Rotate(l);

    // ---- 解決 ----

    private bool _reverse;

    public void SolvePositions(BodiesState b, Vec3d[] xOld, Quatd[] qOld, bool[] corrected, double h)
    {
        var span = System.Runtime.InteropServices.CollectionsMarshal.AsSpan(_contacts);
        // 法線 (貫通を戻す)。組の中の接触はまとめて求めてから平均してかける (ヤコビ型)。1 点ずつ順に直すと角を軸に揺れて横に歩くため。
        // 組どうしは順に解き、ずれがたまらないようサブステップごとに前から・後ろからを交互にする
        _reverse = !_reverse;
        for (int gg = 0; gg < _groups.Count; gg++)
        {
            var (start, count, _) = _groups[_reverse ? _groups.Count - 1 - gg : gg];
            int pen = 0;
            for (int k = start; k < start + count; k++)
            {
                ref var c = ref span[k];
                c.Pending = 0;
                var pX = FromBody(b, c.X, c.LocalX); var pY = FromBody(b, c.Y, c.LocalY);
                double d = Vec3d.Dot(pX - pY, c.N);
                if (d >= 0) continue;
                double w = W(b, c.X, pX - Pos(b, c.X), c.N) + W(b, c.Y, pY - Pos(b, c.Y), c.N);
                if (w <= 0) continue;
                c.Pending = -d / w;
                pen++;
            }
            if (pen == 0) continue;
            double share = 1.0 / pen;
            // 補正量を物体ごとに合計して最後に一度にかける (順にかけると回転の 2 次の誤差が残り、速度に変わって揺れが増える)
            int bA = span[start].X, bB = span[start].Y;
            Vec3d dxA = Vec3d.Zero, dxB = Vec3d.Zero, dthA = Vec3d.Zero, dthB = Vec3d.Zero;
            for (int k = start; k < start + count; k++)
            {
                ref var c = ref span[k];
                if (c.Pending <= 0) continue;
                double dl = c.Pending * share;
                var pX = FromBody(b, c.X, c.LocalX); var pY = FromBody(b, c.Y, c.LocalY);
                var rX = pX - Pos(b, c.X); var rY = pY - Pos(b, c.Y);
                c.LambdaN += dl;
                var px = c.N * dl;
                Accumulate(b, c.X, rX, px, bA, ref dxA, ref dthA, ref dxB, ref dthB);
                Accumulate(b, c.Y, rY, -px, bA, ref dxA, ref dthA, ref dxB, ref dthB);
            }
            ApplyDelta(b, bA, dxA, dthA, corrected);
            ApplyDelta(b, bB, dxB, dthB, corrected);
        }
        // 静止摩擦 (組ごと): 接触点の重心の接線方向のずれを、合計の λn × μs まで戻す
        foreach (var (start, count, pair) in _groups)
        {
            double ln = 0; Vec3d lx = Vec3d.Zero, ly = Vec3d.Zero, nsum = Vec3d.Zero; int used = 0;
            for (int k = start; k < start + count; k++)
            {
                ref var c = ref span[k];
                if (c.LambdaN <= 0) continue;
                // 向きを最初の接触 (X, Y) にそろえる
                bool same = c.X == span[start].X;
                ln += c.LambdaN; used++;
                lx += same ? c.LocalX : c.LocalY; ly += same ? c.LocalY : c.LocalX; nsum += same ? c.N : -c.N;
            }
            if (used == 0) continue;
            int X = span[start].X, Y = span[start].Y;
            lx *= 1.0 / used; ly *= 1.0 / used;
            var n = nsum.Normalized();
            // 面で接する組 (3 点以上) は、摩擦を並進だけで扱う (ずれも重心の動きで測る)。回転は面全体の法線の力が釣り合わせる。
            // 重心より下の点で回すと、回転と並進が入れ替わって這い下りや揺れの増大が起きるため
            bool patch = used >= 3;
            if (patch) { lx = Vec3d.Zero; ly = ToBody(b, Y, Pos(b, X)); }
            var pX = FromBody(b, X, lx); var pY = FromBody(b, Y, ly);
            var dp = (pX - FromBodyOld(b, X, lx, xOld, qOld)) - (pY - FromBodyOld(b, Y, ly, xOld, qOld));
            var dpt = dp - n * Vec3d.Dot(dp, n);
            double len = dpt.Length;
            if (len < 1e-300) continue;
            var t = dpt * (1 / len);
            var rX = patch ? Vec3d.Zero : pX - Pos(b, X); var rY = patch ? Vec3d.Zero : pY - Pos(b, Y);
            double wt = W(b, X, rX, t) + W(b, Y, rY, t);
            if (wt <= 0) continue;
            double dlt = len / wt;
            // 押し付けの強さ: このサブステップの λn と、前のサブステップの法線の力積 × h の大きい方
            if (dlt <= MuS(span[start]) * Math.Max(ln, _lastJ[pair] * h))
            {
                ApplyPositional(b, X, rX, t * -dlt);
                ApplyPositional(b, Y, rY, t * dlt);
                span[start].LambdaT = dlt;
            }
        }
    }

    private static double MuS(in Contact c) => c.MuS;

    public void SolveVelocities(BodiesState b, double h, Vec3d gravity)
    {
        var span = System.Runtime.InteropServices.CollectionsMarshal.AsSpan(_contacts);
        double slow = 2 * gravity.Length * h;
        // 反発 (法線方向)。組の中はまとめて求めて平均し、物体ごとに合計して一度にかける。ここで加えた法線の力積も摩擦の押し付けに数える
        foreach (var (start, count, _) in _groups)
        {
            int act = 0;
            for (int k = start; k < start + count; k++)
            {
                ref var c = ref span[k];
                c.JN = 0;
                if (c.LambdaN <= 0) continue;
                var pX = FromBody(b, c.X, c.LocalX); var pY = FromBody(b, c.Y, c.LocalY);
                var rX = pX - Pos(b, c.X); var rY = pY - Pos(b, c.Y);
                double vn = Vec3d.Dot(c.N, VelAt(b, c.X, rX) - VelAt(b, c.Y, rY));
                double e = Math.Abs(c.VnPre) <= slow ? 0 : c.E;
                double target = Math.Max(-e * c.VnPre, 0);
                if (vn >= target) continue;
                double w = W(b, c.X, rX, c.N) + W(b, c.Y, rY, c.N);
                if (w <= 0) continue;
                c.JN = (target - vn) / w;
                act++;
            }
            if (act == 0) continue;
            double share = 1.0 / act;
            int bA = span[start].X, bB = span[start].Y;
            Vec3d dvA = Vec3d.Zero, dvB = Vec3d.Zero, dwA = Vec3d.Zero, dwB = Vec3d.Zero;
            for (int k = start; k < start + count; k++)
            {
                ref var c = ref span[k];
                if (c.JN <= 0) continue;
                c.JN *= share;
                var rX = FromBody(b, c.X, c.LocalX) - Pos(b, c.X); var rY = FromBody(b, c.Y, c.LocalY) - Pos(b, c.Y);
                var p = c.N * c.JN;
                Accumulate(b, c.X, rX, p, bA, ref dvA, ref dwA, ref dvB, ref dwB);
                Accumulate(b, c.Y, rY, -p, bA, ref dvA, ref dwA, ref dvB, ref dwB);
            }
            if (bA >= 0) { b.Velocity[bA] += dvA; b.AngularVelocity[bA] += dwA; }
            if (bB >= 0) { b.Velocity[bB] += dvB; b.AngularVelocity[bB] += dwB; }
        }
        // 動摩擦 (組ごと、静止摩擦で止めなかった組): 接線の速度を μk × (法線の力積) まで減らす
        Array.Clear(_lastJ);
        foreach (var (start, count, pair) in _groups)
        {
            double jn0 = 0;
            for (int k = start; k < start + count; k++) if (span[k].LambdaN > 0) jn0 += span[k].LambdaN / h + span[k].JN;
            _lastJ[pair] = jn0;
            if (span[start].LambdaT > 0) continue;
            double jn = 0; Vec3d lx = Vec3d.Zero, ly = Vec3d.Zero, nsum = Vec3d.Zero; int used = 0;
            for (int k = start; k < start + count; k++)
            {
                ref var c = ref span[k];
                if (c.LambdaN <= 0) continue;
                bool same = c.X == span[start].X;
                jn += c.LambdaN / h + c.JN; used++;
                lx += same ? c.LocalX : c.LocalY; ly += same ? c.LocalY : c.LocalX; nsum += same ? c.N : -c.N;
            }
            if (used == 0) continue;
            int X = span[start].X, Y = span[start].Y;
            lx *= 1.0 / used; ly *= 1.0 / used;
            var n = nsum.Normalized();
            var rX = FromBody(b, X, lx) - Pos(b, X); var rY = FromBody(b, Y, ly) - Pos(b, Y);
            var v = VelAt(b, X, rX) - VelAt(b, Y, rY);
            if (used >= 3) { rX = Vec3d.Zero; rY = Vec3d.Zero; v = VelAt(b, X, rX) - VelAt(b, Y, rY); }   // 面の接触は並進だけ (静止摩擦と同じ)
            var vt = v - n * Vec3d.Dot(n, v);
            double vtLen = vt.Length;
            if (vtLen < 1e-300) continue;
            var t = vt * (1 / vtLen);
            double w = W(b, X, rX, t) + W(b, Y, rY, t);
            if (w <= 0) continue;
            double dv = Math.Min(span[start].MuK * jn * w, vtLen);
            var p = t * (-dv / w);
            ApplyImpulse(b, X, rX, p);
            ApplyImpulse(b, Y, rY, -p);
        }
    }
}
