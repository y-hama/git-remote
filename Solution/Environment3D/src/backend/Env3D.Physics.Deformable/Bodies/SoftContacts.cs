using Env3D.Core.Mathematics;

namespace Env3D.Physics.Deformable.Bodies;

/// <summary>
/// 変形体の接触 (設計 05 §3.3)。変形体の表面の頂点を、固定物と剛体の符号付き距離で調べ、
/// 貫通を位置の拘束で戻す (剛体とは逆質量で分け合う)。摩擦は位置の上での静止・動摩擦 (Müller 2020 §3.5)。
/// 変形体どうしは SoftSoftContacts (表面の頂点と三角形)。
/// </summary>
internal sealed class SoftContacts
{
    private int[] _nodes = [];
    private int[] _owner = [];   // 頂点 → 変形体の番号
    private SoftBodies? _for;

    /// <summary>直近のサブステップで接していた頂点の数 (確認用)。</summary>
    public int ContactCount { get; private set; }

    /// <summary>直近のサブステップで接していた (頂点, 相手) の組 (熱のやり取りに使う。相手は剛体 ≥ 0、固定物 −1−j)。</summary>
    public List<(int Node, int Other)> HeatContacts { get; } = [];

    /// <summary>直近のサブステップで変形体どうしが接していた (頂点, 相手の三角形の頂点, 重心座標の重み)。</summary>
    public List<(int Node, int T0, int T1, int T2, Vec3d W)> SoftSoftHeat => _pairs.HeatContacts;

    private void Prepare(SoftBodies soft)
    {
        if (ReferenceEquals(_for, soft)) return;
        _for = soft;
        var nodes = new List<int>(); var owner = new List<int>();
        for (int bi = 0; bi < soft.Bodies.Length; bi++)
            foreach (int v in soft.Bodies[bi].Surface.Distinct().Order()) { nodes.Add(v); owner.Add(bi); }
        _nodes = [.. nodes]; _owner = [.. owner];
    }

    public void Solve(BodiesState b, Vec3d[] sxOld, Vec3d[] xOld, Quatd[] qOld, bool[] corrected)
    {
        var soft = b.Soft;
        Prepare(soft);
        int count = 0;
        HeatContacts.Clear();
        for (int k = 0; k < _nodes.Length; k++)
        {
            int i = _nodes[k];
            double wi = soft.InvMass[i];
            if (wi <= 0) continue;
            var mat = soft.Bodies[_owner[k]].Material;
            for (int s = 0; s < b.Statics.Count; s++) count += Collide(b, -1 - s, i, wi, mat, sxOld, xOld, qOld, corrected, HeatContacts) ? 1 : 0;
            for (int r = 0; r < b.Count; r++)
                if (ShapeSdf.HasSdf(b.Shapes[r])) count += Collide(b, r, i, wi, mat, sxOld, xOld, qOld, corrected, HeatContacts) ? 1 : 0;
        }
        _pairs.Solve(b, sxOld);
        ContactCount = count + _pairs.ContactCount;
    }

    private readonly SoftSoftContacts _pairs = new();

    private static bool Collide(BodiesState b, int c, int i, double wi, Core.Scene.PhysicalMaterialComponent mat,
        Vec3d[] sxOld, Vec3d[] xOld, Quatd[] qOld, bool[] corrected, List<(int, int)> heat)
    {
        var soft = b.Soft;
        var local = ContactSolver.ToBody(b, c, soft.X[i]);
        double d = ShapeSdf.Distance(ContactSolver.Shape(b, c), local, out var nl);
        if (d >= 0) return false;
        heat.Add((i, c));
        var n = ContactSolver.Rot(b, c).Rotate(nl);
        var p = soft.X[i];
        var r = p - ContactSolver.Pos(b, c);
        double wc = ContactSolver.W(b, c, r, n);
        double dl = -d / (wi + wc);
        soft.X[i] += n * (dl * wi);
        if (c >= 0) { ContactSolver.ApplyPositional(b, c, r, n * -dl); corrected[c] = true; }
        // 摩擦: 接触点に対する頂点の接線方向のずれを、静止なら全部、滑りなら μk·dl まで戻す
        var m2 = ContactSolver.Mat(b, c);
        double muS = 0.5 * (mat.StaticFriction + m2.StaticFriction), muK = 0.5 * (mat.DynamicFriction + m2.DynamicFriction);
        var lp = ContactSolver.ToBody(b, c, soft.X[i]);
        var cp = ContactSolver.FromBody(b, c, lp);
        var cpOld = ContactSolver.FromBodyOld(b, c, lp, xOld, qOld);
        var dp = (soft.X[i] - sxOld[i]) - (cp - cpOld);
        var dpt = dp - n * Vec3d.Dot(dp, n);
        double len = dpt.Length;
        if (len < 1e-300) return true;
        var t = dpt * (1 / len);
        double wt = wi + ContactSolver.W(b, c, r, t);
        double dlt = len / wt;
        if (dlt > muS * dl) dlt = Math.Min(dlt, muK * dl);
        soft.X[i] -= t * (dlt * wi);
        if (c >= 0) ContactSolver.ApplyPositional(b, c, r, t * dlt);
        return true;
    }
}
