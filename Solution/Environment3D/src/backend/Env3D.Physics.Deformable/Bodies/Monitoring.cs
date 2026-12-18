using Env3D.Core.Mathematics;
using Env3D.Simulation.Modules;

namespace Env3D.Physics.Deformable.Bodies;

/// <summary>
/// 物体モジュールの監視量 (設計 05 §5)。
/// - energyBalance: 運動 + 重力の位置 + 弾性エネルギー + 散逸量 − 外からの仕事。散逸量はステップごとのエネルギーの減少分
///   (接触・摩擦・減衰・XPBD の数値散逸をまとめたもの)。初期値 − これまでの最小として数えるので、最小から勝手に増えた分が誤差として出る。
///   引っ張り中のステップの増減は、外からの仕事として数える。
/// - momentum: 重力がなく、固定物も引っ張りもないときだけ評価する (それ以外は対象外)。
/// - penetration: いちばん深いめり込み (物体の大きさに対する比)。
/// </summary>
public static class BodiesMonitoring
{
    public static double KineticEnergy(BodiesState b)
    {
        double e = 0;
        for (int i = 0; i < b.Count; i++)
        {
            e += 0.5 * b.Mass[i] * b.Velocity[i].LengthSquared;
            var wl = b.Rotation[i].Conjugate.Rotate(b.AngularVelocity[i]);
            var inv = b.InvInertia[i];
            e += 0.5 * ((inv.X > 0 ? wl.X * wl.X / inv.X : 0) + (inv.Y > 0 ? wl.Y * wl.Y / inv.Y : 0) + (inv.Z > 0 ? wl.Z * wl.Z / inv.Z : 0));
        }
        var s = b.Soft;
        for (int i = 0; i < s.NodeCount; i++)
            if (s.InvMass[i] > 0) e += 0.5 / s.InvMass[i] * s.V[i].LengthSquared;
        var c = b.Clouds;
        for (int i = 0; i < c.Count; i++) e += 0.5 * c.M[i] * c.V[i].LengthSquared;
        return e;
    }

    public static double PotentialEnergy(BodiesState b)
    {
        double e = 0;
        for (int i = 0; i < b.Count; i++) e -= b.Mass[i] * Vec3d.Dot(b.Gravity, b.Position[i]);
        var s = b.Soft;
        for (int i = 0; i < s.NodeCount; i++)
            if (s.InvMass[i] > 0) e -= 1 / s.InvMass[i] * Vec3d.Dot(b.Gravity, s.X[i]);
        if (b.Gravity != Vec3d.Zero)
            for (int i = 0; i < b.Clouds.Count; i++) e -= b.Clouds.M[i] * Vec3d.Dot(b.Gravity, b.Clouds.X[i]);
        // 剛体どうしのクーロン力の位置エネルギー
        for (int i = 0; i < b.Count; i++)
        {
            if (b.Charge.Length == 0 || b.Charge[i] == 0) continue;
            for (int j = i + 1; j < b.Count; j++)
                if (b.Charge[j] != 0) e += b.CoulombK * b.Charge[i] * b.Charge[j] / (b.Position[i] - b.Position[j]).Length;
        }
        return e + Gravitation.Potential(b);
    }

    public static double TotalEnergy(BodiesState b) => KineticEnergy(b) + PotentialEnergy(b) + b.Soft.ElasticEnergy();

    public static Vec3d Momentum(BodiesState b)
    {
        var p = Vec3d.Zero;
        for (int i = 0; i < b.Count; i++) p += b.Velocity[i] * b.Mass[i];
        var s = b.Soft;
        for (int i = 0; i < s.NodeCount; i++)
            if (s.InvMass[i] > 0) p += s.V[i] * (1 / s.InvMass[i]);
        for (int i = 0; i < b.Clouds.Count; i++) p += b.Clouds.M[i] * b.Clouds.V[i];
        return p;
    }

    /// <summary>原点まわりの角運動量 (並進 + 剛体の自転、世界系)。</summary>
    public static Vec3d AngularMomentum(BodiesState b)
    {
        var l = Vec3d.Zero;
        for (int i = 0; i < b.Count; i++)
        {
            l += b.Mass[i] * Vec3d.Cross(b.Position[i], b.Velocity[i]);
            var q = b.Rotation[i]; var inv = b.InvInertia[i];
            var wl = q.Conjugate.Rotate(b.AngularVelocity[i]);
            l += q.Rotate(new Vec3d(inv.X > 0 ? wl.X / inv.X : 0, inv.Y > 0 ? wl.Y / inv.Y : 0, inv.Z > 0 ? wl.Z / inv.Z : 0));
        }
        var s = b.Soft;
        for (int i = 0; i < s.NodeCount; i++)
            if (s.InvMass[i] > 0) l += (1 / s.InvMass[i]) * Vec3d.Cross(s.X[i], s.V[i]);
        for (int i = 0; i < b.Clouds.Count; i++) l += b.Clouds.M[i] * Vec3d.Cross(b.Clouds.X[i], b.Clouds.V[i]);
        return l;
    }

    /// <summary>重心と重心の速度。</summary>
    public static (Vec3d X, Vec3d V) CenterOfMass(BodiesState b)
    {
        var x = Vec3d.Zero; var v = Vec3d.Zero; double m = 0;
        for (int i = 0; i < b.Count; i++) { x += b.Mass[i] * b.Position[i]; v += b.Mass[i] * b.Velocity[i]; m += b.Mass[i]; }
        var s = b.Soft;
        for (int i = 0; i < s.NodeCount; i++)
            if (s.InvMass[i] > 0) { double mi = 1 / s.InvMass[i]; x += mi * s.X[i]; v += mi * s.V[i]; m += mi; }
        for (int i = 0; i < b.Clouds.Count; i++) { double mi = b.Clouds.M[i]; x += mi * b.Clouds.X[i]; v += mi * b.Clouds.V[i]; m += mi; }
        return m > 0 ? (x / m, v / m) : (Vec3d.Zero, Vec3d.Zero);
    }

    /// <summary>外力がない系か (一様重力・固定物・引っ張りがない)。運動量・角運動量・重心の監視の対象。</summary>
    public static bool Isolated(BodiesState b) =>
        b.Gravity == Vec3d.Zero && b.Statics.Count == 0 && b.Drag is null && !b.MomentumReset;

    /// <summary>角運動量・重心の基準を今の状態で取り直す。</summary>
    public static void ResetReferences(BodiesState b)
    {
        b.AngularRef = AngularMomentum(b);
        (b.ComRef, b.ComVelRef) = CenterOfMass(b);
        b.ComTime = b.Elapsed;
    }

    public static double TotalMass(BodiesState b) =>
        b.Mass.Sum() + b.Soft.Bodies.Sum(x => x.Mass) + b.Clouds.M.Sum();

    /// <summary>いちばん小さい物体の大きさ (めり込みの比の分母)。</summary>
    public static double MinSize(BodiesState b)
    {
        double m = double.PositiveInfinity;
        for (int i = 0; i < b.Count; i++) m = Math.Min(m, b.Size(i));
        var s = b.Soft;
        foreach (var body in s.Bodies)
        {
            var lo = new Vec3d(double.MaxValue, double.MaxValue, double.MaxValue); var hi = -lo;
            for (int i = body.NodeStart; i < body.NodeStart + body.NodeCount; i++) { var x = s.X[i]; lo = new(Math.Min(lo.X, x.X), Math.Min(lo.Y, x.Y), Math.Min(lo.Z, x.Z)); hi = new(Math.Max(hi.X, x.X), Math.Max(hi.Y, x.Y), Math.Max(hi.Z, x.Z)); }
            m = Math.Min(m, (hi - lo).Length / 2);
        }
        return double.IsFinite(m) && m > 0 ? m : 1;
    }

    /// <summary>
    /// いちばん深いめり込み (m)。剛体の特徴点と変形体の表面の頂点を、相手の符号付き距離で調べる。
    /// 相手の動く物体は、外接球 (中心 Position、半径 Size) に点が届くものだけを調べる (S13-T02)。外接球の外の点は
    /// 符号付き距離が外接球までの距離以上なので、めり込みの深さは 0 以下になり、結果 (最大値) は総当たりと同じ。
    /// </summary>
    public static double MaxPenetration(BodiesState b, (Vec3d P, double R)[][] features)
    {
        int n = b.Count;
        // 符号付き距離のある動く物体を X 座標の順に並べる (点の近くの物体だけを二分探索で取り出す)
        var order = new List<int>(n);
        for (int c = 0; c < n; c++) if (ShapeSdf.HasSdf(b.Shapes[c])) order.Add(c);
        order.Sort((p, q) => b.Position[p].X.CompareTo(b.Position[q].X) is var k && k != 0 ? k : p.CompareTo(q));
        var xs = new double[order.Count];
        var reach = new double[order.Count];
        double maxReach = 0;
        for (int k = 0; k < order.Count; k++)
        {
            xs[k] = b.Position[order[k]].X;
            reach[k] = b.Size(order[k]);
            maxReach = Math.Max(maxReach, reach[k]);
        }
        var statics = new List<int>();
        for (int j = 0; j < b.Statics.Count; j++) if (ShapeSdf.HasSdf(b.Statics[j].Shape)) statics.Add(-1 - j);   // 固定物は −1−j

        double DepthAt(Vec3d w, double r, int self)
        {
            double d = 0;
            void Test(int id)
            {
                double dist = ShapeSdf.Distance(ContactSolver.Shape(b, id), ContactSolver.ToBody(b, id, w), out _) - r;
                if (-dist > d) d = -dist;
            }
            foreach (int id in statics) Test(id);
            double lo = w.X - r - maxReach, hi = w.X + r + maxReach;
            int k0 = LowerBound(xs, lo);
            for (int k = k0; k < xs.Length && xs[k] <= hi; k++)
            {
                int c = order[k];
                if (c == self) continue;
                double lim = reach[k] + r;
                if ((w - b.Position[c]).LengthSquared >= lim * lim) continue;
                Test(c);
            }
            return d;
        }

        // 物体ごと・頂点ごとの最大を並列に求め、最後に最大をとる (最大は順に依らないので決定的)
        var worstBody = new double[n];
        Parallel.For(0, n, i =>
        {
            double w0 = 0;
            foreach (var (p, r) in features[i])
                w0 = Math.Max(w0, DepthAt(b.Position[i] + b.Rotation[i].Rotate(p), r, i));
            worstBody[i] = w0;
        });
        double worst = 0;
        foreach (var v in worstBody) worst = Math.Max(worst, v);
        var s = b.Soft;
        foreach (var body in s.Bodies)
        {
            var verts = body.Surface.Distinct().ToArray();
            var wv = new double[verts.Length];
            Parallel.For(0, verts.Length, k => wv[k] = DepthAt(s.X[verts[k]], 0, int.MinValue));
            foreach (var v in wv) worst = Math.Max(worst, v);
        }
        return worst;
    }

    private static int LowerBound(double[] a, double v)
    {
        int lo = 0, hi = a.Length;
        while (lo < hi)
        {
            int mid = (lo + hi) >>> 1;
            if (a[mid] < v) lo = mid + 1; else hi = mid;
        }
        return lo;
    }
}

internal sealed class EnergyBalanceInvariant(double scale) : IInvariant
{
    public string Key => "deformable.energyBalance";
    public string DisplayName => "エネルギー収支 (物体)";
    public InvariantKind Kind => InvariantKind.Balance;
    public double Scale(IModuleState s) => scale;
    public double Evaluate(IModuleState s)
    {
        var b = (BodiesState)s;
        return BodiesMonitoring.TotalEnergy(b) + b.Dissipated - b.ExternalWork - b.CouplingWork;
    }
}

/// <summary>熱エネルギーの収支 (S08-T06): Σ C T + 外へ出た熱 − 液体から受け取った熱 (S09-T05) が一定。</summary>
internal sealed class ThermalEnergyBalanceInvariant(double scale) : IInvariant
{
    public string Key => "stat.energyBalance";
    public string DisplayName => "エネルギー収支 (熱)";
    public InvariantKind Kind => InvariantKind.Balance;
    public double Scale(IModuleState s) => scale;
    public double Evaluate(IModuleState s)
    {
        var t = ((BodiesState)s).Thermal;
        return t.Energy() + t.HeatOut - t.HeatIn;
    }
}

/// <summary>温度の範囲 (S08-T06): 負や非有限の温度の数 (0 であるべき)。</summary>
internal sealed class TemperatureRangeInvariant : IInvariant
{
    public string Key => "stat.temperatureRange";
    public string DisplayName => "温度の範囲 (0 K 以上・有限)";
    public InvariantKind Kind => InvariantKind.Constraint;
    public double Scale(IModuleState s) => 1;
    public double Evaluate(IModuleState s)
    {
        var t = ((BodiesState)s).Thermal;
        int bad = 0;
        foreach (var v in t.RigidT) if (!double.IsFinite(v) || v < 0) bad++;
        foreach (var v in t.NodeT) if (!double.IsFinite(v) || v < 0) bad++;
        return bad;
    }
}

internal sealed class MomentumInvariant : IInvariant
{
    public string Key => "deformable.momentum";
    public string DisplayName => "運動量 (物体)";
    public InvariantKind Kind => InvariantKind.Constraint;
    public bool IsApplicable(IModuleState s)
    {
        var b = (BodiesState)s;
        return BodiesMonitoring.Isolated(b);
    }
    /// <summary>全質量 × (運動量の基準の速さ、ただし 1 mm/s 以上)。</summary>
    public double Scale(IModuleState s)
    {
        var b = (BodiesState)s;
        double m = BodiesMonitoring.TotalMass(b);
        return Math.Max(b.MomentumScale, m * 1e-3);
    }
    /// <summary>基準 (対象になった時点の運動量) からのずれの大きさ。</summary>
    public double Evaluate(IModuleState s)
    {
        var b = (BodiesState)s;
        return (BodiesMonitoring.Momentum(b) - b.MomentumRef).Length;
    }
}

/// <summary>保存系 (経路 B) だけで動いている間の全エネルギー (06 §5 の classical.energy)。基準はその状態になった時点。</summary>
internal sealed class ConservedEnergyInvariant(double scale) : IInvariant
{
    public string Key => "classical.energy";
    public string DisplayName => "エネルギー (保存系)";
    public InvariantKind Kind => InvariantKind.Constraint;
    public bool IsApplicable(IModuleState s) => ((BodiesState)s).ConservedActive;
    public double Scale(IModuleState s) => scale;
    public double Evaluate(IModuleState s)
    {
        var b = (BodiesState)s;
        return Math.Abs(BodiesMonitoring.TotalEnergy(b) - b.ConservedRef);
    }
}

/// <summary>原点まわりの角運動量 (06 §5 の classical.angularMomentum)。外力がないときだけ。</summary>
internal sealed class AngularMomentumInvariant : IInvariant
{
    public string Key => "classical.angularMomentum";
    public string DisplayName => "角運動量 (物体)";
    public InvariantKind Kind => InvariantKind.Constraint;
    public bool IsApplicable(IModuleState s) => BodiesMonitoring.Isolated((BodiesState)s);
    /// <summary>|L| と (全質量 × 広がり × 1 mm/s) の大きい方。</summary>
    public double Scale(IModuleState s)
    {
        var b = (BodiesState)s;
        return Math.Max(b.AngularRef.Length, BodiesMonitoring.TotalMass(b) * BodiesMonitoring.MinSize(b) * 1e-3);
    }
    public double Evaluate(IModuleState s)
    {
        var b = (BodiesState)s;
        return (BodiesMonitoring.AngularMomentum(b) - b.AngularRef).Length;
    }
}

/// <summary>重心が等速直線運動すること (06 §5 の classical.centerOfMass)。外力がないときだけ。</summary>
internal sealed class CenterOfMassInvariant : IInvariant
{
    public string Key => "classical.centerOfMass";
    public string DisplayName => "重心の等速運動 (物体)";
    public InvariantKind Kind => InvariantKind.Constraint;
    public bool IsApplicable(IModuleState s) => BodiesMonitoring.Isolated((BodiesState)s);
    public double Scale(IModuleState s) => BodiesMonitoring.MinSize((BodiesState)s);
    public double Evaluate(IModuleState s)
    {
        var b = (BodiesState)s;
        var (x, _) = BodiesMonitoring.CenterOfMass(b);
        return (x - (b.ComRef + (b.Elapsed - b.ComTime) * b.ComVelRef)).Length;
    }
}

internal sealed class PenetrationInvariant : IInvariant
{
    private (Vec3d P, double R)[][]? _features;
    private BodiesState? _for;
    public string Key => "deformable.penetration";
    public string DisplayName => "めり込み (物体)";
    public InvariantKind Kind => InvariantKind.Constraint;
    public double Scale(IModuleState s) => BodiesMonitoring.MinSize((BodiesState)s);
    public double Evaluate(IModuleState s)
    {
        var b = (BodiesState)s;
        if (_features is null || !ReferenceEquals(_for, b) || _features.Length != b.Count)
        {
            _for = b;
            _features = [.. Enumerable.Range(0, b.Count).Select(i => ShapeSdf.Features(b.Shapes[i], b.Meshes[i]))];
        }
        return BodiesMonitoring.MaxPenetration(b, _features);
    }
}
