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
        return e;
    }

    public static double PotentialEnergy(BodiesState b)
    {
        double e = 0;
        for (int i = 0; i < b.Count; i++) e -= b.Mass[i] * Vec3d.Dot(b.Gravity, b.Position[i]);
        var s = b.Soft;
        for (int i = 0; i < s.NodeCount; i++)
            if (s.InvMass[i] > 0) e -= 1 / s.InvMass[i] * Vec3d.Dot(b.Gravity, s.X[i]);
        return e;
    }

    public static double TotalEnergy(BodiesState b) => KineticEnergy(b) + PotentialEnergy(b) + b.Soft.ElasticEnergy();

    public static Vec3d Momentum(BodiesState b)
    {
        var p = Vec3d.Zero;
        for (int i = 0; i < b.Count; i++) p += b.Velocity[i] * b.Mass[i];
        var s = b.Soft;
        for (int i = 0; i < s.NodeCount; i++)
            if (s.InvMass[i] > 0) p += s.V[i] * (1 / s.InvMass[i]);
        return p;
    }

    public static double TotalMass(BodiesState b) =>
        b.Mass.Sum() + b.Soft.Bodies.Sum(x => x.Mass);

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

    /// <summary>いちばん深いめり込み (m)。剛体の特徴点と変形体の表面の頂点を、相手の符号付き距離で調べる。</summary>
    public static double MaxPenetration(BodiesState b, (Vec3d P, double R)[][] features)
    {
        double worst = 0;
        double DepthAt(Vec3d w, double r, int self)
        {
            double d = 0;
            void Test(int id)
            {
                var shape = ContactSolver.Shape(b, id);
                if (!ShapeSdf.HasSdf(shape)) return;
                double dist = ShapeSdf.Distance(shape, ContactSolver.ToBody(b, id, w), out _) - r;
                if (-dist > d) d = -dist;
            }
            for (int j = 0; j < b.Statics.Count; j++) Test(-1 - j);   // 固定物は −1−j
            for (int c = 0; c < b.Count; c++) if (c != self) Test(c);
            return d;
        }
        for (int i = 0; i < b.Count; i++)
            foreach (var (p, r) in features[i])
                worst = Math.Max(worst, DepthAt(b.Position[i] + b.Rotation[i].Rotate(p), r, i));
        var s = b.Soft;
        foreach (var body in s.Bodies)
            foreach (int v in body.Surface.Distinct())
                worst = Math.Max(worst, DepthAt(s.X[v], 0, int.MinValue));
        return worst;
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
        return BodiesMonitoring.TotalEnergy(b) + b.Dissipated - b.ExternalWork;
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
        return b.Gravity == Vec3d.Zero && b.Statics.Count == 0 && b.Drag is null && !b.MomentumReset;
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
