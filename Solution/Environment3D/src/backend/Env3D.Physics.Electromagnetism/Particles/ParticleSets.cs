using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;

namespace Env3D.Physics.Electromagnetism.Particles;

/// <summary>
/// 荷電粒子群の状態 (すべての粒子群の粒子を通しで持つ。設計 07 §2)。
/// 速度は相対論的な u = γv (m/s) で持つ (07 §4。低速では u ≈ v)。
/// </summary>
public sealed class ParticleSets
{
    public sealed record Set(EntityId Entity, int Start, int Count, double Mass, double Charge, double DisplayRadius, Vec3d Color, bool Interacting = true, double Softening = 0);

    public Set[] Items = [];
    public Vec3d[] X = [], U = [];
    public int Count => X.Length;
    /// <summary>場を作る (粒子どうしの力を数える) 粒子があるか。</summary>
    public bool AnyInteracting => Items.Any(s => s.Interacting && s.Charge != 0);
    /// <summary>いちばん大きい軟化長 (場を作る粒子群から)。</summary>
    public double Softening => Items.Where(s => s.Interacting).Select(s => s.Softening).DefaultIfEmpty(0).Max();

    public ParticleSets Clone() => new() { Items = Items, X = [.. X], U = [.. U] };

    /// <summary>u = γv から γ (c は光速)。</summary>
    public static double Gamma(Vec3d u, double c) => Math.Sqrt(1 + u.LengthSquared / (c * c));

    /// <summary>シーンの粒子群から粒子を作る (決定的: 同じ種なら同じ配置)。</summary>
    public static ParticleSets Build(IEnumerable<(EntityId Id, ParticleSetComponent P, Transform World, Vec3d Color)> sets, PhysicalConstantsDocument k)
    {
        var items = new List<Set>();
        var x = new List<Vec3d>(); var u = new List<Vec3d>();
        foreach (var (id, p, w, color) in sets)
        {
            try
            {
                if (p.Count < 1) throw new ArgumentException("粒子の数は 1 以上です");
                if (!(p.Scale >= 0)) throw new ArgumentException("大きさは 0 以上にしてください");
                var (m, q) = p.Particle(k);
                if (!(m > 0) || !double.IsFinite(q)) throw new ArgumentException("質量は正、電荷は有限にしてください");
                items.Add(new Set(id, x.Count, p.Count, m, q, p.ResolvedDisplayRadius, color, p.Interacting, p.Softening));
                var (lx, lv) = Generate(p, m, k);
                for (int i = 0; i < p.Count; i++)
                {
                    var v = p.Velocity + w.Rotation.Rotate(lv[i]);
                    double b2 = v.LengthSquared / (k.C * k.C);
                    if (!(b2 < 1)) throw new ArgumentException("粒子の速さが光速以上です (全体の初速度・温度を下げてください)");
                    x.Add(w.Position + w.Rotation.Rotate(lx[i]));
                    u.Add(v / Math.Sqrt(1 - b2));
                }
            }
            catch (ArgumentException ex) { throw new ArgumentException($"エンティティ {id}: {ex.Message}"); }
        }
        return new ParticleSets { Items = [.. items], X = [.. x], U = [.. u] };
    }

    /// <summary>局所座標 (中心が原点) での位置と熱運動の速度 (全体の初速度は含まない)。</summary>
    public static (Vec3d[] X, Vec3d[] V) Generate(ParticleSetComponent p, double mass, PhysicalConstantsDocument k)
    {
        int n = p.Count;
        var rng = new Random(p.Seed);
        var x = new Vec3d[n]; var v = new Vec3d[n];
        double a = p.Scale;
        for (int i = 0; i < n; i++)
        {
            x[i] = p.Distribution switch
            {
                "point" => Vec3d.Zero,
                "sphere" => a * Math.Cbrt(rng.NextDouble()) * RandomDirection(rng),
                "box" => a * new Vec3d(2 * rng.NextDouble() - 1, 2 * rng.NextDouble() - 1, 2 * rng.NextDouble() - 1),
                "gaussian" => a * new Vec3d(Gauss(rng), Gauss(rng), Gauss(rng)),
                _ => throw new ArgumentException($"未知の分布 {p.Distribution}"),
            };
        }
        switch (p.Velocities)
        {
            case "rest": break;
            case "thermal":
            {
                // マクスウェル分布 (各成分が標準偏差 √(kT/m) の正規分布)。kT ≪ mc² のときの分布 (相対論的な温度は S08 で扱う)
                if (!(p.Temperature >= 0)) throw new ArgumentException("温度は 0 以上にしてください");
                double sigma = Math.Sqrt(k.KB * p.Temperature / mass);
                for (int i = 0; i < n; i++) v[i] = sigma * new Vec3d(Gauss(rng), Gauss(rng), Gauss(rng));
                break;
            }
            default: throw new ArgumentException($"未知の初速度の与え方 {p.Velocities}");
        }
        return (x, v);
    }

    private static Vec3d RandomDirection(Random rng)
    {
        double z = 2 * rng.NextDouble() - 1, ph = 2 * Math.PI * rng.NextDouble(), s = Math.Sqrt(1 - z * z);
        return new Vec3d(s * Math.Cos(ph), s * Math.Sin(ph), z);
    }

    private static double Gauss(Random rng)
    {
        double u = 1 - rng.NextDouble(), w = rng.NextDouble();
        return Math.Sqrt(-2 * Math.Log(u)) * Math.Cos(2 * Math.PI * w);
    }
}
