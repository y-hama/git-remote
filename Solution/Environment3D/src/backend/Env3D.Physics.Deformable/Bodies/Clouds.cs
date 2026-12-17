using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;

namespace Env3D.Physics.Deformable.Bodies;

/// <summary>
/// 粒子群 (設計 06 §3、S06-T09)。1 つのエンティティで多数の質点 (星・粒子) を表す。質点どうしは衝突せず、
/// 万有引力 (シーン設定の相互重力) と一様重力だけで、保存系の積分 (速度ベルレ) で動く。銀河・星団などの多体系に使う。
/// 位置・向きはエンティティの Transform、色は Material、全質量は totalMass。
/// </summary>
public sealed class ParticleCloudComponent
{
    public const string Name = "ParticleCloud";
    /// <summary>質点の数。</summary>
    public int Count { get; set; } = 1000;
    /// <summary>分布: plummer (プラマー球) / disk (薄い円盤) / uniform (一様な球)。</summary>
    public string Distribution { get; set; } = "plummer";
    /// <summary>大きさ (m)。プラマー球はスケール半径、円盤・一様な球は半径。</summary>
    public double Scale { get; set; } = 1;
    /// <summary>全質量 (kg)。質点 1 個はこれを Count で割った質量。</summary>
    public double TotalMass { get; set; } = 1;
    /// <summary>
    /// 初速度の与え方: equilibrium (力の釣り合った速度。プラマー球は等方な速度分布、円盤は円運動) / rest (静止)。
    /// </summary>
    public string Velocities { get; set; } = "equilibrium";
    /// <summary>全体の初速度 (m/s、世界座標)。</summary>
    public Vec3d Velocity { get; set; }
    /// <summary>重力の軟化長 (m)。近づいた質点どうしの力を和らげる。0 なら自動 (大きさ × 0.01)。</summary>
    public double Softening { get; set; }
    /// <summary>表示する球の半径 (m)。0 なら自動 (大きさ × 0.005)。物理には使わない。</summary>
    public double DisplayRadius { get; set; }
    /// <summary>乱数の種 (同じ種なら同じ配置)。</summary>
    public int Seed { get; set; } = 1;

    public double ResolvedSoftening => Softening > 0 ? Softening : 0.01 * Scale;
    public double ResolvedDisplayRadius => DisplayRadius > 0 ? DisplayRadius : 0.005 * Scale;

    public static readonly ComponentSchema Schema = new(Name, "粒子群",
    [
        new("count", "質点の数", FieldKind.Integer, Min: 1, Max: 2_000_000, Default: 1000),
        new("distribution", "分布", FieldKind.Enum, Default: "plummer", EnumValues: ["plummer", "disk", "uniform"],
            Description: "プラマー球 (星団・楕円銀河) / 薄い円盤 (円盤銀河) / 一様な球"),
        new("scale", "大きさ", FieldKind.Number, "m", Min: 0, Default: 1.0, Description: "プラマー球はスケール半径、円盤・一様な球は半径"),
        new("totalMass", "全質量", FieldKind.Number, "kg", Min: 0, Default: 1.0),
        new("velocities", "初速度の与え方", FieldKind.Enum, Default: "equilibrium", EnumValues: ["equilibrium", "rest"],
            Description: "釣り合い (プラマー球は等方な速度分布、円盤は内側の質量による円運動) / 静止"),
        new("velocity", "全体の初速度", FieldKind.Vector3, "m/s", Default: new[] { 0.0, 0.0, 0.0 }),
        new("softening", "軟化長", FieldKind.Number, "m", Min: 0, Default: 0.0, Description: "近づいた質点どうしの重力を和らげる長さ。0 で自動 (大きさの 1%)"),
        new("displayRadius", "表示の半径", FieldKind.Number, "m", Min: 0, Default: 0.0, Description: "見た目の球の半径。0 で自動 (大きさの 0.5%)。物理には使わない"),
        new("seed", "乱数の種", FieldKind.Integer, Min: 0, Default: 1),
    ]);
}

/// <summary>粒子群の状態 (すべての粒子群の質点を通しで持つ)。</summary>
public sealed class Clouds
{
    public sealed record Cloud(EntityId Entity, int Start, int Count, double DisplayRadius, double Softening, Vec3d Color);

    public Cloud[] Items = [];
    public Vec3d[] X = [], V = [];
    public double[] M = [];
    public int Count => M.Length;

    public Clouds Clone() => new() { Items = Items, X = [.. X], V = [.. V], M = M };

    /// <summary>いちばん大きい軟化長 (粒子群がなければ 0)。</summary>
    public double Softening => Items.Length == 0 ? 0 : Items.Max(c => c.Softening);

    /// <summary>シーンの粒子群から質点を作る (決定的: 同じ種なら同じ配置)。G は釣り合いの速度に使う。</summary>
    public static Clouds Build(IEnumerable<(EntityId Id, ParticleCloudComponent C, Transform World, Vec3d Color)> clouds, double g)
    {
        var items = new List<Cloud>();
        var x = new List<Vec3d>(); var v = new List<Vec3d>(); var m = new List<double>();
        foreach (var (id, c, w, color) in clouds)
        {
            if (c.Count < 1) throw new ArgumentException($"エンティティ {id}: 質点の数は 1 以上です");
            if (!(c.Scale > 0) || !(c.TotalMass > 0)) throw new ArgumentException($"エンティティ {id}: 大きさと全質量は正にしてください");
            items.Add(new Cloud(id, x.Count, c.Count, c.ResolvedDisplayRadius, c.ResolvedSoftening, color));
            Vec3d[] lx, lv;
            try { (lx, lv) = Generate(c, g); }
            catch (ArgumentException ex) { throw new ArgumentException($"エンティティ {id}: {ex.Message}"); }
            double mi = c.TotalMass / c.Count;
            for (int i = 0; i < c.Count; i++)
            {
                x.Add(w.Position + w.Rotation.Rotate(lx[i]));
                v.Add(c.Velocity + w.Rotation.Rotate(lv[i]));
                m.Add(mi);
            }
        }
        return new Clouds { Items = [.. items], X = [.. x], V = [.. v], M = [.. m] };
    }

    /// <summary>局所座標 (中心が原点、円盤は xz 面で +y まわりに回る) での位置と速度。</summary>
    public static (Vec3d[] X, Vec3d[] V) Generate(ParticleCloudComponent c, double g)
    {
        int n = c.Count;
        var rng = new Random(c.Seed);
        var x = new Vec3d[n]; var v = new Vec3d[n];
        double a = c.Scale, mTot = c.TotalMass;
        bool eq = c.Velocities == "equilibrium";
        switch (c.Distribution)
        {
            case "plummer":
            {
                // Aarseth, Hénon, Wielen (1974)。G = M = a = 1 の単位で作って戻す。半径は 20 a までに切る
                double vUnit = Math.Sqrt(g * mTot / a);
                for (int i = 0; i < n; i++)
                {
                    double r;
                    do r = 1 / Math.Sqrt(Math.Pow(rng.NextDouble(), -2.0 / 3) - 1); while (!(r <= 20));
                    x[i] = a * r * RandomDirection(rng);
                    if (!eq) continue;
                    double q;
                    while (true)
                    {
                        q = rng.NextDouble();
                        double y = 0.1 * rng.NextDouble();
                        if (y < q * q * Math.Pow(1 - q * q, 3.5)) break;
                    }
                    double speed = q * Math.Sqrt(2) * Math.Pow(1 + r * r, -0.25);
                    v[i] = vUnit * speed * RandomDirection(rng);
                }
                break;
            }
            case "disk":
            {
                // 面密度一様の薄い円盤 (厚さは半径の 2%)。円運動の速さは内側の質量 M(<r) = M r²/a² を中心に置いたとして √(G M(<r) / r)
                // (円盤の本当の回転曲線とは少し違うので、完全な釣り合いではない)
                for (int i = 0; i < n; i++)
                {
                    double r = a * Math.Sqrt(rng.NextDouble()), ph = 2 * Math.PI * rng.NextDouble();
                    double h = 0.02 * a * (rng.NextDouble() - 0.5);
                    x[i] = new Vec3d(r * Math.Cos(ph), h, r * Math.Sin(ph));
                    if (!eq || r == 0) continue;
                    double vc = Math.Sqrt(g * mTot * r / (a * a));
                    v[i] = vc * new Vec3d(Math.Sin(ph), 0, -Math.Cos(ph));   // +y まわりに反時計回り (上から見て)
                }
                break;
            }
            case "uniform":
            {
                // 一様な球。釣り合いの速度は与えない (等方な速度でビリアル比 1/2 にする: σ² = 3GM/(5a) / 3 を各成分に)
                double sigma = Math.Sqrt(g * mTot / (5 * a));
                for (int i = 0; i < n; i++)
                {
                    x[i] = a * Math.Cbrt(rng.NextDouble()) * RandomDirection(rng);
                    if (eq) v[i] = sigma * new Vec3d(Gauss(rng), Gauss(rng), Gauss(rng));
                }
                break;
            }
            default: throw new ArgumentException($"未知の分布 {c.Distribution}");
        }
        // 重心と重心速度を 0 に (全体の動きは Transform と velocity だけで決まるように)
        var xc = Vec3d.Zero; var vc0 = Vec3d.Zero;
        for (int i = 0; i < n; i++) { xc += x[i]; vc0 += v[i]; }
        xc /= n; vc0 /= n;
        for (int i = 0; i < n; i++) { x[i] -= xc; v[i] -= vc0; }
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
