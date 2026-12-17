using Env3D.Core.Mathematics;
using Env3D.Core.Scene;

namespace Env3D.Physics.Electromagnetism.Fields;

/// <summary>
/// 外部の電場・磁場 (設計 07 §3)。エンティティの位置・向き (Transform) に置く。シーンの場はすべて足し合わせる。
/// 種類ごとに使う欄が違う (説明を参照)。
/// </summary>
public sealed class ElectromagneticFieldComponent
{
    public const string Name = "ElectromagneticField";
    /// <summary>uniform / pointCharge / plates / dipole / coil / mirror / expression。</summary>
    public string Kind { get; set; } = "uniform";
    /// <summary>一様: 電場 (V/m、世界座標)。</summary>
    public Vec3d E { get; set; }
    /// <summary>一様: 磁束密度 (T、世界座標)。</summary>
    public Vec3d B { get; set; }
    /// <summary>点電荷: 電荷 (C)。</summary>
    public double Charge { get; set; }
    /// <summary>平行板: +y 側の板の電位 − −y 側の板の電位 (V)。</summary>
    public double Voltage { get; set; }
    /// <summary>平行板: 板の間隔 (m)。</summary>
    public double Separation { get; set; } = 0.1;
    /// <summary>平行板: 板の半分の幅 (m、局所 x・z)。0 なら無限に広い。</summary>
    public double PlateHalfWidth { get; set; }
    /// <summary>磁気双極子: 磁気モーメント (A·m²、局所 +y 向き)。</summary>
    public double Moment { get; set; }
    /// <summary>コイル・磁気ミラー: 電流 (A、局所 +y から見て反時計回りが正。中心の磁場が +y 向き)。</summary>
    public double Current { get; set; }
    /// <summary>コイル・磁気ミラー: 半径 (m)。</summary>
    public double Radius { get; set; } = 0.1;
    /// <summary>磁気ミラー: 2 つのコイルの間隔 (m、局所 y = ±length/2 に置く)。</summary>
    public double Length { get; set; } = 1;
    /// <summary>式: 電場・磁束密度の各成分 (世界座標の x, y, z と時刻 t の式。空は 0)。</summary>
    public string Ex { get; set; } = "";
    public string Ey { get; set; } = "";
    public string Ez { get; set; } = "";
    public string Bx { get; set; } = "";
    public string By { get; set; } = "";
    public string Bz { get; set; } = "";

    public static readonly ComponentSchema Schema = new(Name, "外部の電磁場",
    [
        new("kind", "種類", FieldKind.Enum, Default: "uniform", EnumValues: ["uniform", "pointCharge", "plates", "dipole", "coil", "mirror", "expression"],
            Description: "一様 / 固定した点電荷 / 平行板 (局所 y が板の法線) / 磁気双極子 (局所 +y 向き) / 円電流のコイル (局所 y が軸) / 磁気ミラー (2 つのコイル) / 式"),
        new("e", "電場 (一様)", FieldKind.Vector3, "V/m", Default: new[] { 0.0, 0.0, 0.0 }),
        new("b", "磁束密度 (一様)", FieldKind.Vector3, "T", Default: new[] { 0.0, 0.0, 0.0 }),
        new("charge", "電荷 (点電荷)", FieldKind.Number, "C", Default: 0.0),
        new("voltage", "電圧 (平行板)", FieldKind.Number, "V", Default: 0.0, Description: "+y 側の板の電位 − −y 側の板の電位"),
        new("separation", "間隔 (平行板)", FieldKind.Number, "m", Min: 0, Default: 0.1),
        new("plateHalfWidth", "板の半幅 (平行板)", FieldKind.Number, "m", Min: 0, Default: 0.0, Description: "0 なら無限に広い板"),
        new("moment", "磁気モーメント (双極子)", FieldKind.Number, "A·m²", Default: 0.0),
        new("current", "電流 (コイル・ミラー)", FieldKind.Number, "A", Default: 0.0, Description: "+y から見て反時計回りが正"),
        new("radius", "半径 (コイル・ミラー)", FieldKind.Number, "m", Min: 0, Default: 0.1),
        new("length", "コイルの間隔 (ミラー)", FieldKind.Number, "m", Min: 0, Default: 1.0),
        new("ex", "Ex の式", FieldKind.Text, "V/m", Default: "", Description: "x, y, z (m、世界座標)、t (s)、pi, e と関数 sin cos tan exp log sqrt abs atan atan2 sinh cosh tanh min max、^ はべき乗"),
        new("ey", "Ey の式", FieldKind.Text, "V/m", Default: ""),
        new("ez", "Ez の式", FieldKind.Text, "V/m", Default: ""),
        new("bx", "Bx の式", FieldKind.Text, "T", Default: ""),
        new("by", "By の式", FieldKind.Text, "T", Default: ""),
        new("bz", "Bz の式", FieldKind.Text, "T", Default: ""),
    ]);
}

/// <summary>シーンの外部場の和を、位置と時刻で評価する。</summary>
public sealed class ExternalFields
{
    private abstract record Item
    {
        public abstract void Add(Vec3d x, double t, ref Vec3d e, ref Vec3d b);
    }

    private sealed record Uniform(Vec3d E, Vec3d B) : Item
    {
        public override void Add(Vec3d x, double t, ref Vec3d e, ref Vec3d b) { e += E; b += B; }
    }

    private sealed record PointCharge(Vec3d P, double K) : Item
    {
        public override void Add(Vec3d x, double t, ref Vec3d e, ref Vec3d b)
        {
            var r = x - P; double r2 = r.LengthSquared;
            if (r2 > 0) e += r * (K / (r2 * Math.Sqrt(r2)));
        }
    }

    private sealed record Plates(Vec3d P, Quatd Q, double Half, double HalfWidth, Vec3d Field) : Item
    {
        public override void Add(Vec3d x, double t, ref Vec3d e, ref Vec3d b)
        {
            var l = Q.Conjugate.Rotate(x - P);
            if (Math.Abs(l.Y) >= Half) return;
            if (HalfWidth > 0 && (Math.Abs(l.X) > HalfWidth || Math.Abs(l.Z) > HalfWidth)) return;
            e += Field;
        }
    }

    private sealed record Dipole(Vec3d P, Vec3d M, double Mu0) : Item
    {
        public override void Add(Vec3d x, double t, ref Vec3d e, ref Vec3d b)
        {
            var r = x - P; double r2 = r.LengthSquared;
            if (r2 == 0) return;
            double rl = Math.Sqrt(r2);
            var n = r / rl;
            b += (3 * Vec3d.Dot(M, n) * n - M) * (Mu0 / (4 * Math.PI * r2 * rl));
        }
    }

    /// <summary>円電流 (局所 y が軸、中心が Center)。楕円積分による厳密な式。</summary>
    private sealed record Loop(Vec3d P, Quatd Q, double Center, double A, double I, double Mu0) : Item
    {
        public override void Add(Vec3d x, double t, ref Vec3d e, ref Vec3d b)
        {
            var l = Q.Conjugate.Rotate(x - P);
            var (bRho, bAxis, rho) = LoopField(new Vec3d(l.X, l.Y - Center, l.Z), A, I, Mu0);
            var local = new Vec3d(rho > 0 ? bRho * l.X / rho : 0, bAxis, rho > 0 ? bRho * l.Z / rho : 0);
            b += Q.Rotate(local);
        }
    }

    private sealed record Formula(Expression[] F) : Item
    {
        public override void Add(Vec3d x, double t, ref Vec3d e, ref Vec3d b)
        {
            e += new Vec3d(F[0].Evaluate(x.X, x.Y, x.Z, t), F[1].Evaluate(x.X, x.Y, x.Z, t), F[2].Evaluate(x.X, x.Y, x.Z, t));
            b += new Vec3d(F[3].Evaluate(x.X, x.Y, x.Z, t), F[4].Evaluate(x.X, x.Y, x.Z, t), F[5].Evaluate(x.X, x.Y, x.Z, t));
        }
    }

    private Item[] _items = [];
    public bool IsEmpty => _items.Length == 0;
    /// <summary>時間で変わる場があるか (エネルギーの監視を保存量から収支に切り替える。07 §6)。</summary>
    public bool TimeDependent { get; private set; }

    public static ExternalFields Build(SceneDocument scene)
    {
        var k = scene.Settings.Constants;
        var items = new List<Item>();
        bool timeDep = false;
        foreach (var e in scene.Entities)
        {
            if (e.GetComponent<ElectromagneticFieldComponent>(ElectromagneticFieldComponent.Name) is not { } c) continue;
            var w = SceneGraph.WorldTransform(scene, e);
            var up = w.Rotation.Rotate(new Vec3d(0, 1, 0));
            try
            {
                switch (c.Kind)
                {
                    case "uniform": items.Add(new Uniform(c.E, c.B)); break;
                    case "pointCharge": items.Add(new PointCharge(w.Position, c.Charge / (4 * Math.PI * k.Epsilon0))); break;
                    case "plates":
                        if (!(c.Separation > 0)) throw new ArgumentException("平行板の間隔は正にしてください");
                        items.Add(new Plates(w.Position, w.Rotation, 0.5 * c.Separation, c.PlateHalfWidth, up * (-c.Voltage / c.Separation)));
                        break;
                    case "dipole": items.Add(new Dipole(w.Position, up * c.Moment, k.Mu0)); break;
                    case "coil":
                        if (!(c.Radius > 0)) throw new ArgumentException("コイルの半径は正にしてください");
                        items.Add(new Loop(w.Position, w.Rotation, 0, c.Radius, c.Current, k.Mu0));
                        break;
                    case "mirror":
                        if (!(c.Radius > 0) || !(c.Length > 0)) throw new ArgumentException("コイルの半径と間隔は正にしてください");
                        items.Add(new Loop(w.Position, w.Rotation, -0.5 * c.Length, c.Radius, c.Current, k.Mu0));
                        items.Add(new Loop(w.Position, w.Rotation, 0.5 * c.Length, c.Radius, c.Current, k.Mu0));
                        break;
                    case "expression":
                    {
                        var f = new[] { c.Ex, c.Ey, c.Ez, c.Bx, c.By, c.Bz }.Select((s, i) =>
                        {
                            try { return Expression.Parse(s); }
                            catch (ArgumentException ex) { throw new ArgumentException($"{"EEEBBB"[i]}{"xyzxyz"[i]}: {ex.Message}"); }
                        }).ToArray();
                        timeDep |= f.Any(x => x.UsesTime);
                        items.Add(new Formula(f));
                        break;
                    }
                    default: throw new ArgumentException($"未知の場の種類 {c.Kind}");
                }
            }
            catch (ArgumentException ex) { throw new ArgumentException($"エンティティ {e.Id}: {ex.Message}"); }
        }
        return new ExternalFields { _items = [.. items], TimeDependent = timeDep };
    }

    public void Evaluate(Vec3d x, double t, out Vec3d e, out Vec3d b)
    {
        e = Vec3d.Zero; b = Vec3d.Zero;
        foreach (var it in _items) it.Add(x, t, ref e, ref b);
    }

    /// <summary>
    /// 円電流の磁場 (Simpson ほか 2001 の式)。p は円の中心からの位置 (y が軸)。(B_ρ, B_y, ρ) を返す。電線の上では 0。
    /// </summary>
    public static (double BRho, double BAxis, double Rho) LoopField(Vec3d p, double a, double current, double mu0)
    {
        double rho = Math.Sqrt(p.X * p.X + p.Z * p.Z), z = p.Y;
        double r2 = rho * rho + z * z;
        double alpha2 = a * a + r2 - 2 * a * rho, beta2 = a * a + r2 + 2 * a * rho;
        if (alpha2 <= 1e-24 * a * a) return (0, 0, rho);
        double beta = Math.Sqrt(beta2), m = 1 - alpha2 / beta2;
        var (kk, ee) = Elliptic(m);
        double c = mu0 * current / Math.PI;
        double bAxis = c / (2 * alpha2 * beta) * ((a * a - r2) * ee + alpha2 * kk);
        double bRho = rho > 1e-12 * a ? c * z / (2 * alpha2 * beta * rho) * ((a * a + r2) * ee - alpha2 * kk) : 0;
        return (bRho, bAxis, rho);
    }

    /// <summary>第 1 種・第 2 種の完全楕円積分 K(m), E(m) (m = k²)。算術幾何平均。</summary>
    public static (double K, double E) Elliptic(double m)
    {
        double a = 1, b = Math.Sqrt(1 - m), c = Math.Sqrt(m), sum = 0.5 * m, pow = 0.5;
        for (int i = 0; i < 40 && Math.Abs(c) > 1e-17; i++)
        {
            double an = 0.5 * (a + b);
            c = 0.5 * (a - b);
            b = Math.Sqrt(a * b);
            a = an;
            pow *= 2;
            sum += pow * c * c;
        }
        double k = Math.PI / (2 * a);
        return (k, k * (1 - sum));
    }
}
