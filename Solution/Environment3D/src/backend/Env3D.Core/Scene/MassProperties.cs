using Env3D.Core.Mathematics;

namespace Env3D.Core.Scene;

/// <summary>
/// 形と中身から体積・面積・質量を求める (設計 04 §4.2)。局所の大きさ (拡大を含まない) で計算し、拡大は呼ぶ側が掛ける。
/// solid: 密度 × 体積。shell: 密度 × (外の体積 − 内側へ厚さ分縮めた体積)。surface: 面密度 × 面積。無限の平面と無限遠の物体は質量無限。
/// メッシュは閉じた三角形メッシュの符号付き体積 (呼ぶ側が渡す)。
/// </summary>
public static class MassProperties
{
    public static double Volume(ShapeComponent s, double scaleX = 1, double scaleY = 1, double scaleZ = 1, double? meshVolume = null)
    {
        double k = scaleX * scaleY * scaleZ;
        return k * s.Kind switch
        {
            "sphere" => 4.0 / 3 * Math.PI * Math.Pow(s.Radius, 3),
            "box" => 8 * s.HalfExtents.X * s.HalfExtents.Y * s.HalfExtents.Z,
            "cylinder" => Math.PI * s.Radius * s.Radius * 2 * s.HalfHeight,
            "capsule" => Math.PI * s.Radius * s.Radius * 2 * s.HalfHeight + 4.0 / 3 * Math.PI * Math.Pow(s.Radius, 3),
            "mesh" => meshVolume ?? double.NaN,
            _ => double.PositiveInfinity,
        };
    }

    /// <summary>表面積 (拡大なし。均一な拡大 a なら a² 倍)。</summary>
    public static double Area(ShapeComponent s) => s.Kind switch
    {
        "sphere" => 4 * Math.PI * s.Radius * s.Radius,
        "box" => 8 * (s.HalfExtents.X * s.HalfExtents.Y + s.HalfExtents.Y * s.HalfExtents.Z + s.HalfExtents.Z * s.HalfExtents.X),
        "cylinder" => 2 * Math.PI * s.Radius * (2 * s.HalfHeight) + 2 * Math.PI * s.Radius * s.Radius,
        "capsule" => 2 * Math.PI * s.Radius * (2 * s.HalfHeight) + 4 * Math.PI * s.Radius * s.Radius,
        _ => double.PositiveInfinity,
    };

    /// <summary>厚さ t だけ内側へ縮めた形 (殻の内側)。</summary>
    public static ShapeComponent Shrink(ShapeComponent s, double t) => new()
    {
        Kind = s.Kind,
        Radius = Math.Max(0, s.Radius - t),
        HalfExtents = new(Math.Max(0, s.HalfExtents.X - t), Math.Max(0, s.HalfExtents.Y - t), Math.Max(0, s.HalfExtents.Z - t)),
        HalfHeight = s.Kind == "capsule" ? s.HalfHeight : Math.Max(0, s.HalfHeight - t),
    };

    /// <summary>密度 (surface なら面密度) から質量。Mass が指定されていればそれを返す。</summary>
    public static double Mass(ShapeComponent s, PhysicalMaterialComponent pm, double scale = 1, double? meshVolume = null)
    {
        if (pm.Mass is double m) return m;
        if (s.AtInfinity) return double.PositiveInfinity;
        double k3 = scale * scale * scale;
        return s.EffectiveInterior switch
        {
            "surface" => pm.Density * Area(s) * scale * scale,
            "shell" => pm.Density * k3 * (Volume(s, meshVolume: meshVolume) - (s.Kind == "mesh" ? 0 : Volume(Shrink(s, s.ShellThickness)))),
            _ => pm.Density * k3 * Volume(s, meshVolume: meshVolume),
        };
    }

    /// <summary>質量の指定から逆算した密度 (Mass が無ければ Density)。</summary>
    public static double Density(ShapeComponent s, PhysicalMaterialComponent pm, double scale = 1, double? meshVolume = null)
    {
        if (pm.Mass is not double m) return pm.Density;
        var unit = new PhysicalMaterialComponent { Density = 1 };
        double perDensity = Mass(s, unit, scale, meshVolume);
        return perDensity > 0 && double.IsFinite(perDensity) ? m / perDensity : 0;
    }

    /// <summary>
    /// 拡大を形状に焼き込む (物理は拡大を扱わない。設計 01 §2.1)。球の半径は 3 軸の拡大の幾何平均、円柱・カプセルの半径は X と Z の平均、高さは Y。
    /// </summary>
    public static ShapeComponent Scaled(ShapeComponent s, Vec3d scale)
    {
        double r = s.Kind == "sphere" ? Math.Cbrt(Math.Abs(scale.X * scale.Y * scale.Z)) : (Math.Abs(scale.X) + Math.Abs(scale.Z)) / 2;
        return new ShapeComponent
        {
            Kind = s.Kind, Radius = s.Radius * r, HalfHeight = s.HalfHeight * Math.Abs(scale.Y),
            HalfExtents = new(s.HalfExtents.X * Math.Abs(scale.X), s.HalfExtents.Y * Math.Abs(scale.Y), s.HalfExtents.Z * Math.Abs(scale.Z)),
            MeshPath = s.MeshPath, Interior = s.Interior, ShellThickness = s.ShellThickness, AtInfinity = s.AtInfinity,
        };
    }

    /// <summary>
    /// 密度 1 の中実な形の、重心まわりの主慣性モーメント (局所座標の X, Y, Z。円柱・カプセルの軸は Y)。拡大なし。
    /// </summary>
    public static Vec3d UnitSolidInertia(ShapeComponent s)
    {
        double r = s.Radius, r2 = r * r;
        switch (s.Kind)
        {
            case "sphere":
            {
                double m = 4.0 / 3 * Math.PI * r2 * r, i = 0.4 * m * r2;
                return new(i, i, i);
            }
            case "box":
            {
                var h = s.HalfExtents;
                double m = 8 * h.X * h.Y * h.Z;
                return new(m / 3 * (h.Y * h.Y + h.Z * h.Z), m / 3 * (h.X * h.X + h.Z * h.Z), m / 3 * (h.X * h.X + h.Y * h.Y));
            }
            case "cylinder":
            {
                double H = s.HalfHeight, m = Math.PI * r2 * 2 * H;
                double ix = m * (r2 / 4 + H * H / 3);
                return new(ix, m * r2 / 2, ix);
            }
            case "capsule":
            {
                // 円柱 + 両端の半球 (半球の重心は平面から 3r/8)
                double H = s.HalfHeight, mc = Math.PI * r2 * 2 * H, ms = 4.0 / 3 * Math.PI * r2 * r;
                double iy = mc * r2 / 2 + ms * 0.4 * r2;
                double ix = mc * (r2 / 4 + H * H / 3) + ms * (0.4 * r2 + H * H + 0.75 * H * r);
                return new(ix, iy, ix);
            }
            default:
                return new(double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity);
        }
    }

    /// <summary>
    /// 重心まわりの主慣性モーメント (局所座標、拡大は焼き込み済みの形を渡す)。中身 (solid/shell/surface) を考える。
    /// 質量が指定されていれば、その質量になるよう密度を逆算した値。メッシュは呼ぶ側 (Geometry の MeshMass) で求める。
    /// </summary>
    public static Vec3d Inertia(ShapeComponent s, PhysicalMaterialComponent pm)
    {
        if (s.AtInfinity || s.Kind is "plane" or "mesh") return new(double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity);
        double rho = Density(s, pm);
        Vec3d unit = s.EffectiveInterior switch
        {
            "shell" => UnitSolidInertia(s) - UnitSolidInertia(Shrink(s, s.ShellThickness)),
            "surface" => SurfaceUnitInertia(s),
            _ => UnitSolidInertia(s),
        };
        return unit * rho;
    }

    /// <summary>面密度 1 の面だけの物体の慣性 (薄い殻の極限)。球は解析式、ほかは厚さ ε の殻の差分。</summary>
    private static Vec3d SurfaceUnitInertia(ShapeComponent s)
    {
        if (s.Kind == "sphere")
        {
            double i = 2.0 / 3 * Area(s) * s.Radius * s.Radius;
            return new(i, i, i);
        }
        double size = Math.Max(s.Radius, Math.Max(s.HalfHeight, Math.Max(s.HalfExtents.X, Math.Max(s.HalfExtents.Y, s.HalfExtents.Z))));
        double eps = size * 1e-6;
        // 厚さ ε と 2ε の殻から外挿して O(ε²) にする
        var a = (UnitSolidInertia(s) - UnitSolidInertia(Shrink(s, eps))) * (1 / eps);
        var b = (UnitSolidInertia(s) - UnitSolidInertia(Shrink(s, 2 * eps))) * (1 / (2 * eps));
        return a * 2 - b;
    }
}
