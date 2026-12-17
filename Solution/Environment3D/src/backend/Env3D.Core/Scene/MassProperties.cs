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
}
