using System.Text.Json;

namespace Env3D.UI.Services;

/// <summary>形と中身から質量を求める (設計 04 §4.2。バックエンドの MassProperties と同じ式)。無限のものは Infinity、メッシュは null。</summary>
public static class Mass
{
    public sealed record ShapeDoc(string Kind = "sphere", double Radius = 0.5, double[]? HalfExtents = null, double HalfHeight = 0.5,
        string Interior = "solid", double ShellThickness = 0.01, bool AtInfinity = false)
    {
        public double[] He => HalfExtents is { Length: 3 } h ? h : [0.5, 0.5, 0.5];

        public static ShapeDoc? From(JsonElement? e)
        {
            if (e is not { ValueKind: JsonValueKind.Object } o) return null;
            string S(string k, string d) => o.TryGetProperty(k, out var v) && v.ValueKind == JsonValueKind.String ? v.GetString()! : d;
            double D(string k, double d) => o.TryGetProperty(k, out var v) && v.ValueKind == JsonValueKind.Number ? v.GetDouble() : d;
            double[]? he = o.TryGetProperty("halfExtents", out var h) && h.ValueKind == JsonValueKind.Array ? h.EnumerateArray().Select(x => x.GetDouble()).ToArray() : null;
            return new ShapeDoc(S("kind", "sphere"), D("radius", 0.5), he, D("halfHeight", 0.5), S("interior", "solid"), D("shellThickness", 0.01),
                o.TryGetProperty("atInfinity", out var a) && a.ValueKind == JsonValueKind.True);
        }
    }

    public static double? Volume(ShapeDoc s)
    {
        var r = s.Radius; var h = s.He;
        return s.Kind switch
        {
            "sphere" => 4.0 / 3 * Math.PI * r * r * r,
            "box" => 8 * h[0] * h[1] * h[2],
            "cylinder" => Math.PI * r * r * 2 * s.HalfHeight,
            "capsule" => Math.PI * r * r * 2 * s.HalfHeight + 4.0 / 3 * Math.PI * r * r * r,
            "mesh" => null,
            _ => double.PositiveInfinity,
        };
    }

    public static double? Area(ShapeDoc s)
    {
        var r = s.Radius; var h = s.He;
        return s.Kind switch
        {
            "sphere" => 4 * Math.PI * r * r,
            "box" => 8 * (h[0] * h[1] + h[1] * h[2] + h[2] * h[0]),
            "cylinder" => 2 * Math.PI * r * 2 * s.HalfHeight + 2 * Math.PI * r * r,
            "capsule" => 2 * Math.PI * r * 2 * s.HalfHeight + 4 * Math.PI * r * r,
            "mesh" => null,
            _ => double.PositiveInfinity,
        };
    }

    public static string EffectiveInterior(ShapeDoc s) => s.Kind == "plane" ? "surface" : s.Interior is "shell" or "surface" ? s.Interior : "solid";

    public static double? MassPerDensity(ShapeDoc s, double scale = 1)
    {
        if (s.AtInfinity) return double.PositiveInfinity;
        var k3 = scale * scale * scale;
        switch (EffectiveInterior(s))
        {
            case "surface": { var a = Area(s); return a is null ? null : a * scale * scale; }
            case "shell":
            {
                var v = Volume(s);
                if (v is null) return null;
                var t = s.ShellThickness;
                var inner = s with
                {
                    Radius = Math.Max(0, s.Radius - t),
                    HalfExtents = s.He.Select(x => Math.Max(0, x - t)).ToArray(),
                    HalfHeight = s.Kind == "capsule" ? s.HalfHeight : Math.Max(0, s.HalfHeight - t),
                };
                return k3 * (v.Value - (Volume(inner) ?? 0));
            }
            default: { var v = Volume(s); return v is null ? null : k3 * v; }
        }
    }

    public sealed record Info(double? Mass, double? Density, string Derived);

    /// <summary>表示用: 質量の指定があれば逆算した密度、なければ計算した質量。</summary>
    public static Info Describe(ShapeDoc? shape, double? density, double? mass, double[] scaleXyz)
    {
        var scale = Math.Cbrt(Math.Abs(scaleXyz[0] * scaleXyz[1] * scaleXyz[2]));
        if (scale == 0 || double.IsNaN(scale)) scale = 1;
        var per = shape is null ? null : MassPerDensity(shape, scale);
        if (mass is not null) return new Info(mass, per is { } p && double.IsFinite(p) && p != 0 ? mass / p : null, "density");
        var d = density ?? 1000;
        return new Info(per is null ? null : d * per, d, "mass");
    }
}
