using System.Collections.Concurrent;
using UniPhys.Core;

namespace UniPhys.Rendering;

/// <summary>表示の設定から、周りの光の表と強さを作る。</summary>
public static class Skies
{
    /// <summary>地面や床の反射率。空の表の地平線より下は、この地面が返す光。</summary>
    private const double GroundAlbedo = 0.2;

    /// <summary>全方位の明るさの画像（.hdr）を探すフォルダ。先に加えた方を優先する。</summary>
    public static ConcurrentQueue<string> Folders { get; } = new();

    private static readonly ConcurrentDictionary<(Surroundings, double, double, double, string), EnvironmentMap?> maps = new();

    /// <summary>選べる画像の名前。</summary>
    public static IReadOnlyList<string> Images() =>
        [.. Folders.Where(Directory.Exists).SelectMany(f => Directory.EnumerateFiles(f, "*.hdr")).Select(Path.GetFileNameWithoutExtension).OfType<string>().Where(ViewSettings.CanName).Distinct().Order()];

    /// <summary>周りの光の表と、上を向いた面の照度 [lx]。周りの光が無ければ null。</summary>
    public static (EnvironmentMap Map, double Lux)? Of(ViewSettings view)
    {
        var lux = view.Surroundings switch
        {
            Surroundings.None => 0,
            Surroundings.Clear => Daylight.SkyLux(view.SunElevation, view.Turbidity) * view.ClearScale,
            _ => view.SurroundingsLux,
        };
        if (!(lux > 0))
            return null;
        var key = view.Surroundings switch
        {
            Surroundings.Clear => (view.Surroundings, view.SunElevation, view.SunAzimuth, view.Turbidity, ""),
            Surroundings.Image => (view.Surroundings, view.AutoExposure ? 1d : 0d, 0d, 0d, view.SurroundingsImage),
            _ => (view.Surroundings, 0d, 0d, 0d, ""),
        };
        // 太陽を動かすと表が増え続けるので、たまったら捨てる。
        if (maps.Count > 16)
            maps.Clear();
        return maps.GetOrAdd(key, _ => Build(view)) is { } map ? (map, lux) : null;
    }

    private static EnvironmentMap? Build(ViewSettings view) => view.Surroundings switch
    {
        Surroundings.Room => EnvironmentMap.Create(8, 4, _ => Vector3D.One),
        Surroundings.Sky => Overcast(),
        Surroundings.Clear => Clear(view),
        Surroundings.Image => Folders.Select(f => Path.Combine(f, view.SurroundingsImage + ".hdr")).FirstOrDefault(File.Exists) is { } path ? RadianceImage.Load(path, view.AutoExposure) : null,
        _ => null,
    };

    private static EnvironmentMap Overcast()
    {
        // 上を向いた面の照度を 1 とすると、天頂は 9/7。地面は、その照度を反射率の分だけ返す。
        return EnvironmentMap.Create(64, 32, d => Vector3D.One * (d.Z > 0 ? 9.0 / 7 * (1 + 2 * d.Z) / 3 : GroundAlbedo));
    }

    private static EnvironmentMap Clear(ViewSettings view)
    {
        var sun = Daylight.Toward(view.SunElevation, view.SunAzimuth);
        const int width = 256, height = 128;
        // 空の形を、水平な面の照度が 1 になるようにそろえてから、地面（空と太陽に照らされる）を加える。
        var sky = 0.0;
        for (var y = 0; y < height / 2; y++)
        {
            var theta = Math.PI * (y + 0.5) / height;
            for (var x = 0; x < width; x++)
            {
                var phi = 2 * Math.PI * (x + 0.5) / width;
                var d = new Vector3D(Math.Sin(theta) * Math.Cos(phi), Math.Sin(theta) * Math.Sin(phi), Math.Cos(theta));
                sky += Daylight.SkyShape(d, sun, view.Turbidity) * Math.Cos(theta) * Math.Sin(theta) * (Math.PI / height) * (2 * Math.PI / width) / Math.PI;
            }
        }
        var diffuse = Daylight.SkyLux(view.SunElevation, view.Turbidity);
        var ground = GroundAlbedo * (diffuse + Daylight.SunLux(view.SunElevation, view.Turbidity) * Math.Max(0, sun.Z)) / diffuse;
        return EnvironmentMap.Create(width, height, d =>
        {
            if (d.Z <= 0)
                return Vector3D.One * ground;
            var color = SkyColor(d, sun, view.Turbidity);
            return color * (Daylight.SkyShape(d, sun, view.Turbidity) / sky);
        });
    }

    /// <summary>空の d の向きの色（明るさ 1）。色度は Preetham ら (1999) の式。</summary>
    private static Vector3D SkyColor(Vector3D d, Vector3D sun, double t)
    {
        var (zenith, apart) = (Math.Acos(Math.Clamp(sun.Z, 0, 1)), Math.Acos(Math.Clamp(Vector3D.Dot(d, sun), -1, 1)));
        double Perez(double up, double angle, double a, double b, double c, double e, double f) =>
            (1 + a * Math.Exp(b / Math.Max(up, 0.01))) * (1 + c * Math.Exp(e * angle) + f * Math.Pow(Math.Cos(angle), 2));
        double Zenith(double[] m)
        {
            var (s, s2, s3) = (zenith, zenith * zenith, zenith * zenith * zenith);
            return t * t * (m[0] * s3 + m[1] * s2 + m[2] * s + m[3]) + t * (m[4] * s3 + m[5] * s2 + m[6] * s + m[7]) + m[8] * s3 + m[9] * s2 + m[10] * s + m[11];
        }
        var x = Zenith([0.00166, -0.00375, 0.00209, 0, -0.02903, 0.06377, -0.03202, 0.00394, 0.11693, -0.21196, 0.06052, 0.25886]);
        var y = Zenith([0.00275, -0.00610, 0.00317, 0, -0.04214, 0.08970, -0.04153, 0.00516, 0.15346, -0.26756, 0.06670, 0.26688]);
        double Toward(double[] k) => Perez(d.Z, apart, k[0], k[1], k[2], k[3], k[4]) / Perez(1, zenith, k[0], k[1], k[2], k[3], k[4]);
        x *= Toward([-0.0193 * t - 0.2592, -0.0665 * t + 0.0008, -0.0004 * t + 0.2125, -0.0641 * t - 0.8989, -0.0033 * t + 0.0452]);
        y *= Toward([-0.0167 * t - 0.2608, -0.0950 * t + 0.0092, -0.0079 * t + 0.2102, -0.0441 * t - 1.6537, -0.0109 * t + 0.0529]);
        // xyY（Y = 1）から、sRGB の原色の光の量へ。
        var (bigX, bigZ) = (x / y, (1 - x - y) / y);
        var red = Math.Max(0, 3.2406 * bigX - 1.5372 - 0.4986 * bigZ);
        var green = Math.Max(0, -0.9689 * bigX + 1.8758 + 0.0415 * bigZ);
        var blue = Math.Max(0, 0.0557 * bigX - 0.2040 + 1.0570 * bigZ);
        var light = 0.2126 * red + 0.7152 * green + 0.0722 * blue;
        return new(red / light, green / light, blue / light);
    }

    /// <summary>太陽の直射の色（明るさ 1）。空気の分子と粒が、青い光ほど多く散らす（Preetham ら 1999 の透過率）。</summary>
    public static Vector3D SunColor(double elevation, double turbidity)
    {
        var mass = Daylight.AirMass(elevation);
        var beta = 0.04608 * turbidity - 0.04586;
        double Through(double micrometres) => Math.Exp(-(0.008735 * Math.Pow(micrometres, -4.08) + beta * Math.Pow(micrometres, -1.3)) * mass);
        var color = new Vector3D(Through(0.615), Through(0.55), Through(0.465));
        return color * (1 / (0.2126 * color.X + 0.7152 * color.Y + 0.0722 * color.Z));
    }
}
