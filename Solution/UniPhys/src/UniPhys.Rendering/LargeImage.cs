using UniPhys.Core;

namespace UniPhys.Rendering;

/// <summary>
/// 1画素を samples×samples に分けて描き、平均した画像。大きな画像でもデバイスのメモリに収まるよう、横長の帯に分けて少しずつ描く。
/// </summary>
/// <remarks>平均は光の量で行う。明るさを表す画素の値（sRGB）のまま平均すると、輪郭が暗くなるため。</remarks>
public sealed class LargeImage
{
    private static readonly float[] linear = [.. Enumerable.Range(0, 256).Select(i => (float)(i / 255.0 <= 0.04045 ? i / 255.0 / 12.92 : Math.Pow((i / 255.0 + 0.055) / 1.055, 2.4)))];

    private readonly Scene scene;
    private readonly Camera camera;
    private readonly IReadOnlyDictionary<Guid, Surface>? surfaces;
    private readonly HeatMap? heat;
    private readonly int samples, rows;
    private byte[]? band;
    private Float3[]? over;
    private int done;
    private readonly uint shot;

    /// <param name="reuse">使い終えた画像の領域。大きさが同じなら書き込み先に使う。</param>
    /// <param name="bandRays">1つの帯で追う光線の数の上限。</param>
    public LargeImage(Scene scene, Camera camera, int width, int height, int samples = 1, IReadOnlyDictionary<Guid, Surface>? surfaces = null, byte[]? reuse = null, int bandRays = 1 << 22, HeatMap? heat = null, uint shot = 0)
    {
        this.shot = shot;
        (this.scene, this.camera, this.surfaces, this.samples, this.heat) = (scene, camera, surfaces, samples, heat);
        // 開口があるカメラは、開口の中の多くの点を通して描いた光の量を平均する。
        passes = camera.Aperture > 0 ? LensPoints : 1;
        rows = Math.Max(1, bandRays / (width * samples * samples * passes));
        Result = new(width, height, reuse?.Length == width * height * 4 ? reuse : GC.AllocateUninitializedArray<byte>(checked(width * height * 4)));
    }

    /// <summary>露光の間の1つの時刻の、物の様子とカメラ。</summary>
    public readonly record struct Moment(Scene Scene, Camera Camera, IReadOnlyDictionary<Guid, Surface>? Surfaces, HeatMap? Heat);

    private IReadOnlyList<Moment>? moments;

    /// <summary>露光の間の複数の時刻を平均した画像。動く物がぶれて写る。開口があれば、時刻と開口の中の点を同時に変える。</summary>
    public LargeImage(IReadOnlyList<Moment> moments, int width, int height, int samples = 1, byte[]? reuse = null, uint shot = 0)
        : this(moments[^1].Scene, moments[^1].Camera, width, height, samples, moments[^1].Surfaces, reuse, heat: moments[^1].Heat, shot: shot)
    {
        if (moments.Count < 2)
            return;
        this.moments = moments;
        passes = camera.Aperture > 0 ? LensPoints : moments.Count;
        rows = Math.Max(1, (1 << 22) / (width * samples * samples * passes));
    }

    /// <summary>開口があるカメラで、1枚の画像に使う開口の中の点の数。</summary>
    private const int LensPoints = 64;
    private int passes;

    /// <summary>画面の画像と同じ式で、画素の値にする。</summary>
    private static byte Encode(float light) => (byte)(RayTracer.Srgb(light) * 255f + 0.5f);

    /// <summary>描き終えるまでは、途中の画像。</summary>
    public Image Result { get; }
    public double Progress => (double)done / Result.Height;

    /// <summary>次の帯を描く。描き終えたら false。</summary>
    public bool Next(RayTracer tracer)
    {
        var count = Math.Min(rows, Result.Height - done);
        if (count == 0)
            return false;
        var width = Result.Width;
        over ??= new Float3[width * rows * samples * samples];
        var top = done;
        var total = passes > 1 ? new Float3[width * count] : null;
        for (var pass = 0; pass < passes; pass++)
        {
        var at = moments is null ? new Moment(scene, camera, surfaces, heat) : moments[pass % moments.Count];
        var (view, shift) = at.Camera.Aperture > 0 ? at.Camera.Through(pass + 1, width * samples, Result.Height * samples) : (at.Camera, default);
        var image = tracer.RenderBand(at.Scene, view, width * samples, Result.Height * samples, done * samples, count * samples, samples, band, at.Surfaces, at.Heat, over, shift);
        band = image.Rgba;
        var last = pass == passes - 1;
        Parallel.For(0, count, y =>
        {
            var to = (top + y) * width * 4;
            for (var x = 0; x < width; x++)
            {
                float r = 0, g = 0, b = 0;
                for (var j = 0; j < samples; j++)
                {
                    var from = ((y * samples + j) * width + x) * samples * 4;
                    for (var i = 0; i < samples; i++, from += 4)
                    {
                        var more = over[from / 4];
                        (r, g, b) = (r + linear[image.Rgba[from]] + more.X, g + linear[image.Rgba[from + 1]] + more.Y, b + linear[image.Rgba[from + 2]] + more.Z);
                    }
                }
                if (total is not null)
                {
                    total[y * width + x] += new Float3(r, g, b);
                    if (!last)
                    {
                        to += 4;
                        continue;
                    }
                    (r, g, b) = (total[y * width + x].X, total[y * width + x].Y, total[y * width + x].Z);
                }
                var share = 1f / (samples * samples * passes);
                var light = new Float3(r * share, g * share, b * share);
                // 静止画と録画の雑音は、画素と画像の時刻で決める。
                var shown = Film.Tone(Sensor.Read(light, (float)camera.Electrons, (float)camera.ReadNoise, Sensor.Seed((uint)((top + y) * width + x), shot)));
                (Result.Rgba[to++], Result.Rgba[to++], Result.Rgba[to++], Result.Rgba[to++]) = (Encode(shown.X), Encode(shown.Y), Encode(shown.Z), 255);
            }
        });
        }
        done += count;
        return done < Result.Height;
    }
}
