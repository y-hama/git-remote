using UniPhys.Core;

namespace UniPhys.Rendering;

/// <summary>
/// 1画素を samples×samples に分けて描き、平均した画像。大きな画像でもデバイスのメモリに収まるよう、横長の帯に分けて少しずつ描く。
/// </summary>
/// <remarks>平均は光の量で行う。明るさを表す画素の値（sRGB）のまま平均すると、輪郭が暗くなるため。</remarks>
public sealed class LargeImage
{
    /// <summary>光の量を 0〜levels で表した時の、画素の値。</summary>
    private const int levels = 1 << 16;
    private static readonly float[] linear = [.. Enumerable.Range(0, 256).Select(i => (float)(i / 255.0 <= 0.04045 ? i / 255.0 / 12.92 : Math.Pow((i / 255.0 + 0.055) / 1.055, 2.4)))];
    private static readonly byte[] srgb = [.. Enumerable.Range(0, levels + 1).Select(i => (double)i / levels).Select(v => (byte)Math.Round(255 * (v <= 0.0031308 ? v * 12.92 : 1.055 * Math.Pow(v, 1 / 2.4) - 0.055)))];

    private readonly Scene scene;
    private readonly Camera camera;
    private readonly IReadOnlyDictionary<Guid, Surface>? surfaces;
    private readonly HeatMap? heat;
    private readonly int samples, rows;
    private byte[]? band;
    private Float3[]? over;
    private int done;

    /// <param name="reuse">使い終えた画像の領域。大きさが同じなら書き込み先に使う。</param>
    /// <param name="bandRays">1つの帯で追う光線の数の上限。</param>
    public LargeImage(Scene scene, Camera camera, int width, int height, int samples = 1, IReadOnlyDictionary<Guid, Surface>? surfaces = null, byte[]? reuse = null, int bandRays = 1 << 22, HeatMap? heat = null)
    {
        (this.scene, this.camera, this.surfaces, this.samples, this.heat) = (scene, camera, surfaces, samples, heat);
        rows = Math.Max(1, bandRays / (width * samples * samples));
        Result = new(width, height, reuse?.Length == width * height * 4 ? reuse : GC.AllocateUninitializedArray<byte>(checked(width * height * 4)));
    }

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
        if (samples > 1)
            over ??= new Float3[width * rows * samples * samples];
        var image = tracer.RenderBand(scene, camera, width * samples, Result.Height * samples, done * samples, count * samples, samples, band, surfaces, heat, over);
        band = image.Rgba;
        var top = done;
        if (samples == 1)
            band.CopyTo(Result.Rgba, top * width * 4);
        else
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
                                var more = over![from / 4];
                                (r, g, b) = (r + linear[image.Rgba[from]] + more.X, g + linear[image.Rgba[from + 1]] + more.Y, b + linear[image.Rgba[from + 2]] + more.Z);
                            }
                    }
                    var scale = (float)levels / (samples * samples);
                    (Result.Rgba[to++], Result.Rgba[to++], Result.Rgba[to++], Result.Rgba[to++]) = (srgb[Math.Min(levels, (int)(r * scale + 0.5f))], srgb[Math.Min(levels, (int)(g * scale + 0.5f))], srgb[Math.Min(levels, (int)(b * scale + 0.5f))], 255);
                }
            });
        done += count;
        return done < Result.Height;
    }
}
