using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Rendering;

/// <summary>
/// 置いたカメラを、光の測定器にする。カメラの画をレイトレーシングで描き、中央の明るさと、写った光の点の向きを読む。
/// 描画と同じ道すじで光を追うので、屈折、影、間接光の正しさを、法則から決まる値と比べられる。
/// </summary>
public sealed class LightMeter(Accelerator accelerator, Func<string, MeshBvh?> meshes) : IDisposable
{
    private const int Size = 401;
    private RayTracer? tracer;

    /// <param name="camera">測るカメラ（特性「カメラ」を持つ物）。</param>
    /// <param name="quantity">brightness は画面の中央の明るさ（線形の値）。spotAngle は明るい所の重心の、カメラの向きからの角度 [°]。</param>
    /// <returns>写っていなくて求められない時は null。</returns>
    public double? Measure(Scene scene, Guid camera, string quantity)
    {
        var spot = quantity == "spotAngle";
        // 光の点は形が分かるように大きく描き、明るさは中央だけでよいので小さく描く。
        var (size, samples) = spot ? (Size, 4) : (33, 16);
        var eye = Camera.Of(scene, camera);
        // 明るさは中央の画素の向きの値にするため、画角を 1/40 にする（画素の中で明るさが変わらない）。
        if (!spot)
            eye = eye with { Fov = eye.Fov / 40 };
        // 補助線は光ではないので描かない。
        var seen = scene with { View = scene.View with { ShowGrid = false, ShowAxes = false, ShowTrail = false, Denoise = false } };
        tracer ??= new RayTracer(accelerator, meshes);
        var image = tracer.Render(seen, eye, size, size);
        for (var i = 1; i < samples; i++)
            image = tracer.Refine(i, i == samples - 1, seen, eye, size, size) ?? image;

        static double Linear(byte b) => b / 255.0 is var v && v <= 0.04045 ? v / 12.92 : Math.Pow((v + 0.055) / 1.055, 2.4);
        if (!spot)
            return Enumerable.Range(0, size * size).Average(i => Linear(image.Rgba[4 * i + 1]));

        var brightest = Enumerable.Range(0, size * size).Max(i => image.Rgba[4 * i + 1]);
        if (brightest < 32)
            return null;
        double sum = 0, across = 0, down = 0;
        for (var y = 0; y < size; y++)
            for (var x = 0; x < size; x++)
                if (image.Rgba[4 * (y * size + x) + 1] is var v && v * 2 > brightest)
                    (sum, across, down) = (sum + v, across + v * (x + 0.5 - size / 2.0), down + v * (y + 0.5 - size / 2.0));
        var pixel = eye.PixelSize(size, size);
        return Math.Atan(Math.Sqrt(across * across + down * down) / sum * pixel) * 180 / Math.PI;
    }

    public void Dispose() => tracer?.Dispose();
}
