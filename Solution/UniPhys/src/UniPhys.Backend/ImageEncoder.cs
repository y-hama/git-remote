using System.Runtime.InteropServices;
using SkiaSharp;
using UniPhys.Rendering;

namespace UniPhys.Backend;

public static class ImageEncoder
{
    // 色だけ半分の細かさにする既定の形式。4:4:4 は約2倍遅く、見た目の差は小さい。
    private static readonly SKJpegEncoderOptions Options = new(90, SKJpegEncoderDownsample.Downsample420, SKJpegEncoderAlphaOption.Ignore);

    public static byte[] Jpeg(Image image)
    {
        var handle = GCHandle.Alloc(image.Rgba, GCHandleType.Pinned);
        try
        {
            using var pixels = new SKPixmap(new(image.Width, image.Height, SKColorType.Rgba8888, SKAlphaType.Opaque), handle.AddrOfPinnedObject());
            using var data = pixels.Encode(Options) ?? throw new InvalidOperationException("JPEG に変換できない");
            return data.ToArray();
        }
        finally
        {
            handle.Free();
        }
    }
}
