using System.Runtime.InteropServices;
using MulDimen.Rendering;
using SkiaSharp;

namespace MulDimen.Backend;

public static class ImageEncoder
{
    // 細い線の色がにじまないよう、色も画素ごとに残す（4:4:4）。
    private static readonly SKJpegEncoderOptions Options = new(90, SKJpegEncoderDownsample.Downsample444, SKJpegEncoderAlphaOption.Ignore);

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
