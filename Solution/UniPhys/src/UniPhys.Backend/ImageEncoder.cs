using System.Runtime.InteropServices;
using SkiaSharp;
using UniPhys.Rendering;

namespace UniPhys.Backend;

public static class ImageEncoder
{
    // 色の細かさを落とさない 4:4:4 で送る。色の付いた細い線や輪郭がにじまない（D-295: 速さのために画像の正しさを落とさない）。
    private static readonly SKJpegEncoderOptions Options = new(90, SKJpegEncoderDownsample.Downsample444, SKJpegEncoderAlphaOption.Ignore);

    /// <summary>拡張子に応じて、PNG（可逆）か JPEG（最高の品質）で保存する。</summary>
    public static void Save(Image image, string path)
    {
        var handle = GCHandle.Alloc(image.Rgba, GCHandleType.Pinned);
        try
        {
            using var pixels = new SKPixmap(new(image.Width, image.Height, SKColorType.Rgba8888, SKAlphaType.Opaque), handle.AddrOfPinnedObject());
            using var stream = new SKFileWStream(path);
            if (!stream.IsValid)
                throw new IOException(path);
            var saved = path.EndsWith(".png", StringComparison.OrdinalIgnoreCase) ? pixels.Encode(stream, SKPngEncoderOptions.Default)
                : pixels.Encode(stream, new SKJpegEncoderOptions(100, SKJpegEncoderDownsample.Downsample444, SKJpegEncoderAlphaOption.Ignore));
            if (!saved)
                throw new IOException(path);
        }
        finally
        {
            handle.Free();
        }
    }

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
