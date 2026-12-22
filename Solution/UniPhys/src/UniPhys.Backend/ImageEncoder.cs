using SkiaSharp;
using UniPhys.Rendering;

namespace UniPhys.Backend;

public static class ImageEncoder
{
    public static byte[] Jpeg(Image image)
    {
        using var pixels = ToSkia(image, SKAlphaType.Opaque);
        using var data = pixels.Encode(SKEncodedImageFormat.Jpeg, 90);
        return data.ToArray();
    }

    /// <summary>補助線とハンドルは大部分が透明なので、速さを優先した弱い圧縮で足りる。</summary>
    public static byte[] Png(Image image)
    {
        using var pixels = ToSkia(image, SKAlphaType.Unpremul);
        using var pixmap = pixels.PeekPixels() ?? throw new InvalidOperationException("画素を読めない");
        using var data = pixmap.Encode(new SKPngEncoderOptions(SKPngEncoderFilterFlags.NoFilters, 1)) ?? throw new InvalidOperationException("PNG に変換できない");
        return data.ToArray();
    }

    private static SKImage ToSkia(Image image, SKAlphaType alpha) =>
        SKImage.FromPixelCopy(new SKImageInfo(image.Width, image.Height, SKColorType.Rgba8888, alpha), image.Rgba);
}
