namespace Env3D.UI.Services;

/// <summary>描画解像度の計算 (設計 02 §5, FR-07)。</summary>
public static class ResolutionMath
{
    public static readonly string[] Modes = ["auto", "0.25", "0.5", "0.75", "1"];
    public const int MaxPixels = 1920 * 1080;
    public const double MinLongSide = 320;

    private static int Round8(double x) => (int)Math.Max(8, Math.Round(x / 8) * 8);

    public static (int Width, int Height) Render(double cssWidth, double cssHeight, double dpr, double scale)
    {
        var w = Math.Max(1, cssWidth * dpr) * scale;
        var h = Math.Max(1, cssHeight * dpr) * scale;
        var pixels = w * h;
        if (pixels > MaxPixels) { var k = Math.Sqrt(MaxPixels / pixels); w *= k; h *= k; }
        var lng = Math.Max(w, h);
        if (lng < MinLongSide) { var k = MinLongSide / lng; w *= k; h *= k; }
        int W = Round8(w), H = Round8(h);
        while ((long)W * H > MaxPixels) { if (W >= H) W -= 8; else H -= 8; }
        return (W, H);
    }

    public static (int Width, int Height) ExportSize(int longSide, double aspect)
    {
        var a = aspect > 0 && double.IsFinite(aspect) ? aspect : 16.0 / 9;
        static int Even(double v) => (int)Math.Max(16, Math.Round(v / 2) * 2);
        return a >= 1 ? (Even(longSide), Even(longSide / a)) : (Even(longSide * a), Even(longSide));
    }

    public static readonly int[] ExportLongSides = [1920, 2560, 3840, 5120, 7680];
}
