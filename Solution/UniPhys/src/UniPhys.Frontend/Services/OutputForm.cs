using System.Globalization;
using UniPhys.Contracts;

namespace UniPhys.Frontend.Services;

/// <summary>静止画と録画の設定の入力。画面を閉じるまで覚えておく。</summary>
public sealed class OutputForm
{
    public const string Window = "window", Custom = "custom";
    public static readonly string[] Aspects = [Window, "16:9", "4:3", "3:2", "1:1", "21:9", "9:16", Custom];
    public static readonly (int Side, string Name)[] StillSides = [(1920, "FullHD"), (3840, "4K"), (7680, "8K")];
    public static readonly (int Side, string Name)[] VideoSides = [(1280, "HD"), (1920, "FullHD"), (3840, "4K")];

    public int LongSide { get; set; } = 1920;
    public string Aspect { get; set; } = "16:9";
    public double CustomWidth { get; set; } = 2;
    public double CustomHeight { get; set; } = 1;
    public int Samples { get; set; } = 2;
    public bool Jpeg { get; set; }
    public double Duration { get; set; } = 1;
    public double Speed { get; set; } = 1;
    public int Fps { get; set; } = 30;
    public bool Guides { get; set; }
    public bool Csv { get; set; } = true;
    public List<CameraKey> Keys { get; } = [];
    /// <summary>表示領域の大きさ。</summary>
    public (int Width, int Height) View { get; set; } = (16, 9);

    /// <summary>幅÷高さ。</summary>
    public double Ratio
    {
        get
        {
            var ratio = Aspect switch
            {
                Window => (double)View.Width / View.Height,
                Custom => CustomWidth / CustomHeight,
                _ => double.Parse(Aspect.Split(':')[0], CultureInfo.InvariantCulture) / double.Parse(Aspect.Split(':')[1], CultureInfo.InvariantCulture),
            };
            return double.IsFinite(ratio) ? Math.Clamp(ratio, 0.1, 10) : 1;
        }
    }

    public int Width => Ratio >= 1 ? LongSide : Even(LongSide * Ratio);
    public int Height => Ratio >= 1 ? Even(LongSide / Ratio) : LongSide;

    private static int Even(double value) => (int)Math.Round(value / 2) * 2;
}
