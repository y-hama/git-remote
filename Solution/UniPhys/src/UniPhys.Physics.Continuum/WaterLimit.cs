using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>流体を、縮まず、表面張力の無い液体とみなしてよいかの目安。</summary>
internal static class WaterLimit
{
    /// <summary>水の中の音の速さ [m/s]。</summary>
    private const double sound = 1482;
    /// <summary>20 ℃ の水の表面張力 [N/m]。</summary>
    private const double tension = 0.0728;

    /// <summary>流れの速さ ÷ 音速 がこの値で、縮まないとした誤差（比の2乗ほど）が 1% になる。</summary>
    public const double SpeedBound = 0.1;
    /// <summary>表面張力の圧力 ÷ 重さと流れによる圧力。</summary>
    public const double TensionBound = 0.01;
    /// <summary>格子の幅 ÷ 物体の半径。この値で、粘い流体から受ける抵抗が約 8% 小さくなる。</summary>
    public const double CellBound = 0.2;
    /// <summary>膨張率 × 温度の幅。ブシネスク近似の誤差は、この値と同じくらいになる。</summary>
    public const double SwellingBound = 0.05;

    public static double OfSpeed(double speed) => speed / sound;

    /// <summary>大きさ size の水や物体のまわりで、表面張力の圧力 σ/L ÷ 重さと流れによる圧力 ρ(gL + v²)。</summary>
    public static double OfTension(double size, double density, double gravity, double speed) => tension / size / (density * (gravity * size + speed * speed));
}
