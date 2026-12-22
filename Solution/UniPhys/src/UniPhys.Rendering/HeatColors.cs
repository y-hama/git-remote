using ILGPU.Algorithms;

namespace UniPhys.Rendering;

/// <summary>温度を表す色。低い方から、紫、赤、橙、黄の順に、明るくなり続ける（matplotlib の inferno を多項式で近似し、背景の黒と紛れる始めの2割を除いたもの）。</summary>
/// <remarks>明るさだけでも高い低いが分かるので、色の見分けにくい人にも、白黒の印刷でも読める。</remarks>
public static class HeatColors
{
    /// <param name="v">色分けの範囲の下の端を 0、上の端を 1 とした値。</param>
    /// <returns>画素の値（sRGB、0〜1）。</returns>
    public static Float3 Of(float v)
    {
        v = 0.2f + 0.8f * XMath.Clamp(v, 0f, 1f);
        var c = new Float3(25.13112622f, -12.24266895f, -23.07032500f);
        c = c * v + new Float3(-71.31942824f, 32.62606426f, 73.20951986f);
        c = c * v + new Float3(77.16293570f, -33.40235894f, -81.80730926f);
        c = c * v + new Float3(-41.70399613f, 17.43639888f, 44.35414520f);
        c = c * v + new Float3(11.60249308f, -3.97285397f, -15.94239411f);
        c = c * v + new Float3(0.10651342f, 0.56395644f, 3.93271239f);
        c = c * v + new Float3(0.00021894f, 0.00165100f, -0.01948090f);
        return new(XMath.Clamp(c.X, 0f, 1f), XMath.Clamp(c.Y, 0f, 1f), XMath.Clamp(c.Z, 0f, 1f));
    }
}
