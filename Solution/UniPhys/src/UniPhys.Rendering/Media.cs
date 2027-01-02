using ILGPU;

namespace UniPhys.Rendering;

/// <summary>
/// 光線が今いる透明な物。流体の表面は、隙間ができないように固体の中まで続けて作るので、流体と固体は重なる。重なる所には固体があるとみなし、
/// 固体の中で横切る流体の面では、曲げも反射もしない（優先順位を持つ入れ子の媒質）。固体どうし、流体どうしの重なりは扱わない。
/// </summary>
/// <remarks>固体と流体の番号を1つの整数にまとめて持つ。どちらにもいなければ −1。番号は 65534 まで。</remarks>
internal static class Media
{
    private static int Solid(int inside) => ((inside + 1) & 0xFFFF) - 1;
    private static int Fluid(int inside) => ((inside + 1) >> 16) - 1;
    private static int Pack(int solid, int fluid) => ((solid + 1) | ((fluid + 1) << 16)) - 1;

    /// <summary>光が進んでいる物の番号。空気の中なら −1。</summary>
    public static int Current(int inside) => Solid(inside) >= 0 ? Solid(inside) : Fluid(inside);

    /// <summary>物 id の面を横切る時の、手前と先の屈折率と、通り抜けた後にいる所。</summary>
    public static (float From, float To, int Through) Cross(int inside, int id, ArrayView<ShapeData> shapes)
    {
        var (solid, fluid) = (Solid(inside), Fluid(inside));
        var now = Current(inside);
        var from = now >= 0 ? shapes[now].Index : 1f;
        var through = shapes[id].Fluid != 0 ? Pack(solid, id == fluid ? -1 : id) : Pack(id == solid ? -1 : id, fluid);
        var next = Current(through);
        return (from, next >= 0 ? shapes[next].Index : 1f, through);
    }
}
