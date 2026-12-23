namespace UniPhys.Core;

/// <summary>計算で求めた時空のうち、光の道すじを決める量。長さと時間の単位は GM/c² と GM/c³。</summary>
/// <param name="Unit">GM/c² の長さ [m]。</param>
/// <param name="Reach">格子の値を使う半径。これより外は、質量と回転だけで決まる、遠くの時空の式を使う。格子の値は、その Margin 倍の所まである。</param>
/// <param name="Mass">遠くから見た全体の質量。</param>
/// <param name="Turn">全体の角運動量。向きは z 軸。</param>
/// <param name="Frames">古い順に並んだ、時刻ごとの値。</param>
/// <param name="Passing">画面に写る光が、中心を通った時刻。</param>
public sealed record WarpedSpace(Pose Pose, double Unit, double Reach, double Mass, double Turn, WarpedGrid Grid, IReadOnlyList<WarpedFrame> Frames, double Passing)
{
    public const double Margin = 1.15;
}

/// <summary>ある時刻の値。点ごとに Parts 個が並び、点は x が最も速く変わる。</summary>
/// <remarks>並びは、時計の進み − 1、座標の流れ 3個、空間の計量の逆 − 単位行列（xx, xy, xz, yy, yz, zz）。</remarks>
/// <param name="Size">中心から Reach の所の球の、表面積から決まる半径（表面積 = 4π × 半径²）。計算に使う座標の距離とは違う。</param>
/// <param name="Growth">座標の距離が1増えるごとに、表面積から決まる半径が増える量。</param>
/// <param name="Pace">時空が球に近い所で、計算に使う時刻で測った振動数を、遠くの人の時計で測ったものに直す係数。</param>
/// <param name="Drift">同じく、光の、半径の向きの運動量に掛けて足す係数。</param>
public sealed record WarpedFrame(double Time, double Size, double Growth, double Pace, double Drift, float[] Values)
{
    public const int Parts = 10;
}

/// <summary>中央が細かい格子。点の間は、2次の B スプラインでつなぐ。</summary>
/// <param name="X">x の向きの点の数。</param>
/// <param name="FirstX">x = 0 より前にある点の数。</param>
/// <param name="FoldY">y = 0 の面で裏返しに対称とみなし、正の側だけを持つ。</param>
/// <param name="Places">x と y の向きの、0 から Reach × Margin までを等分した位置の番号。続いて z の向きの番号。番号は 0 の面から数え、最初の点は 0.5。</param>
public sealed record WarpedGrid(int X, int Y, int Z, int FirstX, int FirstY, int FirstZ, bool FoldX, bool FoldY, bool FoldZ, float[] Places)
{
    public const int Steps = 2048;
}
