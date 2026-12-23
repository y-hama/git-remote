using System.Collections.Immutable;

namespace UniPhys.Core;

/// <summary>物体の表面を覆う三角形のつながり方。変形しても変わらない。</summary>
/// <param name="Triangles">頂点の番号。外側から見て反時計回り。</param>
/// <param name="Corners">三角形の角ごとの、法線の番号。角ばった辺では、同じ頂点でも面ごとに分ける。平らな面として描く三角形では −1。</param>
/// <param name="Normals">法線の数。</param>
public sealed record SurfaceLayout((int A, int B, int C)[] Triangles, (int A, int B, int C)[] Corners, int Normals);

/// <summary>原子などを表す球。色が null なら、物体の色で描く。</summary>
public sealed record BallKind(int Count, double Radius, Vector3D? Color = null);

/// <summary>空間に広がる波の、ある時刻の値。格子は、中心が Pose、辺の長さが Size の直方体を埋める。</summary>
/// <param name="Values">波動関数の実部と虚部。大きさの最大を1とする。X、Y、Z の順に速く変わる。</param>
/// <param name="Fields">外から与えた力の場の強さ。大きさの最大を1とする。場が無ければ空。</param>
public sealed record WaveField(Pose Pose, Vector3D Size, int X, int Y, int Z, (float Re, float Im)[] Values, float[] Fields);

/// <summary>電場か磁場を、平らな面の上で調べた、ある時刻の値。</summary>
/// <param name="Pose">面の中心と向き。面は Pose の X と Y の向きに広がる。</param>
/// <param name="Values">色の濃さ。1 か −1 で最も濃い。X、Y の順に速く変わる。</param>
/// <param name="Full">最も濃い色にする強さ。電場は V/m、磁場は T。</param>
/// <param name="Signed">正と負を別の色にするか。強さだけを表す時は false。</param>
public sealed record FieldSlice(Pose Pose, double Width, double Height, int X, int Y, float[] Values, double Full, bool Signed)
{
    /// <summary>面を等分したマス目ごとの矢印。無ければ null。</summary>
    public FieldArrows? Arrows { get; init; }
    /// <summary>値を、面を等分したマス目の真ん中の値とみなし、0 から 1 までを、暗い紫から黄までの透けない色で表すか。</summary>
    public bool Solid { get; init; }
    /// <summary>等高線を引く値と、線の間隔。値は、マス目の角の (X + 1) × (Y + 1) 点。無ければ null。</summary>
    public (float[] Values, double Step)? Contours { get; init; }
}

/// <summary>方位磁針のように、場の向きを示す矢印の並び。</summary>
/// <param name="Items">面の横と縦の向きの成分と、濃さ。場が面に沿っていれば、向きの長さは 1。面に垂直なら 0。X、Y の順に速く変わる。</param>
public sealed record FieldArrows(int X, int Y, (float X, float Y, float Opacity)[] Items);

/// <summary>ブラックホールのまわりの気体の、ある時刻の状態。軸のまわりには一様。格子は、半径 r の対数と、軸からの角度 θ を等間隔に切る。</summary>
/// <param name="First">最も内側の格子の真ん中の ln(r ÷ 重力半径)。</param>
/// <param name="Step">隣の格子までの ln r の差。</param>
/// <param name="Cells">格子ごとの値。半径の向きの順に速く変わる。</param>
/// <param name="Frequency">見る電波の周波数 [Hz]。</param>
/// <param name="Full">最も明るい色で表す、電波の輝度温度 [K]。</param>
public sealed record GasFlow(int Radial, int Polar, double First, double Step, GasCell[] Cells, double Frequency, double Full);

/// <param name="Electrons">気体と一緒に動く人が測った、電子の数の密度 [1/m³]。</param>
/// <param name="Heat">電子の温度 kT ÷ mc²。</param>
/// <param name="Field">気体と一緒に動く人が測った、磁場の強さ [T]。</param>
/// <param name="Time">気体の時計が1進む間の、遠くの人の時刻の進み。</param>
/// <param name="Flow">その間の位置の変わり方 ÷ 光速。X は軸から離れる向き、Y は軸のまわりを回る向き、Z は軸の向き。</param>
/// <param name="Fast">光速近くまで加速された電子のエネルギーの密度 [J/m³]。</param>
public readonly record struct GasCell(double Electrons, double Heat, double Field, double Time, Vector3D Flow, double Fast = 0);

/// <summary>軸のまわりに一様な噴流の、ある時刻の状態。長さは、吹き出し口の半径を1とする。</summary>
/// <param name="Pose">吹き出し口の中心と向き。噴流は Pose の Z の向きに出る。</param>
/// <param name="Radius">吹き出し口の半径 [m]。</param>
/// <param name="Both">反対の向きにも、同じ噴流が出るか。</param>
/// <param name="Across">軸から外の向きの、格子の数。</param>
/// <param name="Along">軸に沿う向きの、格子の数。</param>
/// <param name="Spacing">格子の幅。</param>
/// <param name="Cells">格子ごとの値。軸から外の向きの順に速く変わる。</param>
public sealed record JetFlow(Pose Pose, double Radius, bool Both, int Across, int Along, double Spacing, JetCell[] Cells);

/// <summary>奥行きの向きに一様な、磁場を持つ気体の、ある時刻の状態。密度、温度、磁場は、始めの代表値を1とする。</summary>
/// <param name="Pose">正方形の中心と向き。正方形は Pose の X と Y の向きに広がる。</param>
/// <param name="Size">1辺の長さ [m]。</param>
/// <param name="Side">1辺の格子の数。</param>
/// <param name="Cells">格子ごとの値。X の順に速く変わる。</param>
/// <param name="Flux">格子の角の、磁力線に沿って変わらない値（ベクトルポテンシャル）。(Side + 1)² 点。</param>
public sealed record PlasmaSheet(Pose Pose, double Size, int Side, PlasmaCell[] Cells, float[] Flux)
{
    /// <summary>磁力線の数の目安。代表値の磁場が正方形を横切る時の数。</summary>
    private const int lines = 24;

    /// <summary>特性の設定に合わせて、色と磁力線で表す。</summary>
    public FieldSlice Picture(Trait trait)
    {
        var (shown, span) = (trait.Text("display"), Math.Log(trait.Real("span")));
        var values = Array.ConvertAll(Cells, c => (shown switch { "temperature" => c.Temperature, "pressure" => c.Density * c.Temperature, "field" => c.Field, _ => c.Density }) is var q && q > 0
            ? (float)Math.Clamp(0.5 + Math.Log(q) / (2 * span), 0, 1) : 0f);
        return new(Pose, Size, Size, Side, Side, values, 1, false) { Solid = true, Contours = trait.Text("lines") == "show" ? (Flux, 1.0 / lines) : null };
    }
}

public readonly record struct PlasmaCell(float Density, float Temperature, float Field);

/// <param name="Glow">気体と一緒に動く人が見た、長さ1あたりに出す電波の強さ。</param>
/// <param name="Out">軸から離れる向きの、速度 × ローレンツ因子 ÷ 光速。</param>
/// <param name="Ahead">軸に沿う向きの、同じ値。</param>
public readonly record struct JetCell(float Glow, float Out, float Ahead);

/// <summary>変形した物体の、ある時刻の表面。ワールド座標、SI 単位。</summary>
public sealed record Surface(SurfaceLayout Layout, Vector3D[] Vertices)
{
    /// <summary>頂点を中心とする球の集まりとして描く時の、球の種類。頂点は種類の順に並ぶ。空なら三角形の面として描く。</summary>
    public ImmutableArray<BallKind> Balls { get; init; } = [];

    /// <summary>球の中心に、自分で光る点（星）を描く。球は、クリックで選ぶ時の当たり判定に使う。</summary>
    public bool Shines { get; init; }

    /// <summary>光る点ごとの、物体の色に掛ける色。空なら、どの点も物体の色で光る。</summary>
    public Vector3D[] Tints { get; init; } = [];

    /// <summary>ブラックホールのまわりで進んだ時間 [GM/c³]。円盤の模様を回すのに使う。</summary>
    public double Age { get; init; }

    /// <summary>面ではなく、もやとして描く波。</summary>
    public WaveField? Wave { get; init; }

    /// <summary>場の強さを色で表す面。</summary>
    public FieldSlice? Slice { get; init; }

    /// <summary>ブラックホールのまわりの、電波を出す気体。</summary>
    public GasFlow? Gas { get; init; }

    /// <summary>電波を出す、光速に近い噴流。</summary>
    public JetFlow? Jet { get; init; }

    /// <summary>計算で求めた時空。これがあれば、物体の代わりに、時空ごしに見える星空を描く。</summary>
    public WarpedSpace? Warp { get; init; }

    /// <summary>磁場を持つ気体。</summary>
    public PlasmaSheet? Plasma { get; init; }

    /// <summary>法線の番号ごとの、外向きの法線。周りの三角形の面積で重みを付けた平均。</summary>
    public Vector3D[] Normals()
    {
        var sum = new Vector3D[Layout.Normals];
        for (var t = 0; t < Layout.Triangles.Length; t++)
        {
            var corner = Layout.Corners[t];
            if (corner.A < 0)
                continue;
            var (a, b, c) = Layout.Triangles[t];
            var n = Vector3D.Cross(Vertices[b] - Vertices[a], Vertices[c] - Vertices[a]);
            sum[corner.A] += n;
            sum[corner.B] += n;
            sum[corner.C] += n;
        }
        for (var i = 0; i < sum.Length; i++)
            sum[i] = sum[i].Length > 0 ? sum[i].Normalized() : Vector3D.Zero;
        return sum;
    }

    /// <summary>表面が囲む体積。</summary>
    public double Volume()
    {
        var origin = Vertices[0];
        return Layout.Triangles.Sum(t => Vector3D.Dot(Vertices[t.A] - origin, Vector3D.Cross(Vertices[t.B] - origin, Vertices[t.C] - origin))) / 6;
    }
}
