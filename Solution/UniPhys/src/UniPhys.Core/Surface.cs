using System.Collections.Immutable;

namespace UniPhys.Core;

/// <summary>物体の表面を覆う三角形のつながり方。変形しても変わらない。</summary>
/// <param name="Triangles">頂点の番号。外側から見て反時計回り。</param>
/// <param name="Corners">三角形の角ごとの、法線の番号。角ばった辺では、同じ頂点でも面ごとに分ける。平らな面として描く三角形では −1。</param>
/// <param name="Normals">法線の数。</param>
public sealed record SurfaceLayout((int A, int B, int C)[] Triangles, (int A, int B, int C)[] Corners, int Normals);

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

/// <summary>変形した物体の、ある時刻の表面。ワールド座標、SI 単位。</summary>
public sealed record Surface(SurfaceLayout Layout, Vector3D[] Vertices)
{
    /// <summary>場の強さを色で表す面。</summary>
    public FieldSlice? Slice { get; init; }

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
