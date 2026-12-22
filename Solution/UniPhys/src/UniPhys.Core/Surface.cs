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

/// <summary>変形した物体の、ある時刻の表面。ワールド座標、SI 単位。</summary>
public sealed record Surface(SurfaceLayout Layout, Vector3D[] Vertices)
{
    /// <summary>頂点を中心とする球の集まりとして描く時の、球の種類。頂点は種類の順に並ぶ。空なら三角形の面として描く。</summary>
    public ImmutableArray<BallKind> Balls { get; init; } = [];

    /// <summary>面ではなく、もやとして描く波。</summary>
    public WaveField? Wave { get; init; }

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
