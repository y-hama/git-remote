using ILGPU;
using ILGPU.Algorithms;

namespace UniPhys.Rendering;

/// <summary>
/// 物体を番号の続く組にまとめた木。光線が組を囲む直方体に届かなければ、中の物体をまとめて飛ばす。
/// </summary>
/// <remarks>
/// 組は番号の続く範囲だけで作り、調べる順は番号の順のままにする。だから、同じ距離の面の選び方も、透明な物を通った光の掛け算の順も、
/// 1つずつ調べる時と同じで、画は変わらない。直方体は、<see cref="ShapeData.IsMissedBy"/> が外れとしない光線を外れとしない大きさに取る。
/// <para>
/// 節はメッシュの節の後ろに置き、最後の1つを見出しにする。見出しが無いか、物体の数が合わなければ、すべての物体を順に調べる。
/// </para>
/// </remarks>
internal static class ShapeTree
{
    /// <summary>見出しの印。メッシュの節の三角形の数には現れない値。</summary>
    private const int Header = -1;

    /// <summary>組にまとめずに順に調べる物体の数の上限と、1つの組の物体の数の上限。</summary>
    private const int Few = 16, Leaf = 4;

    public static void Append(IReadOnlyList<ShapeData> shapes, List<BvhNode> nodes)
    {
        var count = shapes.Count;
        if (count <= Few)
            return;
        var bounds = new Box[count];
        for (var i = 0; i < count; i++)
        {
            var (c, r) = (shapes[i].Center, Math.Sqrt(shapes[i].ReachSquared * 1.01));
            bounds[i] = new(c.X - r, c.Y - r, c.Z - r, c.X + r, c.Y + r, c.Z + r);
        }
        var start = nodes.Count;
        Add(0, count);
        nodes.Add(new() { Skip = start, FirstTriangle = count, TriangleCount = Header });

        void Add(int first, int end)
        {
            var whole = bounds[first];
            for (var i = first + 1; i < end; i++)
                whole = whole.With(bounds[i]);
            var at = nodes.Count;
            var leaf = end - first <= Leaf;
            nodes.Add(default);
            if (!leaf)
            {
                // 2つに分けた両側の、表面積×数の和が最も小さい所で分ける。
                var after = new double[end - first];
                var box = bounds[end - 1];
                for (var i = end - 1; i > first; i--)
                {
                    box = box.With(bounds[i]);
                    after[i - first] = box.Area * (end - i);
                }
                var (split, best) = (first + 1, double.PositiveInfinity);
                box = bounds[first];
                for (var i = first + 1; i < end; i++)
                {
                    box = box.With(bounds[i - 1]);
                    var cost = box.Area * (i - first) + after[i - first];
                    if (cost < best)
                        (split, best) = (i, cost);
                }
                Add(first, split);
                Add(split, end);
            }
            // FP32 に丸める時に内側へ縮まないよう、外へ広げる。
            nodes[at] = new()
            {
                Min = new(Down(whole.X0), Down(whole.Y0), Down(whole.Z0)),
                Max = new(-Down(-whole.X1), -Down(-whole.Y1), -Down(-whole.Z1)),
                Skip = nodes.Count,
                FirstTriangle = first,
                TriangleCount = leaf ? end - first : 0,
            };
        }

        static float Down(double value) => MathF.BitDecrement((float)value);
    }

    /// <summary>木の根の番号と、終わりの番号。木が無ければ、調べる範囲を物体の全体にする。</summary>
    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
    public static void Begin(ArrayView<BvhNode> nodes, int shapes, out int node, out int end, out int next, out int stop)
    {
        (node, end, next, stop) = (0, 0, 0, shapes);
        if (nodes.IntLength == 0)
            return;
        var header = nodes[nodes.IntLength - 1];
        if (header.TriangleCount == Header && header.FirstTriangle == shapes)
            (node, end, stop) = (header.Skip, nodes.IntLength - 1, 0);
    }

    /// <summary>光線が limit までに届きうる、次の組を next〜stop にする。残っていなければ false。</summary>
    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
    public static bool Advance(ArrayView<BvhNode> nodes, Float3 start, Float3 direction, float limit, ref int node, int end, ref int next, ref int stop)
    {
        // 葉を見つけるまでは node だけを進め、調べる範囲はループの後で決める。ループの中で決めると、OpenCL 用の変換が
        // 値を入れる前の一時変数を読むコードになる（仕様06「カーネルのループの書き方」）。
        var leaf = -1;
        while (leaf < 0 && node < end)
        {
            var box = nodes[node];
            // IsMissedBy の許容値と丸め誤差の分だけ、直方体を広げる。
            var margin = 2e-3f * (XMath.Abs(start.X) + XMath.Abs(start.Y) + XMath.Abs(start.Z)
                + Far(box.Min.X, box.Max.X, start.X) + Far(box.Min.Y, box.Max.Y, start.Y) + Far(box.Min.Z, box.Max.Z, start.Z));
            float near = 0f, far = limit + margin;
            Slab(box.Min.X, box.Max.X, start.X, direction.X, margin, ref near, ref far);
            Slab(box.Min.Y, box.Max.Y, start.Y, direction.Y, margin, ref near, ref far);
            Slab(box.Min.Z, box.Max.Z, start.Z, direction.Z, margin, ref near, ref far);
            var to = box.Skip;
            if (!(near > far))
            {
                leaf = box.TriangleCount > 0 ? node : -1;
                to = node + 1;
            }
            node = to;
        }
        if (leaf < 0)
            return false;
        var found = nodes[leaf];
        (next, stop) = (found.FirstTriangle, found.FirstTriangle + found.TriangleCount);
        return true;
    }

    private static float Far(float low, float high, float from) => XMath.Max(XMath.Abs(low - from), XMath.Abs(high - from));

    private static void Slab(float low, float high, float from, float direction, float margin, ref float near, ref float far)
    {
        // 向きの成分が 0 に近い時は、ごく小さい値にして、0 で割った結果（非数）が出ないようにする。
        var inverse = 1f / (XMath.Abs(direction) > 1e-20f ? direction : 1e-20f);
        var a = (low - margin - from) * inverse;
        var b = (high + margin - from) * inverse;
        near = XMath.Max(near, XMath.Min(a, b));
        far = XMath.Min(far, XMath.Max(a, b));
    }

    private readonly record struct Box(double X0, double Y0, double Z0, double X1, double Y1, double Z1)
    {
        public Box With(Box o) => new(Math.Min(X0, o.X0), Math.Min(Y0, o.Y0), Math.Min(Z0, o.Z0), Math.Max(X1, o.X1), Math.Max(Y1, o.Y1), Math.Max(Z1, o.Z1));

        public double Area => (X1 - X0) * (Y1 - Y0) + (Y1 - Y0) * (Z1 - Z0) + (Z1 - Z0) * (X1 - X0);
    }
}
