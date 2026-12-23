namespace UniPhys.Physics.Fields;

/// <summary>近くの点を探すための、点を半分ずつに分けた木。点の間隔が場所によって何桁も違っても、速さが変わらない。</summary>
internal sealed class NearTree
{
    private const int leaf = 10;
    private struct Node
    {
        public double X0, Y0, Z0, X1, Y1, Z1;
        /// <summary>中の点の届く距離の最大。</summary>
        public double Reach;
        public int First, Count;
    }

    private Node[] nodes = [];
    private int depth;
    private double[] x = [], y = [], z = [];
    /// <summary>木の順に並べた、点の番号。</summary>
    public int[] Order { get; private set; } = [];

    public void Build(double[] x, double[] y, double[] z, int count)
    {
        (this.x, this.y, this.z) = (x, y, z);
        if (Order.Length != count)
            Order = [.. Enumerable.Range(0, count)];
        depth = 0;
        while (count >> depth > leaf)
            depth++;
        if (nodes.Length != 2 << depth)
            nodes = new Node[2 << depth];
        Split(1, 0, count, 0);

        void Split(int at, int first, int size, int level)
        {
            ref var node = ref nodes[at];
            (node.First, node.Count) = (first, size);
            (node.X0, node.Y0, node.Z0) = (double.MaxValue, double.MaxValue, double.MaxValue);
            (node.X1, node.Y1, node.Z1) = (double.MinValue, double.MinValue, double.MinValue);
            foreach (var i in Order.AsSpan(first, size))
            {
                (node.X0, node.X1) = (Math.Min(node.X0, x[i]), Math.Max(node.X1, x[i]));
                (node.Y0, node.Y1) = (Math.Min(node.Y0, y[i]), Math.Max(node.Y1, y[i]));
                (node.Z0, node.Z1) = (Math.Min(node.Z0, z[i]), Math.Max(node.Z1, z[i]));
            }
            if (level == depth)
                return;
            var (wide, tall, deep) = (node.X1 - node.X0, node.Y1 - node.Y0, node.Z1 - node.Z0);
            Halve(wide >= tall && wide >= deep ? x : tall >= deep ? y : z, Order.AsSpan(first, size));
            var half = size / 2;
            if (level < 3)
                Parallel.Invoke(() => Split(2 * at, first, half, level + 1), () => Split(2 * at + 1, first + half, size - half, level + 1));
            else
            {
                Split(2 * at, first, half, level + 1);
                Split(2 * at + 1, first + half, size - half, level + 1);
            }
        }
    }

    /// <summary>値の小さい半分を、前に集める。</summary>
    private static void Halve(double[] key, Span<int> items)
    {
        var (low, high, middle) = (0, items.Length - 1, items.Length / 2);
        while (low < high)
        {
            var pivot = key[items[(low + high) / 2]];
            var (i, j) = (low, high);
            while (i <= j)
            {
                while (key[items[i]] < pivot)
                    i++;
                while (key[items[j]] > pivot)
                    j--;
                if (i <= j)
                {
                    (items[i], items[j]) = (items[j], items[i]);
                    i++;
                    j--;
                }
            }
            if (middle <= j)
                high = j;
            else if (middle >= i)
                low = i;
            else
                break;
        }
    }

    /// <summary>点ごとの届く距離を、木に書き込む。</summary>
    public void Reach(double[] reach)
    {
        for (var at = nodes.Length - 1; at > 0; at--)
        {
            ref var node = ref nodes[at];
            if (at >= nodes.Length / 2)
            {
                node.Reach = 0;
                foreach (var i in Order.AsSpan(node.First, node.Count))
                    node.Reach = Math.Max(node.Reach, reach[i]);
            }
            else
                node.Reach = Math.Max(nodes[2 * at].Reach, nodes[2 * at + 1].Reach);
        }
    }

    /// <summary>最も細かく分けた、近い点どうしの組の数。</summary>
    public int Leaves => 1 << depth;

    /// <summary>組の中の点の番号。</summary>
    public ReadOnlySpan<int> Leaf(int at) => Order.AsSpan(nodes[Leaves + at].First, nodes[Leaves + at].Count);

    /// <summary>組の中のどれかの点から radius の中にありうる点を集める。reaches があれば、相手の点の届く距離に入る点も集める。組のほかの点だけに近い、余分な点も含む。</summary>
    public int Find(int group, double radius, double[]? reaches, ref int[] found)
    {
        var box = nodes[Leaves + group];
        Span<int> stack = stackalloc int[64];
        var (top, count) = (1, 0);
        stack[0] = 1;
        while (top > 0)
        {
            var at = stack[--top];
            ref var node = ref nodes[at];
            var dx = Math.Max(Math.Max(node.X0 - box.X1, box.X0 - node.X1), 0);
            var dy = Math.Max(Math.Max(node.Y0 - box.Y1, box.Y0 - node.Y1), 0);
            var dz = Math.Max(Math.Max(node.Z0 - box.Z1, box.Z0 - node.Z1), 0);
            var reach = reaches is not null ? Math.Max(radius, node.Reach) : radius;
            if (dx * dx + dy * dy + dz * dz > reach * reach)
                continue;
            if (at < Leaves)
            {
                stack[top++] = 2 * at;
                stack[top++] = 2 * at + 1;
                continue;
            }
            if (count + node.Count >= found.Length)
                Array.Resize(ref found, 2 * found.Length + node.Count);
            foreach (var i in Order.AsSpan(node.First, node.Count))
            {
                var (ex, ey, ez) = (Math.Max(Math.Max(x[i] - box.X1, box.X0 - x[i]), 0), Math.Max(Math.Max(y[i] - box.Y1, box.Y0 - y[i]), 0), Math.Max(Math.Max(z[i] - box.Z1, box.Z0 - z[i]), 0));
                var far = reaches is not null ? Math.Max(radius, reaches[i]) : radius;
                found[count] = i;
                count += ex * ex + ey * ey + ez * ez < far * far ? 1 : 0;
            }
        }
        return count;
    }
}
