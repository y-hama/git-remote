using System.Numerics;
using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;

namespace MulDimen.Rendering;

/// <summary>1画素 4 バイト（R、G、B、A の順）の画像。</summary>
public sealed record Image(int Width, int Height, byte[] Rgba);

/// <summary>両端の丸い、太さのある線。両端が同じ点なら、球になる。</summary>
/// <param name="ColorA">端 A の色。R、G、B（0〜1）。途中の色は、2つの端の間を滑らかにつなぐ。</param>
public readonly record struct Wire(Vector3 A, Vector3 B, float Radius, Vector3 ColorA, Vector3 ColorB)
{
    public Wire(Vector3 a, Vector3 b, float radius, Vector3 color) : this(a, b, radius, color, color) { }

    public static Wire Ball(Vector3 center, float radius, Vector3 color) => new(center, center, radius, color, color);
}

/// <summary>
/// 線を、太さのある3次元の棒として光線で描く。奥行きの前後は、画素ごとに一番手前の棒を選ぶので正しくなる。
/// 画像を小さな区画に分け、区画ごとに、そこに写りうる棒だけを調べる。
/// </summary>
public sealed class WireRenderer : IDisposable
{
    private const int Tile = 8;
    /// <summary>視点にこれより近い棒は、写る範囲を見積もらず、全部の区画で調べる。</summary>
    private const float Near = 0.05f;
    private const float Miss = -1e9f;

    public struct Segment
    {
        public Float3 A, B, ColorA, ColorB;
        public float Radius;
    }

    /// <summary>画像の中の、端 A の位置、B への向き、長さの2乗の逆数、線から写りうる所までの距離（画素）。</summary>
    public struct Trace
    {
        public float X, Y, Dx, Dy, Inverse, Reach;
    }

    public struct View
    {
        public Float3 Position, Forward, Right, Up, Background;
        /// <summary>画素1つ分の、光線の向きのずれ（遠近あり）と、光線の始点のずれ（遠近なし）。</summary>
        public float Bend, Shift;
        public float FadeStart, FadeEnd, Fade;
        public int Width, Height, Columns;
    }

    /// <summary>画素の中の4か所それぞれの、一番手前の棒。</summary>
    private struct Hits
    {
        public float T0, T1, T2, T3;
        public int I0, I1, I2, I3;
    }

    private readonly Accelerator accelerator;
    private readonly Action<Index1D, View, ArrayView<Segment>, ArrayView<Trace>, ArrayView<int>, ArrayView<int>, ArrayView<uint>> kernel;
    private MemoryBuffer1D<Segment, Stride1D.Dense>? segments;
    private MemoryBuffer1D<Trace, Stride1D.Dense>? traces;
    private MemoryBuffer1D<int, Stride1D.Dense>? starts, items;
    private MemoryBuffer1D<uint, Stride1D.Dense>? pixels;

    public WireRenderer(ComputeDevice device) : this(device.Accelerator) { }

    internal WireRenderer(Accelerator accelerator)
    {
        this.accelerator = accelerator;
        kernel = accelerator.LoadAutoGroupedStreamKernel<Index1D, View, ArrayView<Segment>, ArrayView<Trace>, ArrayView<int>, ArrayView<int>, ArrayView<uint>>(Shade);
    }

    public Image Render(IReadOnlyList<Wire> wires, Camera camera, int width, int height)
    {
        var (data, trace, start, item, columns) = Bin(wires, camera, width, height);
        Upload(ref segments, data);
        Upload(ref traces, trace);
        Upload(ref starts, start);
        Upload(ref items, item);
        Reserve(ref pixels, width * height);
        // 図形を囲む半径 1 の球の、手前から奥にかけて、少しずつ背景に近づける。遠近なしの時は、模様の対称を崩さないよう、行わない。
        var middle = Vector3.Dot(-camera.Position, camera.Forward);
        var focal = Camera.Focal(width, height);
        var view = new View
        {
            Position = camera.Position, Forward = camera.Forward, Right = camera.Right, Up = camera.Up,
            Background = new Float3(0.075f, 0.08f, 0.09f),
            Bend = camera.Parallel ? 0 : 1 / focal, Shift = camera.Parallel ? camera.Distance / focal : 0,
            FadeStart = middle - 1, FadeEnd = middle + 1, Fade = camera.Parallel ? 0 : 0.8f,
            Width = width, Height = height, Columns = columns,
        };
        kernel(width * height, view, segments!.View, traces!.View, starts!.View, items!.View, pixels!.View);
        accelerator.Synchronize();
        var rgba = new byte[width * height * 4];
        pixels.View.SubView(0, width * height).AsContiguous().CopyToCPU(System.Runtime.InteropServices.MemoryMarshal.Cast<byte, uint>(rgba.AsSpan()));
        return new(width, height, rgba);
    }

    /// <summary>区画ごとの、写りうる棒の番号。写る範囲は大きめに見積もる。</summary>
    private static (Segment[] Data, Trace[] Traces, int[] Starts, int[] Items, int Columns) Bin(IReadOnlyList<Wire> wires, Camera camera, int width, int height)
    {
        int columns = (width + Tile - 1) / Tile, rows = (height + Tile - 1) / Tile;
        var data = new Segment[wires.Count];
        var traces = new Trace[wires.Count];
        // 区画と棒の組を、棒の順に集めてから、区画ごとに並べ直す。
        var pairs = new List<(int Tile, int Wire)>(wires.Count * 32);
        var focal = Camera.Focal(width, height);
        // 画像の端ほど、球は中心から外へ伸びて写る。
        var stretch = camera.Parallel ? 1 : MathF.Sqrt(1 + (width * (float)width + height * (float)height) / (4 * focal * focal));
        for (var s = 0; s < wires.Count; s++)
        {
            var w = wires[s];
            var a = camera.Project(w.A, width, height);
            var b = camera.Project(w.B, width, height);
            float dx = b.X - a.X, dy = b.Y - a.Y;
            data[s] = new() { A = w.A, B = w.B, Radius = w.Radius, ColorA = w.ColorA, ColorB = w.ColorB };
            traces[s] = new()
            {
                X = a.X, Y = a.Y, Dx = dx, Dy = dy, Inverse = 1 / Math.Max(dx * dx + dy * dy, 1e-12f),
            };
            var near = Math.Min(a.Depth, b.Depth) - w.Radius * stretch;
            if (!camera.Parallel && Math.Max(a.Depth, b.Depth) + w.Radius < 0)
                continue;
            if (!camera.Parallel && near < Near)
            {
                traces[s] = new() { Reach = 1e9f };
                for (var t = 0; t < columns * rows; t++)
                    pairs.Add((t, s));
                continue;
            }
            traces[s].Reach = camera.Parallel ? focal * w.Radius / camera.Distance : focal * w.Radius * stretch * stretch / near;
            // 区画の中心が、線からこの距離までにあれば、区画のどこかに写りうる。
            var margin = traces[s].Reach + 1 + Tile * 0.7072f;
            float low = Math.Min(a.Y, b.Y) - margin, high = Math.Max(a.Y, b.Y) + margin;
            for (var y = First(low); y < rows && (y + 0.5f) * Tile <= high; y++)
            {
                // この行に近づく部分だけの、左右の範囲を調べる。
                var center = (y + 0.5f) * Tile;
                float from = 0, to = 1;
                if (Math.Abs(dy) > 1e-3f)
                {
                    float p = (center - margin - a.Y) / dy, q = (center + margin - a.Y) / dy;
                    from = Math.Clamp(Math.Min(p, q), 0, 1);
                    to = Math.Clamp(Math.Max(p, q), 0, 1);
                }
                float left = a.X + Math.Min(dx * from, dx * to) - margin, right = a.X + Math.Max(dx * from, dx * to) + margin;
                for (var x = First(left); x < columns && (x + 0.5f) * Tile <= right; x++)
                    if (Away(traces[s], (x + 0.5f) * Tile, center) <= margin * margin)
                        pairs.Add((y * columns + x, s));
            }
        }
        var starts = new int[columns * rows + 1];
        foreach (var (tile, _) in pairs)
            starts[tile + 1]++;
        for (var i = 0; i < columns * rows; i++)
            starts[i + 1] += starts[i];
        var next = starts[..^1];
        var items = new int[pairs.Count];
        foreach (var (tile, wire) in pairs)
            items[next[tile]++] = wire;
        return (data, traces, starts, items, columns);

        // 中心が at 以上の、最初の区画。
        static int First(float at) => (int)Math.Clamp(MathF.Ceiling(at / Tile - 0.5f), 0, 1e6f);
    }

    /// <summary>画像の中の点から、線までの距離の2乗。</summary>
    private static float Away(Trace s, float x, float y)
    {
        x -= s.X;
        y -= s.Y;
        var t = XMath.Clamp((x * s.Dx + y * s.Dy) * s.Inverse, 0f, 1f);
        x -= s.Dx * t;
        y -= s.Dy * t;
        return x * x + y * y;
    }

    /// <summary>1画素の色。縁を滑らかにするため、画素の中の4か所を平均する。</summary>
    private static void Shade(Index1D index, View view, ArrayView<Segment> segments, ArrayView<Trace> traces, ArrayView<int> starts, ArrayView<int> items, ArrayView<uint> pixels)
    {
        int x = index % view.Width, y = index / view.Width;
        var tile = y / Tile * view.Columns + x / Tile;
        var hits = new Hits { T0 = float.MaxValue, T1 = float.MaxValue, T2 = float.MaxValue, T3 = float.MaxValue, I0 = -1, I1 = -1, I2 = -1, I3 = -1 };
        for (int i = starts[tile], end = starts[tile + 1]; i < end; i++)
        {
            var id = items[i];
            // 画像の中で離れている棒は、交点を求めるまでもない。
            var trace = traces[id];
            var reach = trace.Reach + 1;
            if (Away(trace, x + 0.5f, y + 0.5f) > reach * reach)
                continue;
            var segment = segments[id];
            var t = Hit(view, x, y, 0, segment);
            if (t < hits.T0) { hits.T0 = t; hits.I0 = id; }
            t = Hit(view, x, y, 1, segment);
            if (t < hits.T1) { hits.T1 = t; hits.I1 = id; }
            t = Hit(view, x, y, 2, segment);
            if (t < hits.T2) { hits.T2 = t; hits.I2 = id; }
            t = Hit(view, x, y, 3, segment);
            if (t < hits.T3) { hits.T3 = t; hits.I3 = id; }
        }
        var sum = Light(view, x, y, 0, hits.T0, hits.I0, segments) + Light(view, x, y, 1, hits.T1, hits.I1, segments)
            + Light(view, x, y, 2, hits.T2, hits.I2, segments) + Light(view, x, y, 3, hits.T3, hits.I3, segments);
        // 明るさは光の量で足し、最後に画面の明るさ（ほぼ平方根）へ直す。
        uint r = Level(sum.X), g = Level(sum.Y), b = Level(sum.Z);
        pixels[index] = r | g << 8 | b << 16 | 0xFF000000u;
    }

    /// <summary>画素の中の、i 番目の場所を通る光線。4か所は、縦にも横にも重ならないようにずらす。</summary>
    private static void Ray(View view, int x, int y, int i, out Float3 origin, out Float3 direction)
    {
        var ox = i == 0 ? 0.375f : i == 1 ? 0.875f : i == 2 ? 0.125f : 0.625f;
        var side = view.Right * (x + ox - view.Width * 0.5f) - view.Up * (y + 0.125f + 0.25f * i - view.Height * 0.5f);
        origin = view.Position + side * view.Shift;
        direction = view.Forward + side * view.Bend;
        direction *= 1 / XMath.Sqrt(Float3.Dot(direction, direction));
    }

    /// <summary>当たった所までの距離。当たらなければ、とても大きい値。</summary>
    private static float Hit(View view, int x, int y, int i, Segment segment)
    {
        Ray(view, x, y, i, out var origin, out var direction);
        var t = Intersect(origin, direction, segment);
        // 遠近なしの時は、視点の後ろも写す。
        return view.Shift > 0 && t > -1e8f || t > 0 ? t : float.MaxValue;
    }

    private static Float3 Light(View view, int x, int y, int i, float t, int hit, ArrayView<Segment> segments)
    {
        // 色は画面の明るさで指定されているので、光の量（ほぼ2乗）に直す。
        var background = view.Background * view.Background;
        if (hit < 0)
            return background;
        Ray(view, x, y, i, out var origin, out var direction);
        var segment = segments[hit];
        var point = origin + direction * t;
        var axis = segment.B - segment.A;
        var along = XMath.Clamp(Float3.Dot(point - segment.A, axis) / XMath.Max(Float3.Dot(axis, axis), 1e-12f), 0f, 1f);
        var normal = (point - segment.A - axis * along) * (1 / segment.Radius);
        // 視点の側から照らす。丸みが分かるよう、縁へ向かって暗くする。
        var light = 0.25f + 0.75f * XMath.Max(-Float3.Dot(normal, direction), 0f);
        var depth = Float3.Dot(point - view.Position, view.Forward);
        var fade = view.Fade * XMath.Clamp((depth - view.FadeStart) / (view.FadeEnd - view.FadeStart), 0f, 1f);
        var color = segment.ColorA + (segment.ColorB - segment.ColorA) * along;
        return color * color * (light * (1 - fade)) + background * fade;
    }

    private static uint Level(float sum) => (uint)(XMath.Sqrt(XMath.Clamp(sum * 0.25f, 0f, 1f)) * 255 + 0.5f);

    /// <summary>
    /// 光線と、両端の丸い棒の、手前の交点までの距離。当たらなければ Miss。向きの長さは 1 とする。
    /// 胴の円柱を先に調べ、交点が両端の外なら、近い方の端の球を調べる。
    /// </summary>
    private static float Intersect(Float3 origin, Float3 direction, Segment s)
    {
        var axis = s.B - s.A;
        var toOrigin = origin - s.A;
        // 桁落ちを防ぐため、棒に最も近い所まで、始点を先に進める。
        var ahead = -Float3.Dot(toOrigin + axis * -0.5f, direction);
        toOrigin += direction * ahead;
        float aa = Float3.Dot(axis, axis), ad = Float3.Dot(axis, direction), ao = Float3.Dot(axis, toOrigin);
        float dO = Float3.Dot(direction, toOrigin), oo = Float3.Dot(toOrigin, toOrigin);
        var square = s.Radius * s.Radius;
        var a = aa - ad * ad;
        var b = aa * dO - ao * ad;
        var c = aa * oo - ao * ao - square * aa;
        var h = b * b - a * c;
        if (a > 1e-7f * aa)
        {
            if (h < 0)
                return Miss;
            var t = (-b - XMath.Sqrt(h)) / a;
            var along = ao + t * ad;
            if (along > 0 && along < aa)
                return t + ahead;
            var end = along <= 0 ? toOrigin : toOrigin - axis;
            return Ball(end, direction, square, ahead);
        }
        // 棒を真正面から見る時、または長さが無い時は、手前の端の球だけが見える。
        return Ball(ad > 0 ? toOrigin : toOrigin - axis, direction, square, ahead);
    }

    private static float Ball(Float3 from, Float3 direction, float square, float ahead)
    {
        var b = Float3.Dot(direction, from);
        var h = b * b - (Float3.Dot(from, from) - square);
        return h < 0 ? Miss : ahead - b - XMath.Sqrt(h);
    }

    private void Upload<T>(ref MemoryBuffer1D<T, Stride1D.Dense>? buffer, T[] data) where T : unmanaged
    {
        Reserve(ref buffer, Math.Max(1, data.Length));
        if (data.Length > 0)
            buffer!.View.SubView(0, data.Length).AsContiguous().CopyFromCPU(data);
    }

    private void Reserve<T>(ref MemoryBuffer1D<T, Stride1D.Dense>? buffer, int length) where T : unmanaged
    {
        if (buffer?.Length >= length)
            return;
        buffer?.Dispose();
        buffer = accelerator.Allocate1D<T>(length);
    }

    public void Dispose()
    {
        segments?.Dispose();
        traces?.Dispose();
        starts?.Dispose();
        items?.Dispose();
        pixels?.Dispose();
    }
}
