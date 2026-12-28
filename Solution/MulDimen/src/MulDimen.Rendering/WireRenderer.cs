using System.Numerics;
using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;

namespace MulDimen.Rendering;

/// <summary>1画素 4 バイト（R、G、B、A の順）の画像。</summary>
public sealed record Image(int Width, int Height, byte[] Rgba);

/// <summary>両端の丸い、太さのある線。</summary>
/// <param name="Color">R、G、B（0〜1）。</param>
public readonly record struct Wire(Vector3 A, Vector3 B, float Radius, Vector3 Color);

/// <summary>
/// 線を、太さのある3次元の棒として光線で描く。奥行きの前後は、画素ごとに一番手前の棒を選ぶので正しくなる。
/// 画像を小さな区画に分け、区画ごとに、そこに写りうる棒だけを調べる。
/// </summary>
public sealed class WireRenderer : IDisposable
{
    private const int Tile = 16;
    /// <summary>視点にこれより近い棒は、写る範囲を見積もらず、全部の区画で調べる。</summary>
    private const float Near = 0.05f;

    public struct Segment
    {
        public Float3 A, B, Color;
        public float Radius;
    }

    public struct View
    {
        public Float3 Position, Forward, Right, Up, Background;
        public float Focal, FadeStart, FadeEnd;
        public int Width, Height, Columns;
    }

    private readonly Accelerator accelerator;
    private readonly Action<Index1D, View, ArrayView<Segment>, ArrayView<int>, ArrayView<int>, ArrayView<uint>> kernel;
    private MemoryBuffer1D<Segment, Stride1D.Dense>? segments;
    private MemoryBuffer1D<int, Stride1D.Dense>? starts, items;
    private MemoryBuffer1D<uint, Stride1D.Dense>? pixels;

    public WireRenderer(ComputeDevice device) : this(device.Accelerator) { }

    internal WireRenderer(Accelerator accelerator)
    {
        this.accelerator = accelerator;
        kernel = accelerator.LoadAutoGroupedStreamKernel<Index1D, View, ArrayView<Segment>, ArrayView<int>, ArrayView<int>, ArrayView<uint>>(Shade);
    }

    public Image Render(IReadOnlyList<Wire> wires, Camera camera, int width, int height)
    {
        var data = wires.Select(w => new Segment { A = w.A, B = w.B, Radius = w.Radius, Color = w.Color }).ToArray();
        var (start, item, columns) = Bin(wires, camera, width, height);
        Upload(ref segments, data);
        Upload(ref starts, start);
        Upload(ref items, item);
        Reserve(ref pixels, width * height);
        // 図形を囲む半径 1 の球の、手前から奥にかけて、少しずつ背景に近づける。
        var middle = Vector3.Dot(-camera.Position, camera.Forward);
        var view = new View
        {
            Position = camera.Position, Forward = camera.Forward, Right = camera.Right, Up = camera.Up,
            Background = new Float3(0.075f, 0.08f, 0.09f),
            Focal = Camera.Focal(width, height), FadeStart = middle - 1, FadeEnd = middle + 1,
            Width = width, Height = height, Columns = columns,
        };
        kernel(width * height, view, segments!.View, starts!.View, items!.View, pixels!.View);
        accelerator.Synchronize();
        var rgba = new byte[width * height * 4];
        pixels.View.SubView(0, width * height).AsContiguous().CopyToCPU(System.Runtime.InteropServices.MemoryMarshal.Cast<byte, uint>(rgba.AsSpan()));
        return new(width, height, rgba);
    }

    /// <summary>区画ごとの、写りうる棒の番号。写る範囲は大きめに見積もる。</summary>
    private static (int[] Starts, int[] Items, int Columns) Bin(IReadOnlyList<Wire> wires, Camera camera, int width, int height)
    {
        int columns = (width + Tile - 1) / Tile, rows = (height + Tile - 1) / Tile;
        var lists = new List<int>[columns * rows];
        for (var i = 0; i < lists.Length; i++)
            lists[i] = [];
        var focal = Camera.Focal(width, height);
        // 画像の端ほど、球は中心から外へ伸びて写る。
        var stretch = MathF.Sqrt(1 + (width * (float)width + height * (float)height) / (4 * focal * focal));
        for (var s = 0; s < wires.Count; s++)
        {
            var a = camera.Project(wires[s].A, width, height);
            var b = camera.Project(wires[s].B, width, height);
            var near = Math.Min(a.Depth, b.Depth) - wires[s].Radius * stretch;
            if (Math.Max(a.Depth, b.Depth) + wires[s].Radius < 0)
                continue;
            if (near < Near)
            {
                foreach (var list in lists)
                    list.Add(s);
                continue;
            }
            var reach = focal * wires[s].Radius * stretch * stretch / near + 1;
            Vector2 p = new(a.X, a.Y), d = new Vector2(b.X, b.Y) - p;
            var square = Math.Max(d.LengthSquared(), 1e-12f);
            int Clip(float v, int count) => (int)Math.Clamp(MathF.Floor(v / Tile), 0, count - 1);
            for (var y = Clip(Math.Min(a.Y, b.Y) - reach, rows); y <= Clip(Math.Max(a.Y, b.Y) + reach, rows); y++)
                for (var x = Clip(Math.Min(a.X, b.X) - reach, columns); x <= Clip(Math.Max(a.X, b.X) + reach, columns); x++)
                {
                    var center = new Vector2((x + 0.5f) * Tile, (y + 0.5f) * Tile);
                    var t = Math.Clamp(Vector2.Dot(center - p, d) / square, 0, 1);
                    if (Vector2.Distance(center, p + d * t) <= reach + Tile * 0.7072f)
                        lists[y * columns + x].Add(s);
                }
        }
        var starts = new int[lists.Length + 1];
        for (var i = 0; i < lists.Length; i++)
            starts[i + 1] = starts[i] + lists[i].Count;
        return (starts, lists.SelectMany(l => l).ToArray(), columns);
    }

    /// <summary>1画素の色。縁を滑らかにするため、画素の中の4か所を平均する。</summary>
    private static void Shade(Index1D index, View view, ArrayView<Segment> segments, ArrayView<int> starts, ArrayView<int> items, ArrayView<uint> pixels)
    {
        int x = index % view.Width, y = index / view.Width;
        var tile = y / Tile * view.Columns + x / Tile;
        int from = starts[tile], to = starts[tile + 1];
        var sum = new Float3(0, 0, 0);
        if (from == to)
            sum = view.Background * view.Background * 4;
        else
            for (var i = 0; i < 4; i++)
            {
                // 4か所を、縦にも横にも重ならないようにずらす。
                var ox = i == 0 ? 0.375f : i == 1 ? 0.875f : i == 2 ? 0.125f : 0.625f;
                var oy = 0.125f + 0.25f * i;
                var direction = view.Forward * view.Focal + view.Right * (x + ox - view.Width * 0.5f) - view.Up * (y + oy - view.Height * 0.5f);
                direction *= 1 / XMath.Sqrt(Float3.Dot(direction, direction));
                sum += Trace(view, direction, segments, items, from, to);
            }
        // 明るさは光の量で足し、最後に画面の明るさ（ほぼ平方根）へ直す。
        uint r = Level(sum.X), g = Level(sum.Y), b = Level(sum.Z);
        pixels[index] = r | g << 8 | b << 16 | 0xFF000000u;
    }

    private static uint Level(float sum) => (uint)(XMath.Sqrt(XMath.Clamp(sum * 0.25f, 0f, 1f)) * 255 + 0.5f);

    private static Float3 Trace(View view, Float3 direction, ArrayView<Segment> segments, ArrayView<int> items, int from, int to)
    {
        var nearest = float.MaxValue;
        var hit = -1;
        for (var i = from; i < to; i++)
        {
            var t = Intersect(view.Position, direction, segments[items[i]]);
            if (t > 0 && t < nearest)
            {
                nearest = t;
                hit = items[i];
            }
        }
        // 色は画面の明るさで指定されているので、光の量（ほぼ2乗）に直す。
        var background = view.Background * view.Background;
        if (hit < 0)
            return background;
        var segment = segments[hit];
        var point = view.Position + direction * nearest;
        var axis = segment.B - segment.A;
        var along = XMath.Clamp(Float3.Dot(point - segment.A, axis) / XMath.Max(Float3.Dot(axis, axis), 1e-12f), 0f, 1f);
        var normal = (point - segment.A - axis * along) * (1 / segment.Radius);
        // 視点の側から照らす。丸みが分かるよう、縁へ向かって暗くする。
        var light = 0.25f + 0.75f * XMath.Max(-Float3.Dot(normal, direction), 0f);
        var depth = nearest * Float3.Dot(direction, view.Forward);
        var fade = 0.8f * XMath.Clamp((depth - view.FadeStart) / (view.FadeEnd - view.FadeStart), 0f, 1f);
        return segment.Color * segment.Color * (light * (1 - fade)) + background * fade;
    }

    /// <summary>
    /// 光線と、両端の丸い棒の、手前の交点までの距離。当たらなければ負。向きの長さは 1 とする。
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
                return -1;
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
        return h < 0 ? -1 : ahead - b - XMath.Sqrt(h);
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
        starts?.Dispose();
        items?.Dispose();
        pixels?.Dispose();
    }
}
