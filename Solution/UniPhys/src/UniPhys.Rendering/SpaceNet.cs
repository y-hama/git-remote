using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Rendering;

/// <summary>赤道面の曲がった空間の、平らな空間への埋め込み。網の上の長さが、その場で測った長さと同じになる面を、軸のまわりに回した形で表す。長さは GM/c² を1とする。</summary>
/// <remarks>回らないブラックホールでは、Flamm の放物面 z = √(8(r − 2)) になる。</remarks>
public static class SpaceShape
{
    public const int Size = 512, Parts = 4;
    /// <summary>網の端の r。</summary>
    public const double Outer = 30;
    /// <summary>渦の角度は、空間がこの時間 [GM/c³] に引きずられる分とする。</summary>
    public const double Dragged = 10;

    /// <summary>一周の長さ ÷ 2π。</summary>
    public static double Around(double r, double spin) => Math.Sqrt(r * r + spin * spin + 2 * spin * spin / r);

    /// <summary>地平面から外の端までの表。一周の半径 ρ について √(ρ − 地平面での値) が等間隔に並び、それぞれ、端から測った深さ、本当の距離、渦の角度、時計の進み。</summary>
    public static double[,] Table(double spin)
    {
        var horizon = 1 + Math.Sqrt(1 - spin * spin);
        var (first, last) = (Around(horizon, spin), Around(Outer, spin));
        var table = new double[Size, Parts];
        var (r, height, length) = (horizon, 0.0, 0.0);
        for (var i = 0; i < Size; i++)
        {
            var root = (double)i / (Size - 1) * Math.Sqrt(last - first);
            var next = i == 0 ? horizon : Inverse(first + root * root);
            // r = horizon + q² と置くと、地平面でも値が無限大にならない。
            const int steps = 8;
            var (q0, q1) = (Math.Sqrt(r - horizon), Math.Sqrt(Math.Max(0, next - horizon)));
            for (var k = 0; k < steps; k++)
            {
                var q = q0 + (q1 - q0) * (k + 0.5) / steps;
                var at = horizon + q * q;
                // dr/dq × √(r²/Δ)。Δ = (r − 地平面)(r − 内側の地平面)。
                var stretch = 2 * at / Math.Sqrt(at - (2 - horizon));
                var spread = 2 * q * (at - spin * spin / (at * at)) / Around(at, spin);
                height += Math.Sqrt(Math.Max(0, stretch * stretch - spread * spread)) * (q1 - q0) / steps;
                length += stretch * (q1 - q0) / steps;
            }
            r = next;
            var area = Math.Pow(Around(r, spin), 2);
            var drag = 2 * spin / (r * area);
            (table[i, 0], table[i, 1], table[i, 2], table[i, 3]) = (height, length, drag * Dragged, Math.Sqrt(Math.Max(0, (r * r - 2 * r + spin * spin) / area)));
        }
        for (var i = 0; i < Size; i++)
            table[i, 0] -= height;
        return table;

        double Inverse(double around)
        {
            var (low, high) = (horizon, Outer);
            for (var k = 0; k < 60; k++)
                (low, high) = Around((low + high) / 2, spin) < around ? ((low + high) / 2, high) : (low, (low + high) / 2);
            return high;
        }
    }
}

/// <summary>網の置き方。長さは注視距離を1とし、カメラを原点とする。</summary>
/// <remarks>整数の Spokes が間に無いと、ILGPU が並びの同じ別の型と取り違えて、OpenCL のコードを作れない。</remarks>
public struct NetData
{
    public Float3 Center, AxisX, AxisY, AxisZ;
    /// <summary>筋の数。</summary>
    public int Spokes;
    /// <summary>GM/c²。</summary>
    public float Mass;
    /// <summary>一周の半径の範囲と、地平面からエルゴ球の端までの本当の距離 [GM/c²]。</summary>
    public float Inner, Outer, Ergo;
}

/// <summary>空間の曲がりを表す網を、描き終えた画像に重ねる。網は図なので、光の曲がりは受けない。</summary>
public sealed class SpaceNet(Accelerator accelerator) : IDisposable
{
    private const int steps = 160;
    private readonly Action<Index1D, int, CameraData, NetData, ArrayView<float>, ArrayView<float>, ArrayView<uint>> draw = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, CameraData, NetData, ArrayView<float>, ArrayView<float>, ArrayView<uint>>(DrawBlock);
    private readonly Input<float> input = new(accelerator);
    private (double Spin, List<float> Values)? last;

    public void Draw(int blocks, int blockSize, CameraData view, Camera camera, Pose pose, double mass, double spin, ArrayView<float> depth, ArrayView<uint> color)
    {
        if (last?.Spin != spin)
            last = (spin, [.. SpaceShape.Table(spin).Cast<double>().Select(v => (float)v)]);
        Float3 Axis(Vector3D v) => Float3.From(pose.Rotation.Rotate(v));
        var net = new NetData
        {
            Spokes = 32,
            Center = Float3.From((pose.Position - camera.Position) * (1 / camera.Focus)), AxisX = Axis(Vector3D.UnitX), AxisY = Axis(Vector3D.UnitY), AxisZ = Axis(Vector3D.UnitZ), Mass = (float)(mass / camera.Focus),
            Inner = (float)SpaceShape.Around(1 + Math.Sqrt(1 - spin * spin), spin), Outer = (float)SpaceShape.Around(SpaceShape.Outer, spin),
        };
        net.Ergo = Length((float)SpaceShape.Around(2, spin), net, last.Value.Values);
        draw(blocks, blockSize, view, net, input.Upload(last.Value.Values), depth, color);
    }

    private static float Length(float around, NetData net, List<float> table)
    {
        var at = Math.Sqrt((around - net.Inner) / (net.Outer - net.Inner)) * (SpaceShape.Size - 1);
        var cell = Math.Min((int)at, SpaceShape.Size - 2);
        return (float)(table[cell * SpaceShape.Parts + 1] * (cell + 1 - at) + table[(cell + 1) * SpaceShape.Parts + 1] * (at - cell));
    }

    public void Dispose() => input.Dispose();

    /// <summary>一周の半径が around の所の、表の値。</summary>
    private static float At(float around, int part, NetData net, ArrayView<float> table)
    {
        var at = XMath.Sqrt(XMath.Clamp((around - net.Inner) / (net.Outer - net.Inner), 0f, 1f)) * (SpaceShape.Size - 1);
        var cell = XMath.Min((int)at, SpaceShape.Size - 2);
        return table[cell * SpaceShape.Parts + part] * (cell + 1 - at) + table[(cell + 1) * SpaceShape.Parts + part] * (at - cell);
    }

    private static void DrawBlock(Index1D block, int size, CameraData camera, NetData net, ArrayView<float> table, ArrayView<float> depth, ArrayView<uint> color)
    {
        var end = XMath.Min((block + 1) * size, color.IntLength);
        for (var i = block * size; i < end; i++)
        {
            var (px, py) = camera.Center(i);
            var look = camera.Direction(px, py);
            var d = new Float3(Float3.Dot(look, net.AxisX), Float3.Dot(look, net.AxisY), Float3.Dot(look, net.AxisZ));
            var start = new Float3(Float3.Dot(net.Center, net.AxisX), Float3.Dot(net.Center, net.AxisY), Float3.Dot(net.Center, net.AxisZ)) * (-1f / net.Mass);
            // 網を囲む円柱（半径 Outer、高さは網の深さ）を通る範囲だけを調べる。
            var bottom = table[0];
            var (a, b, c) = (d.X * d.X + d.Y * d.Y, start.X * d.X + start.Y * d.Y, start.X * start.X + start.Y * start.Y - net.Outer * net.Outer);
            var inside = b * b - a * c;
            if (inside <= 0f || a < 1e-12f)
                continue;
            var (from, to) = (XMath.Max((-b - XMath.Sqrt(inside)) / a, 0f), (-b + XMath.Sqrt(inside)) / a);
            if (XMath.Abs(d.Z) > 1e-6f)
            {
                var (top, low) = (-start.Z / d.Z, (bottom - start.Z) / d.Z);
                (from, to) = (XMath.Max(from, XMath.Min(top, low)), XMath.Min(to, XMath.Max(top, low)));
            }
            else if (start.Z > 0f || start.Z < bottom)
                continue;
            if (!(to > from))
                continue;
            var (seen, left) = (new Float3(0f, 0f, 0f), 1f);
            var before = Above(start + d * from, net, table);
            for (var k = 1; k <= steps && left > 0.02f; k++)
            {
                var t = from + (to - from) * k / steps;
                var now = Above(start + d * t, net, table);
                if (before * now <= 0f && before != now)
                {
                    var (near, far) = (t - (to - from) / steps, t);
                    for (var n = 0; n < 12; n++)
                    {
                        var middle = (near + far) * 0.5f;
                        if (Above(start + d * middle, net, table) * before > 0f)
                            near = middle;
                        else
                            far = middle;
                    }
                    var p = start + d * far;
                    var around = XMath.Sqrt(p.X * p.X + p.Y * p.Y);
                    if (around > net.Inner && depth[i] > far * net.Mass)
                    {
                        var tint = Cloth(p, around, d, far * camera.PixelSize, net, table, out var cover);
                        seen += tint * (cover * left);
                        left *= 1f - cover;
                    }
                }
                before = now;
            }
            if (left < 1f)
            {
                var below = color[i];
                color[i] = RayTracer.Pack(new Float3((below & 255) / 255f, (below >> 8 & 255) / 255f, (below >> 16 & 255) / 255f) * left + seen);
            }
        }
    }

    /// <summary>網からの高さ。</summary>
    private static float Above(Float3 p, NetData net, ArrayView<float> table) => p.Z - At(XMath.Sqrt(p.X * p.X + p.Y * p.Y), 0, net, table);

    /// <summary>網の上の点の色。</summary>
    /// <param name="pixel">そこでの1画素の幅。</param>
    private static Float3 Cloth(Float3 p, float around, Float3 d, float pixel, NetData net, ArrayView<float> table, out float cover)
    {
        var slip = 1e-3f * around;
        var slope = (At(around + slip, 0, net, table) - At(around - slip, 0, net, table)) / (2f * slip);
        var normal = new Float3(-slope * p.X / around, -slope * p.Y / around, 1f).Normalized();
        var width = pixel / XMath.Max(XMath.Abs(Float3.Dot(normal, d)), 0.12f);
        // 輪は、本当の距離で 2 GM/c² ごと。筋は、空間と一緒に引きずられる。
        var length = At(around, 1, net, table);
        var ring = Gap(length / 2f) * 2f;
        var spoke = Gap((XMath.Atan2(p.Y, p.X) - At(around, 2, net, table)) / (2f * XMath.PI) * net.Spokes) * (2f * XMath.PI / net.Spokes) * around;
        var line = XMath.Clamp(1.4f - XMath.Min(ring, spoke) / width, 0f, 1f);
        // 筋が画素より細かく並ぶ所では、一様な濃さにする。
        var crowded = XMath.Clamp(2f * XMath.PI / net.Spokes * around / (4f * width), 0f, 1f);
        line = line * crowded + 0.35f * (1f - crowded);
        var clock = At(around, 3, net, table);
        // 時計が進む所は青緑、遅れる所は紫から赤。
        var tint = clock > 0.6f ? Mix(new(0.72f, 0.35f, 0.95f), new(0.25f, 0.8f, 0.95f), (clock - 0.6f) / 0.4f) : Mix(new(1f, 0.25f, 0.12f), new(0.72f, 0.35f, 0.95f), clock / 0.6f);
        // 地平面の縁（赤）と、止まっていられなくなる境目（黄）。
        var edge = XMath.Clamp(2.6f - length / width, 0f, 1f);
        var limit = net.Ergo > 0.05f ? XMath.Clamp(2f - XMath.Abs(length - net.Ergo) / width, 0f, 1f) : 0f;
        tint = Mix(Mix(tint, new(1f, 0.85f, 0.2f), limit), new(1f, 0.2f, 0.1f), edge);
        var fade = XMath.Clamp((net.Outer - around) / 4f, 0f, 1f);
        cover = XMath.Max(0.1f + 0.72f * line, 0.95f * XMath.Max(edge, limit)) * fade;
        return tint;
    }

    /// <summary>最も近い整数までの差。</summary>
    private static float Gap(float v) => XMath.Abs(v - XMath.Floor(v + 0.5f));

    private static Float3 Mix(Float3 a, Float3 b, float share) => a * (1f - share) + b * share;
}
