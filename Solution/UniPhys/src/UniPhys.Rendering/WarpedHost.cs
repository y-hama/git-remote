using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Runtime.Intrinsics;
using UniPhys.Core;

namespace UniPhys.Rendering;

public sealed partial class WarpedSky
{
    /// <summary>CPU で、1つの点の10個の値をまとめて読む。式は <see cref="ViewField"/> と同じ。</summary>
    private readonly struct HostField(WarpedSpace space) : IWarpField
    {
        private readonly float[] places = space.Grid.Places, times = Times(space, _ => 0);
        private readonly float[][] values = [.. space.Frames.Select(f => f.Values)];

        public float Time(int i) => times[i];

        private Weights Along(float x, int zero, int count, int fold, float scale, int table)
        {
            var spot = Weights.Spot(x, scale);
            var (cell, near) = (table + (int)spot, table + Weights.Beside(spot));
            return new(x, spot, zero, count, fold, scale, places[cell], places[cell + 1], places[near], places[near + 1]);
        }

        public Motion Near(Float3 x, Float3 p, float time, int young, WarpData w)
        {
            var flip = new Float3(w.FoldX != 0 && x.X < 0f ? -1f : 1f, w.FoldY != 0 && x.Y < 0f ? -1f : 1f, w.FoldZ != 0 && x.Z < 0f ? -1f : 1f);
            (x, p) = (x.Times(flip), p.Times(flip));
            var scale = (WarpedGrid.Steps - 1) / (w.Reach * (float)WarpedSpace.Margin);
            var a = Along(x.X, w.FirstX, w.X, w.FoldX, scale, 0);
            var b = Along(x.Y, w.FirstY, w.Y, w.FoldY, scale, 0);
            var c = Along(x.Z, w.FirstZ, w.LastZ, w.FoldZ, scale, WarpedGrid.Steps);
            var old = Math.Max(young - 1, 0);
            var late = Vector256.Create(young == old ? 1f : Math.Clamp((time - times[old]) / (times[young] - times[old]), 0f, 1f));
            ref var first = ref MemoryMarshal.GetArrayDataReference(values[old]);
            ref var second = ref MemoryMarshal.GetArrayDataReference(values[young]);
            // 前半の8個と、残りの2個。0 が値、1〜3 が3つの向きの微分。
            Vector256<float> v0 = default, v1 = default, v2 = default, v3 = default;
            Vector128<float> r0 = default, r1 = default, r2 = default, r3 = default;
            for (var k = 0; k < 3; k++)
                for (var j = 0; j < 3; j++)
                {
                    var (line, along, across) = (b.Value(j) * c.Value(k), b.Slope(j) * c.Value(k), b.Value(j) * c.Slope(k));
                    var row = (((c.First + k) * w.Y + b.First + j) * w.X + a.First) * WarpedFrame.Parts;
                    Vector256<float> sum = default, slope = default;
                    Vector128<float> rest = default, tilt = default;
                    for (var i = 0; i < 3; i++)
                    {
                        var at = row + i * WarpedFrame.Parts;
                        var (m, n) = (Vector256.LoadUnsafe(ref first, (nuint)at), Vector256.LoadUnsafe(ref second, (nuint)at));
                        m = Vector256.MultiplyAddEstimate(n - m, late, m);
                        // 残りの2個は、配列の外を読まないように、2つ前から4個読んで、後ろの2個を使う。
                        var (d, e) = (Vector128.LoadUnsafe(ref first, (nuint)at + 6), Vector128.LoadUnsafe(ref second, (nuint)at + 6));
                        d = Vector128.MultiplyAddEstimate(e - d, late.GetLower(), d);
                        var (share, change) = (a.Value(i), a.Slope(i));
                        (sum, slope) = (Vector256.MultiplyAddEstimate(m, Vector256.Create(share), sum), Vector256.MultiplyAddEstimate(m, Vector256.Create(change), slope));
                        (rest, tilt) = (Vector128.MultiplyAddEstimate(d, Vector128.Create(share), rest), Vector128.MultiplyAddEstimate(d, Vector128.Create(change), tilt));
                    }
                    (v0, v1, v2, v3) = (v0 + sum * line, v1 + slope * line, v2 + sum * along, v3 + sum * across);
                    (r0, r1, r2, r3) = (r0 + rest * line, r1 + tilt * line, r2 + rest * along, r3 + rest * across);
                }
            // 計量の逆の6個は、xx、xy、xz、yy、yz、zz。
            var lapse = 1f + v0[0];
            var shift = new Float3(v0[1], v0[2], v0[3]);
            var raised = new Float3(p.X + v0[4] * p.X + v0[5] * p.Y + v0[6] * p.Z, p.Y + v0[5] * p.X + v0[7] * p.Y + r0[2] * p.Z, p.Z + v0[6] * p.X + r0[2] * p.Y + r0[3] * p.Z);
            var energy = MathF.Sqrt(MathF.Max(Float3.Dot(raised, p), 1e-20f));
            var forth = Vector256.Create(-energy, p.X, p.Y, p.Z, 0f, 0f, 0f, 0f);
            var half = -lapse / (2f * energy);
            forth += Vector256.Create(0f, 0f, 0f, 0f, p.X * p.X, 2f * p.X * p.Y, 2f * p.X * p.Z, p.Y * p.Y) * half;
            var after = Vector128.Create(0f, 0f, 2f * p.Y * p.Z, p.Z * p.Z) * half;
            var push = new Float3(Push(v1, r1, forth, after), Push(v2, r2, forth, after), Push(v3, r3, forth, after));
            return new(raised.Times(flip) * (lapse / energy) - shift.Times(flip), push.Times(flip), lapse, energy, MathF.Sqrt(v1[0] * v1[0] + v2[0] * v2[0] + v3[0] * v3[0]));
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static float Push(Vector256<float> slope, Vector128<float> rest, Vector256<float> forth, Vector128<float> after) => Vector256.Dot(slope, forth) + Vector128.Dot(rest, after);
    }
}
