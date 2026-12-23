using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Rendering;

/// <summary>噴流の置き方。長さは吹き出し口の半径を1とし、噴流の軸を Z とする。</summary>
public struct JetData
{
    /// <summary>画面の座標の向きを、噴流の軸での成分に直す行。長さの単位も直す。</summary>
    public Float3 AxisX, AxisY, AxisZ;
    public int Across, Along;
    /// <summary>カメラの位置。</summary>
    public Float3 Eye;
    public float Spacing, Bright;
    /// <summary>1 なら、反対の向きにも同じ噴流が出る。</summary>
    public int Both;
}

/// <summary>光速に近い噴流が出す電波を、視線に沿って足し、描き終えた画像に重ねる。こちらへ向かうガスほど明るい（ビーミング）。</summary>
/// <remarks>電波は噴流の中を透き通るとみなす。色は電波の強さを表し、目に見える光の色ではない。</remarks>
public sealed class JetGlow(Accelerator accelerator) : IDisposable
{
    /// <summary>電波の強さが周波数の −0.6 乗に比例する時に、見える強さにかかるドップラー因子の指数。</summary>
    public const float Beaming = 2.6f;
    /// <summary>先端で止められたガスを、この長さだけ通した時の電波を、画面の明るさ1とする。</summary>
    private const float depthOfWhite = 6f;
    /// <summary>最も明るい色と、見え始める暗さの比。</summary>
    private const float range = 3000f;

    private readonly Action<Index1D, int, CameraData, JetData, ArrayView<JetCell>, ArrayView<float>, ArrayView<uint>> draw =
        accelerator.LoadAutoGroupedStreamKernel<Index1D, int, CameraData, JetData, ArrayView<JetCell>, ArrayView<float>, ArrayView<uint>>(DrawBlock);
    private readonly Input<JetCell> cells = new(accelerator);
    private JetCell[]? sent;
    private ArrayView<JetCell> view;

    public void Draw(int blocks, int blockSize, CameraData camera, Camera eye, JetFlow flow, double bright, ArrayView<float> depth, ArrayView<uint> color)
    {
        if (!ReferenceEquals(sent, flow.Cells))
            (view, sent) = (cells.Upload([.. flow.Cells]), flow.Cells);
        var from = (eye.Position - flow.Pose.Position) * (1 / flow.Radius);
        Vector3D Axis(Vector3D v) => flow.Pose.Rotation.Rotate(v);
        var (x, y, z) = (Axis(Vector3D.UnitX), Axis(Vector3D.UnitY), Axis(Vector3D.UnitZ));
        var scale = eye.Focus / flow.Radius;
        draw(blocks, blockSize, camera, new()
        {
            AxisX = Float3.From(x * scale), AxisY = Float3.From(y * scale), AxisZ = Float3.From(z * scale), Eye = new((float)Vector3D.Dot(x, from), (float)Vector3D.Dot(y, from), (float)Vector3D.Dot(z, from)),
            Across = flow.Across, Along = flow.Along, Spacing = (float)flow.Spacing, Bright = (float)bright, Both = flow.Both ? 1 : 0,
        }, view, depth, color);
    }

    public void Dispose() => cells.Dispose();

    private static void DrawBlock(Index1D block, int size, CameraData camera, JetData jet, ArrayView<JetCell> cells, ArrayView<float> depth, ArrayView<uint> color)
    {
        var end = XMath.Min((block + 1) * size, color.IntLength);
        for (var i = block * size; i < end; i++)
        {
            var (px, py) = camera.Center(i);
            var look = camera.Direction(px, py);
            var d = new Float3(Float3.Dot(look, jet.AxisX), Float3.Dot(look, jet.AxisY), Float3.Dot(look, jet.AxisZ));
            var glow = Along(jet.Eye, d, depth[i], jet, cells);
            if (glow > 0f)
            {
                // 強さの差が何桁もあるので、電波の観測の図と同じく、対数で色にする。
                var tint = GasGlow.Color(XMath.Log(1f + glow * jet.Bright / depthOfWhite * range) / XMath.Log(range));
                var c = color[i];
                color[i] = RayTracer.Pack(new((c & 255) / 255f + tint.X, (c >> 8 & 255) / 255f + tint.Y, (c >> 16 & 255) / 255f + tint.Z));
            }
        }
    }

    /// <summary>光線 eye + d·t の、t が limit までの間に足し合わせた電波の強さ。</summary>
    private static float Along(Float3 eye, Float3 d, float limit, JetData jet, ArrayView<JetCell> cells)
    {
        var (width, length) = (jet.Across * jet.Spacing, jet.Along * jet.Spacing);
        var (a, b, c) = (d.X * d.X + d.Y * d.Y, eye.X * d.X + eye.Y * d.Y, eye.X * eye.X + eye.Y * eye.Y - width * width);
        var (from, to) = (0f, limit);
        if (a > 1e-12f * d.LengthSquared())
        {
            var inside = b * b - a * c;
            if (inside <= 0f)
                return 0f;
            var root = XMath.Sqrt(inside);
            (from, to) = (XMath.Max(from, (-b - root) / a), XMath.Min(to, (-b + root) / a));
        }
        else if (c > 0f)
            return 0f;
        var bottom = jet.Both != 0 ? -length : 0f;
        if (XMath.Abs(d.Z) > 1e-6f * d.Length())
        {
            var (first, second) = ((bottom - eye.Z) / d.Z, (length - eye.Z) / d.Z);
            (from, to) = (XMath.Max(from, XMath.Min(first, second)), XMath.Min(to, XMath.Max(first, second)));
        }
        else if (eye.Z < bottom || eye.Z > length)
            return 0f;
        if (!(to > from))
            return 0f;
        var size = d.Length();
        // 格子の半分ずつ進む。
        var steps = (int)XMath.Clamp((to - from) * size / (0.5f * jet.Spacing) + 1f, 1f, 4096f);
        var step = (to - from) / steps;
        var toward = d * (-1f / size);
        var sum = 0f;
        for (var k = 0; k < steps; k++)
        {
            var p = eye + d * (from + (k + 0.5f) * step);
            sum += Seen(p, toward, jet, cells);
        }
        return sum * step * size;
    }

    /// <summary>点 p のガスが、向き toward に出す電波の強さ。</summary>
    private static float Seen(Float3 p, Float3 toward, JetData jet, ArrayView<JetCell> cells)
    {
        var away = XMath.Sqrt(p.X * p.X + p.Y * p.Y);
        var (x, z) = (away / jet.Spacing - 0.5f, XMath.Abs(p.Z) / jet.Spacing - 0.5f);
        x = XMath.Clamp(x, 0f, jet.Across - 1.001f);
        z = XMath.Clamp(z, 0f, jet.Along - 1.001f);
        var (i, j) = ((int)x, (int)z);
        var (u, v) = (x - i, z - j);
        var at = j * jet.Across + i;
        var (w00, w10, w01, w11) = ((1f - u) * (1f - v), u * (1f - v), (1f - u) * v, u * v);
        var glow = cells[at].Glow * w00 + cells[at + 1].Glow * w10 + cells[at + jet.Across].Glow * w01 + cells[at + jet.Across + 1].Glow * w11;
        if (glow < 1e-9f)
            return 0f;
        var push = cells[at].Out * w00 + cells[at + 1].Out * w10 + cells[at + jet.Across].Out * w01 + cells[at + jet.Across + 1].Out * w11;
        var ahead = cells[at].Ahead * w00 + cells[at + 1].Ahead * w10 + cells[at + jet.Across].Ahead * w01 + cells[at + jet.Across + 1].Ahead * w11;
        var side = p.Z < 0f ? -ahead : ahead;
        var along = push * (p.X * toward.X + p.Y * toward.Y) / XMath.Max(away, 1e-6f) + side * toward.Z;
        var gamma = XMath.Sqrt(1f + push * push + ahead * ahead);
        // ドップラー因子。最も小さい分母は、まっすぐ向かってくる時の約 1 / 2γ。引き算の丸めで、それより小さくしない。
        var doppler = 1f / XMath.Max(gamma - along, 0.5f / gamma);
        return glow * XMath.Exp(Beaming * XMath.Log(doppler));
    }
}
