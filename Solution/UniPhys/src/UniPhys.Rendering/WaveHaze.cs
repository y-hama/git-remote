using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Rendering;

/// <summary>物質の波を、密度に応じた濃さのもやとして、描き終えた画像に重ねる。色の相は波の位相、灰色のもやは力の場を表す。</summary>
/// <remarks>物理の光ではなく、見えない量を見せるための描き方。物体との前後関係は、画素ごとの距離で決める。</remarks>
public sealed class WaveHaze(Accelerator accelerator) : IDisposable
{
    /// <summary>最も薄い辺を真っすぐ通り抜ける時の、密度が最大の所の光学的な厚さ。</summary>
    private const float thickness = 3;

    private readonly Action<Index1D, int, CameraData, HazeData, ArrayView<WaveCell>, ArrayView<float>, ArrayView<float>, ArrayView<uint>> draw =
        accelerator.LoadAutoGroupedStreamKernel<Index1D, int, CameraData, HazeData, ArrayView<WaveCell>, ArrayView<float>, ArrayView<float>, ArrayView<uint>>(DrawBlock);
    private readonly Input<WaveCell> cells = new(accelerator);
    private readonly Input<float> fields = new(accelerator);
    private WaveField? sent;
    private ArrayView<WaveCell> cellView;
    private ArrayView<float> fieldView;

    public void Draw(int blocks, int blockSize, CameraData view, Camera camera, WaveField wave, ArrayView<float> depth, ArrayView<uint> color)
    {
        if (!ReferenceEquals(sent, wave))
        {
            cellView = cells.Upload([.. wave.Values.Select(v => new WaveCell { Re = v.Re, Im = v.Im })]);
            fieldView = fields.Upload(wave.Fields.Length > 0 ? [.. wave.Fields] : [0f]);
            sent = wave;
        }
        var half = wave.Size * 0.5;
        var offset = camera.Position - wave.Pose.Position;
        Vector3D Row(Vector3D axis, double h) => wave.Pose.Rotation.Rotate(axis) * (1 / h);
        var (x, y, z) = (Row(new(1, 0, 0), half.X), Row(new(0, 1, 0), half.Y), Row(new(0, 0, 1), half.Z));
        draw(blocks, blockSize, view, new()
        {
            R0 = Float3.From(x * camera.Focus), R1 = Float3.From(y * camera.Focus), R2 = Float3.From(z * camera.Focus),
            Origin = new((float)Vector3D.Dot(x, offset), (float)Vector3D.Dot(y, offset), (float)Vector3D.Dot(z, offset)),
            X = wave.X, Y = wave.Y, Z = wave.Z, HasField = wave.Fields.Length > 0 ? 1 : 0,
            Extinction = (float)(thickness * camera.Focus / Math.Min(wave.Size.X, Math.Min(wave.Size.Y, wave.Size.Z))),
        }, cellView, fieldView, depth, color);
    }

    public void Dispose()
    {
        cells.Dispose();
        fields.Dispose();
    }

    private static void DrawBlock(Index1D block, int size, CameraData camera, HazeData haze, ArrayView<WaveCell> cells, ArrayView<float> fields, ArrayView<float> depth, ArrayView<uint> color)
    {
        var end = XMath.Min((block + 1) * size, color.IntLength);
        for (int i = block * size; i < end; i++)
        {
            var (px, py) = camera.Center(i);
            var d = camera.Direction(px, py);
            // 直方体が ±1 の立方体になる座標で、光線の入る所と出る所を求める。
            var to = new Float3(Float3.Dot(haze.R0, d), Float3.Dot(haze.R1, d), Float3.Dot(haze.R2, d));
            var (near, far) = (0f, depth[i]);
            (near, far) = Clip(haze.Origin.X, to.X, near, far);
            (near, far) = Clip(haze.Origin.Y, to.Y, near, far);
            (near, far) = Clip(haze.Origin.Z, to.Z, near, far);
            if (!(near < far))
                continue;
            // 格子1マスにつき約1回調べる。1マスしか無い向きでは値が変わらないので数えない。
            var across = Cells(to.X, haze.X) + Cells(to.Y, haze.Y) + Cells(to.Z, haze.Z);
            var steps = (int)XMath.Clamp(across * (far - near) + 1f, 1f, 2048f);
            var length = (far - near) / steps;
            var light = new Float3(0f, 0f, 0f);
            var left = 1f;
            for (var k = 0; k < steps && left > 0.004f; k++)
            {
                var p = haze.Origin + to * (near + (k + 0.5f) * length);
                var (re, im, field) = Sample(p, haze, cells, fields);
                var density = re * re + im * im;
                var solid = 0.25f * XMath.Abs(field);
                var pass = XMath.Exp(-haze.Extinction * length * (density + solid));
                var share = left * (1f - pass) / XMath.Max(density + solid, 1e-20f);
                light += Hue(re, im, density) * (share * density) + new Float3(0.35f, 0.35f, 0.35f) * (share * solid);
                left *= pass;
            }
            var c = color[i];
            light += new Float3(RayTracer.Linear(c & 255), RayTracer.Linear(c >> 8 & 255), RayTracer.Linear(c >> 16 & 255)) * left;
            color[i] = RayTracer.Pack(new(RayTracer.Srgb(light.X), RayTracer.Srgb(light.Y), RayTracer.Srgb(light.Z)));
        }
    }

    private static float Cells(float speed, int count) => count == 1 ? 0f : XMath.Abs(speed) * count * 0.5f;

    private static (float, float) Clip(float at, float speed, float near, float far)
    {
        if (speed == 0f)
            return XMath.Abs(at) < 1f ? (near, far) : (1f, 0f);
        var (a, b) = ((-1f - at) / speed, (1f - at) / speed);
        return (XMath.Max(near, XMath.Min(a, b)), XMath.Min(far, XMath.Max(a, b)));
    }

    /// <summary>まわりの8つの格子の値を、距離に応じて混ぜる。</summary>
    private static (float Re, float Im, float Field) Sample(Float3 p, HazeData haze, ArrayView<WaveCell> cells, ArrayView<float> fields)
    {
        var (x, fx) = Split(p.X, haze.X);
        var (y, fy) = Split(p.Y, haze.Y);
        var (z, fz) = Split(p.Z, haze.Z);
        var (re, im, field) = (0f, 0f, 0f);
        for (var k = 0; k < 8; k++)
        {
            var (i, j, l) = (k & 1, k >> 1 & 1, k >> 2);
            var weight = (i == 0 ? 1f - fx : fx) * (j == 0 ? 1f - fy : fy) * (l == 0 ? 1f - fz : fz);
            if (weight == 0f)
                continue;
            var at = ((z + l) % haze.Z * haze.Y + (y + j) % haze.Y) * haze.X + (x + i) % haze.X;
            var c = cells[at];
            re += weight * c.Re;
            im += weight * c.Im;
            if (haze.HasField != 0)
                field += weight * fields[at];
        }
        return (re, im, field);
    }

    private static (int, float) Split(float p, int count)
    {
        if (count == 1)
            return (0, 0f);
        var u = XMath.Clamp((p + 1f) * 0.5f * count, 0f, count - 0.001f);
        var i = (int)u;
        return (i, u - i);
    }

    /// <summary>位相を色の相で表す。位相が1周すると、色も赤、緑、青を通って1周する。</summary>
    private static Float3 Hue(float re, float im, float density)
    {
        if (density < 1e-20f)
            return new(0f, 0f, 0f);
        var scale = 1f / XMath.Sqrt(density);
        var (c, s) = (re * scale, im * scale);
        const float h = 0.8660254f;
        return new(0.5f + 0.5f * c, 0.5f + 0.5f * (-0.5f * c + h * s), 0.5f + 0.5f * (-0.5f * c - h * s));
    }
}

public struct WaveCell
{
    public float Re, Im;
}

/// <summary>もやの置き方。行 R0〜R2 と Origin は、カメラ中心の座標から、直方体が ±1 の立方体になる座標への変換。</summary>
public struct HazeData
{
    public Float3 R0, R1, R2, Origin;
    public int X, Y, Z, HasField;
    /// <summary>密度が最大の所を、注視距離だけ進む時の光学的な厚さ。</summary>
    public float Extinction;
}
