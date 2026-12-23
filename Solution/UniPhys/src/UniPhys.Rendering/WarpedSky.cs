using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Rendering;

/// <summary>
/// 計算で求めた時空ごしに見える星空。光の道すじを、カメラから過去へさかのぼってたどる。
/// ブラックホールが動いて時空が変わっていく間の、光の曲がりと振動数の変化も、式のまま入る。
/// </summary>
/// <remarks>
/// 道すじは、光の運動量 p を使う式 H = α √(γⁱʲ pᵢ pⱼ) − βⁱ pᵢ で決まる（dx/dt = ∂H/∂p、dp/dt = −∂H/∂x）。
/// 星の見える向きは、影の縁を除けば画面の上でなめらかに変わる。そこで、粗い間隔の光線から始めて、間隔を半分ずつにし、
/// まわりの光線の間をつないで済む所では、新しくたどらない。
/// </remarks>
/// <param name="wide">CPU では、10個の値をまとめて計算する。結果は丸め誤差の範囲で同じで、速さだけが違う。</param>
public sealed partial class WarpedSky(Accelerator accelerator, bool wide = true) : IDisposable
{
    /// <summary>始めにたどる光線の間隔 [画素] と、間隔を半分にする回数。</summary>
    private const int gap = 8, levels = 3;
    /// <summary>光線の歩数の上限。</summary>
    private const int most = 400;
    /// <summary>その場で測った光の振動数が、カメラの所の何倍を超えたら、地平面から来たとみなすか。地平面に張り付いた光は、さかのぼるほど限りなく強くなる。</summary>
    private const float buried = 12f;
    /// <summary>時計の進みがこれより遅い所は、必ず地平面の中にある。</summary>
    private const float stopped = 0.12f;

    private readonly Action<Index1D, CameraData, WarpData, ArrayView<float>, ArrayView<float>, ArrayView<float>, ArrayView<Float4>> scout = accelerator.LoadAutoGroupedStreamKernel<Index1D, CameraData, WarpData, ArrayView<float>, ArrayView<float>, ArrayView<float>, ArrayView<Float4>>(Scout);
    private readonly Action<Index1D, CameraData, WarpData, WarpLevel, ArrayView<float>, ArrayView<float>, ArrayView<float>, ArrayView<Float4>, ArrayView<Float4>> refine = accelerator.LoadAutoGroupedStreamKernel<Index1D, CameraData, WarpData, WarpLevel, ArrayView<float>, ArrayView<float>, ArrayView<float>, ArrayView<Float4>, ArrayView<Float4>>(Refine);
    private readonly Action<Index1D, int, CameraData, WarpData, WarpLevel, ArrayView<float>, ArrayView<float>, ArrayView<float>, ArrayView<Float4>, WarpSky, ArrayView<Float3>> paint = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, CameraData, WarpData, WarpLevel, ArrayView<float>, ArrayView<float>, ArrayView<float>, ArrayView<Float4>, WarpSky, ArrayView<Float3>>(Paint);
    private readonly bool host = wide && accelerator.AcceleratorType == AcceleratorType.CPU;
    private readonly Input<float> placeInput = new(accelerator), timeInput = new(accelerator), tintInput = new(accelerator);
    private readonly List<float> tints = [.. DopplerTable.Values];
    private MemoryBuffer1D<float, Stride1D.Dense>? frames, sky;
    /// <summary>間隔ごとの、光線の行き先。</summary>
    private readonly MemoryBuffer1D<Float4, Stride1D.Dense>?[] rays = new MemoryBuffer1D<Float4, Stride1D.Dense>?[levels];
    /// <summary>デバイスに置いてある写し。番号は置き場所。</summary>
    private WarpedFrame?[] held = [];

    /// <summary>星空の光を書く。</summary>
    public void Draw(int blocks, int blockSize, CameraData view, Camera camera, WarpedSpace space, ArrayView<Float3> light)
    {
        var (data, last, places, times) = Look(view, camera, space, (int)light.Length / view.Width);
        var stars = new WarpSky((sky ??= accelerator.Allocate1D(Starlight.Table)).View, tintInput.Upload(tints));
        if (host)
        {
            var field = new HostField(space);
            Parallel.For(0, blocks, i => PaintSome(i, blockSize, view, data, last, field, rays[^1]!.View, stars, light));
        }
        else
            paint(blocks, blockSize, view, data, last, places, times, frames!.View, rays[^1]!.View, stars, light);
    }

    /// <summary>画面の、最も細かい間隔の光線が、どこから来たか。比が 0 なら、地平面から来た。</summary>
    public (Vector3D Way, double Shift)[,] Follow(Camera camera, WarpedSpace space, int width, int height)
    {
        var last = Look(new(camera, width, height), camera, space, height).Last;
        accelerator.Synchronize();
        var (all, result) = (rays[^1]!.GetAsArray1D(), new (Vector3D, double)[(width + last.Gap - 1) / last.Gap, (height + last.Gap - 1) / last.Gap]);
        for (var i = 0; i < result.GetLength(0); i++)
            for (var j = 0; j < result.GetLength(1); j++)
                result[i, j] = all[(j + 1) * last.Wide + i + 1] is var end ? (new(end.X, end.Y, end.Z), end.Shift) : default;
        return result;
    }

    /// <summary>粗い間隔から順に、光線の行き先を決める。</summary>
    private (WarpData Data, WarpLevel Last, ArrayView<float> Places, ArrayView<float> Times) Look(CameraData view, Camera camera, WarpedSpace space, int rows)
    {
        var data = Data(space, camera);
        if (host)
            accelerator.Synchronize();
        else
            Load(space);
        var (field, places, times) = (new HostField(space), placeInput.Upload([.. space.Grid.Places]), timeInput.Upload([.. Times(space, f => Array.IndexOf(held, f))]));
        var level = new WarpLevel();
        for (var i = 0; i < levels; i++)
        {
            level = new() { Gap = gap >> i, From = level.Wide };
            // 画面の端の外にも、1つずつ余分に要る。
            level.Wide = (view.Width + level.Gap - 1) / level.Gap + 3;
            var nodes = level.Wide * ((rows + level.Gap - 1) / level.Gap + 3);
            if (rays[i]?.Length != nodes)
            {
                rays[i]?.Dispose();
                rays[i] = accelerator.Allocate1D<Float4>(nodes);
            }
            var (coarse, fine, now) = (i == 0 ? default : rays[i - 1]!.View, rays[i]!.View, level);
            if (host)
                Parallel.For(0, nodes, n =>
                {
                    if (now.From == 0)
                        ScoutOne(n, view, data with { Wide = now.Wide }, field, fine);
                    else
                        RefineOne(n, view, data, now, field, coarse, fine);
                });
            else if (i == 0)
                scout(nodes, view, data with { Wide = level.Wide }, places, times, frames!.View, fine);
            else
                refine(nodes, view, data, level, places, times, frames!.View, coarse, fine);
        }
        return (data, level, places, times);
    }

    /// <summary>まだ置いていない時刻の値だけを、デバイスへ送る。</summary>
    private void Load(WarpedSpace space)
    {
        var size = space.Frames[0].Values.Length;
        if (held.Length < space.Frames.Count || frames!.Length != (long)held.Length * size)
        {
            accelerator.Synchronize();
            frames?.Dispose();
            held = new WarpedFrame?[Math.Max(space.Frames.Count + 4, 4)];
            frames = accelerator.Allocate1D<float>((long)held.Length * size);
        }
        var needed = space.Frames.ToHashSet<WarpedFrame>(ReferenceEqualityComparer.Instance);
        for (var i = 0; i < held.Length; i++)
            if (held[i] is { } old && !needed.Remove(old))
                held[i] = null;
        foreach (var frame in needed)
        {
            var slot = Array.IndexOf(held, null);
            held[slot] = frame;
            frames.View.SubView((long)slot * size, size).CopyFromCPU(frame.Values);
        }
    }

    /// <summary>時刻ごとの値の表。時刻、写しの置き場所、つなぎ目の球の4つの値の順に、それぞれ全部の時刻の分が並ぶ。</summary>
    private static float[] Times(WarpedSpace space, Func<WarpedFrame, int> slot)
    {
        Func<WarpedFrame, double>[] of = [f => f.Time - space.Passing, f => slot(f), f => f.Size, f => f.Growth, f => f.Pace, f => f.Drift];
        return [.. of.SelectMany(v => space.Frames.Select(f => (float)v(f)))];
    }

    private static WarpData Data(WarpedSpace space, Camera camera)
    {
        var (grid, turn) = (space.Grid, space.Pose.Rotation.Conjugate());
        Float3 Axis(Vector3D v) => Float3.From(turn.Rotate(v));
        return new()
        {
            From = Float3.From(turn.Rotate(camera.Position - space.Pose.Position) * (1 / space.Unit)),
            AxisX = Axis(Vector3D.UnitX), AxisY = Axis(Vector3D.UnitY), AxisZ = Axis(Vector3D.UnitZ),
            Mass = (float)space.Mass, Turn = (float)space.Turn, Reach = (float)space.Reach, Size = space.Frames[0].Values.Length, Count = space.Frames.Count,
            X = grid.X, Y = grid.Y, FirstX = grid.FirstX, FirstY = grid.FirstY, FirstZ = grid.FirstZ,
            FoldX = grid.FoldX ? 1 : 0, FoldY = grid.FoldY ? 1 : 0, FoldZ = grid.FoldZ ? 1 : 0, LastZ = grid.Z,
        };
    }

    public void Dispose()
    {
        placeInput.Dispose();
        timeInput.Dispose();
        tintInput.Dispose();
        frames?.Dispose();
        sky?.Dispose();
        foreach (var buffer in rays)
            buffer?.Dispose();
    }

    /// <summary>光が来た向きと、星から出た時の振動数に対する、見える振動数の比。地平面から来た光は、比が 0。</summary>
    public readonly struct Float4(Float3 way, float shift)
    {
        public readonly float X = way.X, Y = way.Y, Z = way.Z, Shift = shift;
        public Float3 Way => new(X, Y, Z);
    }

    public readonly struct WarpSky(ArrayView<float> stars, ArrayView<float> tints)
    {
        public readonly ArrayView<float> Stars = stars, Tints = tints;
    }

    /// <summary>光線の間隔 [画素] と、1行の数。From は、1つ粗い間隔の1行の数。</summary>
    public struct WarpLevel
    {
        public int Gap, Wide, From;
    }

    public struct WarpData
    {
        /// <summary>時空の軸で見た、カメラの位置と、シーンの軸の向き。</summary>
        public Float3 From, AxisX, AxisY, AxisZ;
        public float Mass, Turn, Reach;
        public int Size, Count, X, Y, FirstX, FirstY, FirstZ, FoldX, FoldY, FoldZ, LastZ, Wide;

        public readonly Float3 ToSpace(Float3 v) => AxisX * v.X + AxisY * v.Y + AxisZ * v.Z;
        public readonly Float3 ToScene(Float3 v) => new(Float3.Dot(AxisX, v), Float3.Dot(AxisY, v), Float3.Dot(AxisZ, v));
    }

    /// <summary>1つの場所での、光の動き。</summary>
    internal readonly struct Motion(Float3 speed, Float3 push, float lapse, float energy, float pull)
    {
        /// <summary>dx/dt と dp/dt。</summary>
        public readonly Float3 Speed = speed, Push = push;
        /// <summary>時計の進み α、その場で測った振動数、α の傾き。</summary>
        public readonly float Lapse = lapse, Energy = energy, Pull = pull;
    }

    /// <summary>質量と回転だけで決まる、遠くの時空。</summary>
    private static Motion Far(Float3 x, Float3 p, WarpData w)
    {
        var r = x.Length();
        var small = w.Mass / (2f * r);
        var (up, down) = (1f + small, 1f - small);
        var lapse = down / up;
        // γⁱʲ = ψ⁻⁴ δⁱʲ。
        var narrow = 1f / (up * up);
        var length = p.Length();
        var out3 = x * (1f / (r * r));
        // dα/dr = 2 s / (r (1 + s)²)、d(ψ⁻²)/dr = 2 s / (r (1 + s)³)。
        var fall = 2f * small * narrow;
        var push = out3 * (-length * narrow * (fall + 2f * lapse * small / up));
        // βⁱ = 2 J (y, −x, 0) / r³。
        var drag = 2f * w.Turn / (r * r * r);
        var about = drag * (x.Y * p.X - x.X * p.Y);
        push += new Float3(-drag * p.Y, drag * p.X, 0f) - out3 * (3f * about);
        return new(p * (lapse * narrow / length) - new Float3(drag * x.Y, -drag * x.X, 0f), push, lapse, length * narrow, fall / r);
    }

    /// <summary>1つの向きの、まわり3点の重みと、位置で微分した重み。</summary>
    internal readonly struct Weights
    {
        public readonly int First;
        public readonly float A, B, C, DA, DB, DC;

        /// <param name="low">位置 spot を挟む2つの番号。next、after は、近い方のとなりの2つ。</param>
        public Weights(float x, float spot, int zero, int count, int fold, float scale, float low, float high, float next, float after)
        {
            var cell = (int)spot;
            var index = low + (high - low) * (spot - cell);
            var sign = x < 0f && fold == 0 ? -1f : 1f;
            // 微分は、つなぎ目で飛ばないように、となりの区間との間もつなぐ。
            var share = XMath.Abs(spot - cell - 0.5f);
            var rate = ((high - low) * (1f - share) + (after - next) * share) * scale;
            var at = sign * index - 0.5f + zero;
            var middle = XMath.Clamp((int)(at + 0.5f), 1, count - 2);
            var t = at - middle;
            First = middle - 1;
            (A, B, C) = (0.5f * (0.5f - t) * (0.5f - t), 0.75f - t * t, 0.5f * (0.5f + t) * (0.5f + t));
            (DA, DB, DC) = ((t - 0.5f) * rate, -2f * t * rate, (t + 0.5f) * rate);
        }

        public static float Spot(float x, float scale) => XMath.Min(XMath.Abs(x) * scale, WarpedGrid.Steps - 1.001f);
        public static int Beside(float spot) => spot - (int)spot < 0.5f ? XMath.Max((int)spot - 1, 0) : XMath.Min((int)spot + 1, WarpedGrid.Steps - 2);

        public float Value(int i) => i == 0 ? A : i == 1 ? B : C;
        public float Slope(int i) => i == 0 ? DA : i == 1 ? DB : DC;
    }

    /// <summary>ためた時空の読み方。</summary>
    internal interface IWarpField
    {
        /// <summary>時刻の表の値。</summary>
        float Time(int i);
        /// <param name="young">時刻を挟む2つの写しのうち、新しい方の番号。</param>
        Motion Near(Float3 x, Float3 p, float time, int young, WarpData w);
    }

    /// <summary>デバイスに置いた値を読む。</summary>
    private readonly struct ViewField(ArrayView<float> places, ArrayView<float> times, ArrayView<float> values) : IWarpField
    {
        private readonly ArrayView<float> places = places, times = times, values = values;

        public float Time(int i) => times[i];

        private Weights Along(float x, int zero, int count, int fold, float scale, int table)
        {
            var spot = Weights.Spot(x, scale);
            var (cell, near) = (table + (int)spot, table + Weights.Beside(spot));
            return new(x, spot, zero, count, fold, scale, places[cell], places[cell + 1], places[near], places[near + 1]);
        }

        public Motion Near(Float3 x, Float3 p, float time, int young, WarpData w)
        {
            // 裏返した側は、位置と運動量を裏返して読む。裏返した側の微分は、位置と一緒に裏返る。
            var flip = new Float3(w.FoldX != 0 && x.X < 0f ? -1f : 1f, w.FoldY != 0 && x.Y < 0f ? -1f : 1f, w.FoldZ != 0 && x.Z < 0f ? -1f : 1f);
            (x, p) = (x.Times(flip), p.Times(flip));
            var scale = (WarpedGrid.Steps - 1) / (w.Reach * (float)WarpedSpace.Margin);
            var a = Along(x.X, w.FirstX, w.X, w.FoldX, scale, 0);
            var b = Along(x.Y, w.FirstY, w.Y, w.FoldY, scale, 0);
            var c = Along(x.Z, w.FirstZ, w.LastZ, w.FoldZ, scale, WarpedGrid.Steps);
            var old = XMath.Max(young - 1, 0);
            var late = young == old ? 1f : XMath.Clamp((time - times[old]) / (times[young] - times[old]), 0f, 1f);
            var (first, second) = ((int)times[w.Count + old] * w.Size, (int)times[w.Count + young] * w.Size);
            var (lapse, sx, sy, sz, gx, gy, gz) = (0f, 0f, 0f, 0f, 0f, 0f, 0f);
            var (ax, ay, az, qx, qy, qz, fx, fy, fz) = (0f, 0f, 0f, 0f, 0f, 0f, 0f, 0f, 0f);
            for (var k = 0; k < 3; k++)
                for (var j = 0; j < 3; j++)
                {
                    var (line, along, across) = (b.Value(j) * c.Value(k), b.Slope(j) * c.Value(k), b.Value(j) * c.Slope(k));
                    var row = (((c.First + k) * w.Y + b.First + j) * w.X + a.First) * WarpedFrame.Parts;
                    for (var i = 0; i < 3; i++)
                    {
                        var (m, n) = (first + row + i * WarpedFrame.Parts, second + row + i * WarpedFrame.Parts);
                        var (d, e) = (1f - late, late);
                        var l = values[m] * d + values[n] * e;
                        var (u, v, s) = (values[m + 1] * d + values[n + 1] * e, values[m + 2] * d + values[n + 2] * e, values[m + 3] * d + values[n + 3] * e);
                        float xx = values[m + 4] * d + values[n + 4] * e, xy = values[m + 5] * d + values[n + 5] * e, xz = values[m + 6] * d + values[n + 6] * e;
                        float yy = values[m + 7] * d + values[n + 7] * e, yz = values[m + 8] * d + values[n + 8] * e, zz = values[m + 9] * d + values[n + 9] * e;
                        var (hx, hy, hz) = (xx * p.X + xy * p.Y + xz * p.Z, xy * p.X + yy * p.Y + yz * p.Z, xz * p.X + yz * p.Y + zz * p.Z);
                        var (q, f) = (hx * p.X + hy * p.Y + hz * p.Z, u * p.X + v * p.Y + s * p.Z);
                        var (whole, dx, dy, dz) = (a.Value(i) * line, a.Slope(i) * line, a.Value(i) * along, a.Value(i) * across);
                        lapse += whole * l;
                        (sx, sy, sz) = (sx + whole * u, sy + whole * v, sz + whole * s);
                        (gx, gy, gz) = (gx + whole * hx, gy + whole * hy, gz + whole * hz);
                        (ax, ay, az) = (ax + dx * l, ay + dy * l, az + dz * l);
                        (qx, qy, qz) = (qx + dx * q, qy + dy * q, qz + dz * q);
                        (fx, fy, fz) = (fx + dx * f, fy + dy * f, fz + dz * f);
                    }
                }
            lapse += 1f;
            var raised = new Float3(p.X + gx, p.Y + gy, p.Z + gz);
            var energy = XMath.Sqrt(XMath.Max(Float3.Dot(raised, p), 1e-20f));
            var speed = raised * (lapse / energy) - new Float3(sx, sy, sz);
            var push = new Float3(ax, ay, az) * -energy - new Float3(qx, qy, qz) * (lapse / (2f * energy)) + new Float3(fx, fy, fz);
            return new(speed.Times(flip), push.Times(flip), lapse, energy, XMath.Sqrt(ax * ax + ay * ay + az * az));
        }
    }

    /// <summary>光の位置と運動量、時刻、時空を読む時の番号。Inside なら、格子の値を使う範囲の中。</summary>
    private readonly struct Light(Float3 x, Float3 p, float time, int young, int inside)
    {
        public readonly Float3 X = x, P = p;
        public readonly float Time = time;
        public readonly int Young = young, Inside = inside;
    }

    private static Motion Move<F>(Light at, Float3 x, Float3 p, float time, WarpData w, F field) where F : struct, IWarpField =>
        at.Inside != 0 ? field.Near(x, p, time, Back(at.Young, time, field), w) : Far(x, p, w);

    /// <summary>格子の範囲と遠くの時空の間を、渡る。</summary>
    /// <remarks>
    /// 遠くの時空はほぼ球なので、角運動量 x × p と、中心から見た向きは、座標の選び方によらない。
    /// 距離は、球の表面積が同じになるように選び、残る半径の向きの運動量は、遠くの人の時計で測った振動数が同じになるように決める。
    /// </remarks>
    private static Light Cross<F>(Light at, float whole, WarpData w, F field) where F : struct, IWarpField
    {
        var (size, growth) = (field.Time(2 * w.Count + at.Young), field.Time(3 * w.Count + at.Young));
        var r = at.X.Length();
        var n = at.X * (1f / r);
        float next;
        if (at.Inside != 0)
        {
            // 表面積から決まる半径 = r (1 + M / 2r)²。
            var wide = size + (r - w.Reach) * growth - w.Mass;
            next = 0.5f * (wide + XMath.Sqrt(wide * wide - w.Mass * w.Mass));
        }
        else
            next = w.Reach + (Size(r, w) - size) / growth;
        var radial = Float3.Dot(at.P, n);
        // 遠くの人の時計で測った振動数 = pace × H + drift × 半径の向きの運動量。
        var (pace, drift) = (field.Time(4 * w.Count + at.Young), field.Time(5 * w.Count + at.Young));
        if (at.Inside != 0)
            (whole, pace, drift) = (pace * whole + drift * radial, 1f, 0f);
        var side = (at.P - n * radial) * (r / next);
        var x = n * next;
        var over = new Light(x, side, at.Time, at.Young, 1 - at.Inside);
        // H は p について1次なので、dx/dt と p の内積に等しい。
        for (var i = 0; i < 5; i++)
        {
            var motion = Move(over, x, side + n * radial, at.Time, w, field);
            radial += (whole - pace * Float3.Dot(motion.Speed, side + n * radial) - drift * radial) / (pace * Float3.Dot(motion.Speed, n) + drift);
        }
        return new(x, side + n * radial, at.Time, at.Young, 1 - at.Inside);
    }

    private static float Size(float r, WarpData w) => (1f + w.Mass / (2f * r)) * (1f + w.Mass / (2f * r)) * r;

    /// <summary>画面の1点に届いた光を、過去へたどる。</summary>
    private static Float4 Trace<F>(float px, float py, CameraData camera, WarpData w, F field) where F : struct, IWarpField
    {
        var look = camera.Direction(px, py);
        // 中心を通る光が、時刻 0 に中心を通るように、カメラに届く時刻を選ぶ。
        var (start, far) = (w.ToSpace(look) * -1f, w.From.Length());
        var at = new Light(w.From, start, far, Back(w.Count - 1, far, field), far < w.Reach ? 1 : 0);
        var now = Move(at, at.X, start, far, w, field);
        if (now.Lapse < 0.3f)
            return new(look, 0f);
        at = new(at.X, start * (1f / now.Energy), far, at.Young, at.Inside);
        now = Move(at, at.X, at.P, far, w, field);
        var limit = XMath.Max(300f * w.Mass, 1.5f * w.Reach);
        for (var i = 0; i < most; i++)
        {
            var r = at.X.Length();
            var outward = Float3.Dot(at.X, now.Speed) < 0f;
            // 遠くの人の時計で測った振動数は、H と同じ。
            var whole = Float3.Dot(now.Speed, at.P);
            if (at.Inside == 0 && r > limit && outward)
                // さかのぼる向きに、星がある。
                return new(w.ToScene(now.Speed * -1f).Normalized(), camera.Shift(look) / whole);
            if (now.Energy > buried || now.Lapse < stopped)
                break;
            var edge = at.Inside != 0 ? r - w.Reach : field.Time(2 * w.Count + at.Young) - Size(r, w);
            // すれすれにかすめる光は、半径の向きの運動量が0に近く、決められない。少しずれた所まで、今の側の式のまま進む。
            var steep = XMath.Abs(Float3.Dot(at.X, at.P)) > 0.15f * r * at.P.Length();
            if (edge > 0f && steep && (at.Inside != 0) == outward)
            {
                at = Cross(at, whole, w, field);
                now = Move(at, at.X, at.P, at.Time, w, field);
                r = at.X.Length();
            }
            // 引かれる強さから決まる、曲がりの大きさの目安。渡る所を、大きく行き過ぎないようにする。
            var step = at.Inside == 0
                ? outward ? 0.25f * r : XMath.Min(0.2f * r, XMath.Max(r - w.Reach, 0.05f * w.Reach))
                : XMath.Min(XMath.Min(0.2f * r + 0.3f, XMath.Min(1.5f, 0.1f * w.Reach)), 0.15f / XMath.Sqrt(now.Pull + 1e-3f));
            var h = -step;
            var (x, p, middle) = (at.X, at.P, at.Time + 0.5f * h);
            var m2 = Move(at, x + now.Speed * (0.5f * h), p + now.Push * (0.5f * h), middle, w, field);
            var m3 = Move(at, x + m2.Speed * (0.5f * h), p + m2.Push * (0.5f * h), middle, w, field);
            var m4 = Move(at, x + m3.Speed * h, p + m3.Push * h, at.Time + h, w, field);
            at = new(x + (now.Speed + (m2.Speed + m3.Speed) * 2f + m4.Speed) * (h / 6f), p + (now.Push + (m2.Push + m3.Push) * 2f + m4.Push) * (h / 6f), at.Time + h, Back(at.Young, at.Time + h, field), at.Inside);
            now = Move(at, at.X, at.P, at.Time, w, field);
        }
        return new(look, 0f);
    }

    /// <summary>時刻 time を挟む2つの写しのうち、新しい方の番号。</summary>
    private static int Back<F>(int young, float time, F field) where F : struct, IWarpField
    {
        while (young > 1 && field.Time(young - 1) > time)
            young--;
        return young;
    }

    private static void Scout(Index1D index, CameraData camera, WarpData w, ArrayView<float> places, ArrayView<float> times, ArrayView<float> values, ArrayView<Float4> coarse) =>
        ScoutOne(index, camera, w, new ViewField(places, times, values), coarse);

    private static void ScoutOne<F>(int index, CameraData camera, WarpData w, F field, ArrayView<Float4> coarse) where F : struct, IWarpField
    {
        var (x, y) = camera.Center(0);
        coarse[index] = Trace(x + (index % w.Wide - 1) * gap, y + (index / w.Wide - 1) * gap, camera, w, field);
    }

    /// <summary>間隔を半分にする。</summary>
    private static void Refine(Index1D index, CameraData camera, WarpData w, WarpLevel level, ArrayView<float> places, ArrayView<float> times, ArrayView<float> values, ArrayView<Float4> coarse, ArrayView<Float4> fine) =>
        RefineOne(index, camera, w, level, new ViewField(places, times, values), coarse, fine);

    private static void RefineOne<F>(int index, CameraData camera, WarpData w, WarpLevel level, F field, ArrayView<Float4> coarse, ArrayView<Float4> fine) where F : struct, IWarpField
    {
        var (i, j) = ((index % level.Wide - 1) * level.Gap, (index / level.Wide - 1) * level.Gap);
        var (x, y) = camera.Center(0);
        fine[index] = At(i, j, x + i, y + j, 2 * level.Gap, level.From, camera, w, field, coarse);
    }

    private static void Paint(Index1D block, int size, CameraData camera, WarpData w, WarpLevel level, ArrayView<float> places, ArrayView<float> times, ArrayView<float> values, ArrayView<Float4> coarse, WarpSky sky, ArrayView<Float3> light) =>
        PaintSome(block, size, camera, w, level, new ViewField(places, times, values), coarse, sky, light);

    private static void PaintSome<F>(int block, int size, CameraData camera, WarpData w, WarpLevel level, F field, ArrayView<Float4> coarse, WarpSky sky, ArrayView<Float3> light) where F : struct, IWarpField
    {
        var end = XMath.Min((block + 1) * size, light.IntLength);
        for (var i = block * size; i < end; i++)
        {
            var (px, py) = camera.Center(i);
            var found = At(i % camera.Width, i / camera.Width, px, py, level.Gap, level.Wide, camera, w, field, coarse);
            light[i] = found.Shift > 0f ? Starlight.Seen(found.Way, camera.PixelSize, found.Shift, 0, sky.Tints, sky.Stars) : new Float3(0f, 0f, 0f);
        }
    }

    /// <summary>画素 (x, y) に届いた光。gap 画素おきの光線の間をつなぐか、新しくたどる。</summary>
    private static Float4 At<F>(int x, int y, float px, float py, int gap, int wide, CameraData camera, WarpData w, F field, ArrayView<Float4> coarse) where F : struct, IWarpField
    {
        // 画面の端の外の光線は、x や y が負になる。
        var (i, j) = ((x + gap) / gap, (y + gap) / gap);
        var (u, v) = (x + gap - i * gap, y + gap - j * gap);
        if (u == 0 && v == 0)
            return coarse[j * wide + i];
        var rows = (int)(coarse.Length / wide);
        if (i >= 1 && j >= 1 && i < wide - 2 && j < rows - 2)
        {
            var (found, ready) = Between(j * wide + i, wide, u / (float)gap, v / (float)gap, gap, camera.PixelSize, coarse);
            if (ready)
                return found;
        }
        return Trace(px, py, camera, w, field);
    }

    /// <summary>まわり4×4本の光線の間を、3次の式でつなぐ。つなぐと 0.3 画素よりずれそうな所と、影の縁では、false を返す。</summary>
    private static (Float4 Found, bool Ready) Between(int node, int wide, float u, float v, int gap, float pixel, ArrayView<Float4> coarse)
    {
        var none = new Float4(new Float3(0f, 0f, 1f), 0f);
        var (lit, about) = (0, 0);
        for (var j = -1; j < 3; j++)
            for (var i = -1; i < 3; i++)
            {
                var seen = coarse[node + i + j * wide].Shift > 0f ? 1 : 0;
                about += seen;
                if ((i | j) >= 0 && i < 2 && j < 2)
                    lit += seen;
            }
        // 2つの影の間には、細い光の筋が残る。すぐ近くに光がある所では、影の中も調べる。
        if (about == 0)
            return (none, true);
        if (lit < 4)
            return (none, false);
        var (a, b) = (new Cubic(u), new Cubic(v));
        var (way, tall0, tall1, tall2, tall3) = (new Float3(0f, 0f, 0f), new Float3(0f, 0f, 0f), new Float3(0f, 0f, 0f), new Float3(0f, 0f, 0f), new Float3(0f, 0f, 0f));
        var (shift, worst) = (0f, 0f);
        for (var j = 0; j < 4; j++)
        {
            var at = node + (j - 1) * wide - 1;
            var (p, q, r, s) = (coarse[at], coarse[at + 1], coarse[at + 2], coarse[at + 3]);
            if (p.Shift <= 0f || q.Shift <= 0f || r.Shift <= 0f || s.Shift <= 0f)
                return (none, false);
            worst = XMath.Max(worst, (s.Way - p.Way + (q.Way - r.Way) * 3f).LengthSquared());
            way += (p.Way * a.A + q.Way * a.B + r.Way * a.C + s.Way * a.D) * b.Of(j);
            shift += (p.Shift * a.A + q.Shift * a.B + r.Shift * a.C + s.Shift * a.D) * b.Of(j);
            var sign = j == 0 ? -1f : j == 1 ? 3f : j == 2 ? -3f : 1f;
            (tall0, tall1, tall2, tall3) = (tall0 + p.Way * sign, tall1 + q.Way * sign, tall2 + r.Way * sign, tall3 + s.Way * sign);
        }
        worst = XMath.Max(worst, XMath.Max(XMath.Max(tall0.LengthSquared(), tall1.LengthSquared()), XMath.Max(tall2.LengthSquared(), tall3.LengthSquared())));
        // 3回の差の 1/16 を、つないだ時のずれの目安にする。となりの画素と、見える向きが大きく違う所では、その分のずれも許す。
        var (across, along) = (coarse[node + 1].Way - coarse[node].Way, coarse[node + wide].Way - coarse[node].Way);
        var limit = 0.3f * 16f * XMath.Max(pixel, XMath.Sqrt(XMath.Min(across.LengthSquared(), along.LengthSquared())) / gap);
        return worst > limit * limit ? (none, false) : (new(way.Normalized(), shift), true);
    }

    /// <summary>等間隔の4点を通る3次の式の重み。真ん中の区間の、割合 t の所。</summary>
    private readonly struct Cubic(float t)
    {
        public readonly float A = -t * (t - 1f) * (t - 2f) / 6f, B = (t + 1f) * (t - 1f) * (t - 2f) / 2f, C = -(t + 1f) * t * (t - 2f) / 2f, D = (t + 1f) * t * (t - 1f) / 6f;
        public float Of(int i) => i == 0 ? A : i == 1 ? B : i == 2 ? C : D;
    }
}
