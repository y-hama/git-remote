using ILGPU;
using ILGPU.Algorithms;

namespace UniPhys.Rendering;

/// <summary>
/// 厚みのある降着円盤の中を、光が通り抜ける計算。光の道すじに沿って細かく区切り、それぞれの場所のガスが出す光と、奥から来る光が吸われる分を足す（放射輸送の式）。
/// </summary>
/// <remarks>
/// 厚みは、光の圧力が重力を支える円盤の式で決まる。上下の密度は、つり合いの式どおり中心から離れるほど薄い。
/// 乱れは、磁場による乱れの計算で知られている性質（密度の対数が正規分布に近い、回転に引きずられて傾いた筋になる、数回まわる間に入れ替わる）に合わせた乱数で作る。
/// </remarks>
public static class DiskGas
{
    /// <summary>上下に調べる範囲 ÷ 厚み。</summary>
    private const float reach = 3f;
    /// <summary>むらが入れ替わるまでの時間 [GM/c³]。</summary>
    private const float Life = 60f;
    /// <summary>Noise − 0.5 の大きさの平均。乱れの平均を 0 にするために引く。</summary>
    private const float Mean = 0.1515f;
    /// <summary>1回の区切りの長さ ÷ 厚み。区切りの位置は画素ごとにずらすので、止まっている間に重ね描きすると、区切りの跡は消える。</summary>
    private const float stride = 0.45f;
    /// <summary>中心の光のうち、円盤の表面をかすめる向きに届いて散らされる割合の目安。</summary>
    private const float scattered = 0.2f;

    /// <summary>厚み（密度が中心の e^(−1/2) 倍になる高さ）。長さは質量を1とする。</summary>
    private static float Height(float r, float inner, float full) => full * XMath.Max(1f - XMath.Sqrt(inner / r), 0.04f);

    /// <summary>光線の1歩の間に、円盤のガスの中を通る分を足す。</summary>
    /// <param name="turn">光の、回転軸のまわりの角運動量。</param>
    /// <param name="arriving">カメラの動きによる振動数の倍率。</param>
    /// <param name="begin">カメラの所の、時刻の差。</param>
    /// <param name="jitter">区切りの位置をずらす割合（0〜1）。</param>
    public static DiskLight Through(DiskLight sum, KerrRay a, KerrRay b, float step, float turn, float arriving, float begin, float jitter, CameraData camera, KerrData hole, ArrayView<float> table)
    {
        var m = hole.Mass;
        var most = reach * hole.DiskHeight * m;
        var (low, high) = (XMath.Min(a.X.Z, b.X.Z), XMath.Max(a.X.Z, b.X.Z));
        if (low > most || high < -most || XMath.Min(a.Radius, b.Radius) > hole.DiskOuter || XMath.Max(a.Radius, b.Radius) < hole.DiskInner)
            return sum;
        var (u, v) = (KerrRay.Velocity(a, hole) * step, KerrRay.Velocity(b, hole) * step);
        // 円盤のある高さを通る間だけを調べる。
        var (from, to) = (0f, 1f);
        var rise = b.X.Z - a.X.Z;
        if (XMath.Abs(rise) > 1e-6f * m)
        {
            var (s, t) = ((-most - a.X.Z) / rise, (most - a.X.Z) / rise);
            // 曲がっている分の余裕を取る。
            (from, to) = (XMath.Max(XMath.Min(s, t) - 0.05f, 0f), XMath.Min(XMath.Max(s, t) + 0.05f, 1f));
        }
        if (!(to > from))
            return sum;
        var length = (b.X - a.X).Length() * (to - from);
        var middle = XMath.Max((a.Radius + b.Radius) * 0.5f, hole.DiskInner);
        var count = (int)XMath.Clamp(length / (stride * Height(middle / m, hole.DiskInner / m, hole.DiskHeight) * m) + 1f, 2f, 64f);
        var part = (to - from) / count;
        var way = length / count;
        for (var k = 0; k < count && sum.Left > 0.004f; k++)
        {
            var s = from + (k + jitter) * part;
            var t = 1f - s;
            var x = a.X * (t * t * (1f + 2f * s)) + b.X * (s * s * (3f - 2f * s)) + u * (s * t * t) - v * (s * s * t);
            sum = Pass(sum, x, way, a.Time + (b.Time - a.Time) * s, turn, arriving, begin, camera, hole, table);
        }
        return sum;
    }

    /// <summary>1つの区切りのガスが出す光を足し、奥の光を遮る。</summary>
    private static DiskLight Pass(DiskLight sum, Float3 x, float way, float past, float turn, float arriving, float begin, CameraData camera, KerrData hole, ArrayView<float> table)
    {
        var m = hole.Mass;
        var spin = -hole.Spin / m;
        var radius = KerrRay.RadiusAt(x, hole.Spin);
        if (radius <= hole.DiskInner || radius >= hole.DiskOuter)
            return sum;
        var r = radius / m;
        var height = Height(r, hole.DiskInner / m, hole.DiskHeight);
        var up = x.Z / (m * height);
        if (XMath.Abs(up) > reach)
            return sum;
        var place = KerrRay.ToWorld(x, radius, hole);
        var spent = past - (KerrRay.Lag(radius, hole) - begin);
        var slow = 1f / (r * XMath.Sqrt(r));
        var rate = 1f / (1f / slow + spin);
        var layer = XMath.Exp(-0.5f * up * up);
        var usual = hole.DiskDepth * 0.39894f / height * layer * way / m;
        // 画像への効き目が小さい所（手前に隠れた所、薄い所）では、細かい渦を省く。
        var worth = sum.Left * XMath.Min(4f * usual, 1f);
        var octaves = worth > 0.3f ? 8 : worth > 0.1f ? 6 : worth > 0.03f ? 4 : 3;
        var thickness = Uneven(r, XMath.Atan2(place.Y, place.X), up, rate, hole.Age - spent / m, spent * camera.PixelSize / m, octaves, hole);
        var depth = usual * thickness;
        if (depth < 1e-5f)
            return sum;
        // 上の面までの光学的な厚さ。深い所ほど熱い（灰色大気の式）。
        var above = hole.DiskDepth * 0.5f * XMath.Exp(-0.72f * XMath.Abs(up) - 0.42f * up * up) * XMath.Min(thickness, 4f);
        var warm = XMath.Exp(0.25f * XMath.Log(0.75f * (XMath.Min(above, 12f) + 0.6667f)));
        var time = (1f + spin * slow) / XMath.Sqrt(1f - 3f / r + 2f * spin * slow);
        var factor = arriving / (time * (hole.Energy + rate * turn / m));
        if (hole.DiskShift < 1f)
            factor = XMath.Exp(XMath.Log(factor) * hole.DiskShift);
        var spot = XMath.Log(radius / hole.DiskInner) / XMath.Log(hole.DiskOuter / hole.DiskInner) * (KerrRay.DiskSize - 1);
        var cell = XMath.Clamp((int)spot, 0, KerrRay.DiskSize - 2);
        var share = XMath.Clamp(spot - cell, 0f, 1f);
        var heat = (table[hole.DiskFirst + cell] * (1f - share) + table[hole.DiskFirst + cell + 1] * share) * warm * factor;
        var pass = XMath.Exp(-depth);
        var glow = heat > 1e-3f ? DopplerTable.Tinted(hole.ShiftFirst, heat, heat, new(hole.Exposure, hole.Exposure, hole.Exposure), table) : new(0f, 0f, 0f);
        // 中心のまぶしい所から来る光が、ガスの中の電子に散らされる分。手前の濃いガスの陰では暗い。
        var weight = sum.Left * (1f - pass);
        if (weight > 0.01f)
        {
            var inward = r - 0.9f * height;
            var shade = hole.DiskDepth * 0.39894f * XMath.Exp(-0.5f * up * up * 1.1f) * Uneven(inward, XMath.Atan2(place.Y, place.X), up * 1.05f, 1f / (inward * XMath.Sqrt(inward) + spin), hole.Age - spent / m, spent * camera.PixelSize / m, 3, hole);
            var near = 1.6f * hole.DiskInner / m;
            var lit = scattered * near * near / (r * r + near * near) * XMath.Exp(-0.35f * shade);
            glow += DopplerTable.Tinted(hole.ShiftFirst, factor * hole.DiskHot, factor * hole.DiskHot, new(hole.Exposure, hole.Exposure, hole.Exposure), table) * lit;
        }
        return new(sum.Light + glow * weight, sum.Left * pass, sum.Sheets + 1);
    }

    /// <summary>乱れによる密度の倍率。平均はおよそ1。</summary>
    private static float Uneven(float r, float angle, float up, float rate, float time, float pixel, int octaves, KerrData hole)
    {
        if (hole.DiskDetail <= 0f)
            return 1f;
        var depth = XMath.Log(r);
        var (sum, square, spreads) = (0f, 0f, 0f);
        for (var layer = 0; layer < 2; layer++)
        {
            var phase = time / Life + layer * 0.5f + DiskPattern.Seeds + 1;
            var turn = XMath.Floor(phase);
            var age = phase - turn;
            var weight = 1f - XMath.Abs(2f * age - 1f);
            if (weight >= 0.02f)
            {
                var spun = rate * (age + 0.25f) * Life;
                var (bump, power) = Turbulence(depth, (angle - spun) / (2f * XMath.PI), up, 1.5f * spun / (2f * XMath.PI), pixel / r, octaves, ((int)turn % DiskPattern.Seeds) * 2 + layer);
                sum += weight * bump;
                spreads += weight * weight * power;
                square += weight * weight;
            }
        }
        // 2つのむらが入れ替わる間も、むらの強さと平均の濃さが変わらないようにする。
        square = XMath.Max(square, 1e-6f);
        var bumps = sum / XMath.Sqrt(square);
        // 外の縁では、濃い所だけが残って、ちぎれるように終わる。
        var edge = XMath.Clamp((r - 0.55f * hole.DiskOuter / hole.Mass) / (0.45f * hole.DiskOuter / hole.Mass), 0f, 1f);
        var spread = 6f * hole.DiskDetail;
        return XMath.Exp(spread * bumps - 0.5f * spread * spread * spreads / square - 5f * edge * edge);
    }

    /// <summary>平均 0 の乱れと、その分散。大きな渦が小さな渦を運ぶので、座標そのものも、大きな乱れでゆがめる。</summary>
    private static (float Value, float Power) Turbulence(float depth, float around, float up, float shear, float width, int octaves, int seed)
    {
        var bend = Noise(depth * 5f, around * 4f, up * 0.4f, 4, seed * 16 + 9) - 0.5f;
        depth += 0.10f * bend;
        around += 0.05f * (Noise(depth * 6f + 3.7f, around * 5f, up * 0.4f, 5, seed * 16 + 10) - 0.5f);
        var (sum, size, power) = (0f, 1f, 0f);
        var (rings, spokes, tall) = (5f, 3, 0.55f);
        var fine = 1f;
        // 画素より細かい渦は足さない。
        for (var octave = 0; octave < octaves && fine > 0f; octave++)
        {
            fine = XMath.Clamp(1.8f - (rings + spokes * shear) * width * 1.1f, 0f, 1f);
            var n = Noise(depth * rings, around * spokes, up * tall, spokes, seed * 16 + octave) - 0.5f;
            // 小さな渦では、磁場に沿った細い筋にする。
            sum += size * fine * (octave < 2 ? 2f * n : 4f * (Mean - XMath.Abs(n)));
            power += size * size * fine * fine * (octave < 2 ? 0.137f : 0.180f);
            size *= 0.72f;
            rings *= 2.03f;
            spokes *= 2;
            tall *= 1.7f;
        }
        return (sum * 0.55f, power * 0.55f * 0.55f);
    }

    /// <summary>格子の点に置いた乱数を、滑らかにつないだもの。y は period ごとに同じ値に戻る。</summary>
    internal static float Noise(float x, float y, float z, int period, int seed)
    {
        var (fx, fy, fz) = (XMath.Floor(x), XMath.Floor(y), XMath.Floor(z));
        var (i, j, k) = ((int)fx, (int)fy, (int)fz);
        var (u, v, w) = (x - fx, y - fy, z - fz);
        (u, v, w) = (u * u * (3f - 2f * u), v * v * (3f - 2f * v), w * w * (3f - 2f * w));
        var (j0, j1) = (((j % period) + period) % period, (((j + 1) % period) + period) % period);
        var sum = 0f;
        for (var n = 0; n < 2; n++)
        {
            var layer = (k + n) * 8192 + seed;
            sum += (n == 0 ? 1f - w : w) * ((DiskPattern.Dice(i, j0, layer) * (1f - u) + DiskPattern.Dice(i + 1, j0, layer) * u) * (1f - v) + (DiskPattern.Dice(i, j1, layer) * (1f - u) + DiskPattern.Dice(i + 1, j1, layer) * u) * v);
        }
        return sum;
    }
}
