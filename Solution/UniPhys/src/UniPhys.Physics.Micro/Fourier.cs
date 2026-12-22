using System.Numerics;
using ILGPU;
using ILGPU.Runtime;

namespace UniPhys.Physics.Micro;

/// <summary>3次元の格子の上の値を、軸ごとに高速フーリエ変換する。格子の数は軸ごとに2の累乗。大きさの調整（1/個数）はしない。</summary>
public sealed class Fourier : IDisposable
{
    private readonly int[] lengths;
    private readonly MemoryBuffer1D<Wave, Stride1D.Dense> spare, twiddles;
    private readonly Action<Index1D, Line, ArrayView<Wave>, ArrayView<Wave>, ArrayView<Wave>> transform;

    /// <param name="sets">続けて並んだ、同じ大きさの格子の数。</param>
    public Fourier(Accelerator accelerator, int x, int y, int z, int sets = 1)
    {
        lengths = [x, y, z];
        if (lengths.Any(n => !BitOperations.IsPow2(n)))
            throw new ArgumentException("格子の数は2の累乗にする。");
        spare = accelerator.Allocate1D<Wave>((long)x * y * z * sets);
        // 長さ longest の変換で使う回転の角度 −2πi/longest ごとの、せん断の係数。短い軸では飛び飛びに使う。90° を超える分は、90° 戻してから表す。
        var longest = lengths.Max();
        twiddles = accelerator.Allocate1D([.. Enumerable.Range(0, Math.Max(1, longest / 2)).Select(i =>
        {
            var angle = -2 * Math.PI * (4 * i > longest ? i - longest / 4 : i) / longest;
            return new Wave((float)-Math.Tan(angle / 2), (float)Math.Sin(angle));
        })]);
        transform = accelerator.LoadAutoGroupedStreamKernel<Index1D, Line, ArrayView<Wave>, ArrayView<Wave>, ArrayView<Wave>>(Transform);
    }

    /// <param name="axes">変換する軸。0 が X、1 が Y、2 が Z。</param>
    public void Apply(ArrayView<Wave> values, bool inverse, params int[] axes)
    {
        foreach (var axis in axes)
        {
            var (length, stride) = (lengths[axis], axis == 0 ? 1 : axis == 1 ? lengths[0] : lengths[0] * lengths[1]);
            if (length > 1)
                transform(values.IntLength / length, new() { Length = length, Stride = stride, Inverse = inverse ? 1 : 0 }, values, spare.View, twiddles.View);
        }
    }

    public void Dispose()
    {
        spare.Dispose();
        twiddles.Dispose();
    }

    /// <summary>1本の並びの高速フーリエ変換（Stockham の方法。並べ替えが要らない）。逆変換の 1/N は Move でかける。</summary>
    private static void Transform(Index1D line, Line s, ArrayView<Wave> wave, ArrayView<Wave> spare, ArrayView<Wave> twiddles)
    {
        int first = s.Stride == 1 ? line * s.Length : line / s.Stride * (s.Stride * s.Length) + line % s.Stride;
        var (quarter, step) = (twiddles.IntLength / 2, twiddles.IntLength * 2 / s.Length);
        var sign = s.Inverse != 0 ? -1f : 1f;
        var forth = true;
        var half = s.Length / 2;
        for (var done = 1; done < s.Length; done *= 2)
        {
            // done 個ずつの変換を2つ合わせ、2倍の長さの変換にする。
            for (var j = 0; j < half; j++)
            {
                var k = j & (done - 1);
                var angle = k * (half / done) * step;
                var a = forth ? wave[first + j * s.Stride] : spare[first + j * s.Stride];
                var b = Rotated(forth ? wave[first + (j + half) * s.Stride] : spare[first + (j + half) * s.Stride], twiddles[angle], sign);
                if (angle > quarter)
                    b = new(sign * b.Im, -sign * b.Re);
                var to = (j - k) * 2 + k;
                if (forth)
                    (spare[first + to * s.Stride], spare[first + (to + done) * s.Stride]) = (a + b, a - b);
                else
                    (wave[first + to * s.Stride], wave[first + (to + done) * s.Stride]) = (a + b, a - b);
            }
            forth = !forth;
        }
        if (!forth)
            for (var j = 0; j < s.Length; j++)
                wave[first + j * s.Stride] = spare[first + j * s.Stride];
    }

    /// <summary>複素数を回す。x、y、x の順に、もう片方の定数倍を足す（せん断を3回）。</summary>
    /// <remarks>
    /// 丸めた cos と sin をかけると、cos² + sin² が 1 からわずかに外れ、同じ因子を毎回使うので誤差がたまる（波の大きさが1ステップで 2e-7 ずつ減った）。
    /// せん断は、係数を丸めても面積を変えないので、大きさの誤差がたまらない。
    /// </remarks>
    private static Wave Rotated(Wave w, Wave shear, float sign)
    {
        w.Re += sign * shear.Re * w.Im;
        w.Im += sign * shear.Im * w.Re;
        w.Re += sign * shear.Re * w.Im;
        return w;
    }

    public struct Line
    {
        public int Length, Stride, Inverse;
    }
}

/// <summary>複素数。</summary>
public struct Wave(float re, float im)
{
    public float Re = re, Im = im;

    public static Wave operator +(Wave a, Wave b) => new(a.Re + b.Re, a.Im + b.Im);
    public static Wave operator -(Wave a, Wave b) => new(a.Re - b.Re, a.Im - b.Im);
    public static Wave operator *(Wave a, Wave b) => new(a.Re * b.Re - a.Im * b.Im, a.Re * b.Im + a.Im * b.Re);
    public static Wave From(Complex c) => new((float)c.Real, (float)c.Imaginary);
}
