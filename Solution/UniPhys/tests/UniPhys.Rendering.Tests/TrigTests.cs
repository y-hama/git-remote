using UniPhys.Compute;

namespace UniPhys.Rendering.Tests;

public class TrigTests
{
    /// <summary>描画の三角関数は、倍精度の値と FP32 の数ビットの差に収まる。</summary>
    [Fact]
    public void Matches_double_precision()
    {
        var (sines, angles, inverse) = (0.0, 0.0, 0.0);
        for (var i = -200000; i <= 200000; i++)
        {
            var x = i * 1e-4f;
            var (s, c) = Trig.Polynomial.SinCos(x);
            sines = Math.Max(sines, Math.Max(Math.Abs(s - Math.Sin(x)), Math.Abs(c - Math.Cos(x))));
            var (a, b) = (MathF.Sin(i * 0.013f) * (1 + i % 7), MathF.Cos(i * 0.0071f) * (1 + i % 5));
            if (a != 0f || b != 0f)
                angles = Math.Max(angles, Math.Abs(Math.IEEERemainder(Trig.Polynomial.Atan2(a, b) - Math.Atan2(a, b), 2 * Math.PI)));
            angles = Math.Max(angles, Math.Abs(Trig.Polynomial.Atan(x) - Math.Atan(x)));
            var t = i * 5e-6f;
            inverse = Math.Max(inverse, Math.Abs(Trig.Polynomial.Acos(t) - Math.Acos(t)));
        }
        Assert.True(sines < 5e-7 && angles < 1e-6 && inverse < 1e-6, $"{sines} {angles} {inverse}");
        Assert.Equal(0f, Trig.Polynomial.Atan2(0f, 0f));
    }
}
