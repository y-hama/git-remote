using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Backends.PTX;
using ILGPU.IR;
using ILGPU.IR.Intrinsics;
using ILGPU.IR.Values;

namespace UniPhys.Compute;

/// <summary>CUDA のカーネルの三角関数を、多項式（Cephes の係数、誤差は FP32 の数ビット）にする。</summary>
/// <remarks>
/// ILGPU の <c>XMath.Sin</c>・<c>Cos</c>・<c>Atan2</c> などは、CUDA では CORDIC の反復（1回で数十回の関数呼び出し）になり、
/// 光線ごとに呼ぶと計算の時間の多くを占める。CPU のカーネルは .NET の関数のままで、結果は変わらない。
/// </remarks>
public static class Trig
{
    /// <summary>この builder で作る context の CUDA のカーネルでは、FP32 の <c>XMath</c> と <c>MathF</c> の三角関数が <see cref="Polynomial"/> になる。</summary>
    /// <remarks><c>EnableAlgorithms</c> の後に呼ぶ（同じ計算の登録は、後のものが使われる）。</remarks>
    public static void Register(Context.Builder builder)
    {
        var manager = builder.GetIntrinsicManager();
        foreach (var (kind, name) in new[] { (UnaryArithmeticKind.SinF, "Sin"), (UnaryArithmeticKind.CosF, "Cos"), (UnaryArithmeticKind.TanF, "Tan"), (UnaryArithmeticKind.AtanF, "Atan"), (UnaryArithmeticKind.AcosF, "Acos") })
            manager.RegisterUnaryArithmetic(kind, BasicValueType.Float32, Make(name));
        manager.RegisterBinaryArithmetic(BinaryArithmeticKind.Atan2F, BasicValueType.Float32, Make("Atan2"));

        static PTXIntrinsic Make(string name) => new(typeof(Polynomial), name, IntrinsicImplementationMode.Redirect);
    }

    /// <summary>GPU で使う式。CPU からも呼べる（テスト用）。</summary>
    public static class Polynomial
    {
        /// <summary>角 x [rad] の正弦と余弦。|x| が数千までを想定する。</summary>
        public static (float Sin, float Cos) SinCos(float x)
        {
            // x = k·π/2 + r（|r| ≤ π/4）。π/2 を3つに分けて引き、桁落ちを防ぐ。
            var k = (int)(x * (2f / XMath.PI) + (x < 0f ? -0.5f : 0.5f));
            var r = x - k * 1.5703125f - k * 4.837512969970703e-4f - k * 7.549789948768648e-8f;
            var z = r * r;
            var s = ((-1.9515295891e-4f * z + 8.3321608736e-3f) * z - 1.6666654611e-1f) * z * r + r;
            var c = ((2.443315711809948e-5f * z - 1.388731625493765e-3f) * z + 4.166664568298827e-2f) * z * z - 0.5f * z + 1f;
            var (a, b) = (k & 1) == 0 ? (s, c) : (c, s);
            return ((k & 2) == 0 ? a : -a, (k + 1 & 2) == 0 ? b : -b);
        }

        public static float Sin(float x) => SinCos(x).Sin;
        public static float Cos(float x) => SinCos(x).Cos;

        public static float Tan(float x)
        {
            var (s, c) = SinCos(x);
            return s / c;
        }

        /// <summary>向き (x, y) の方位角（−π〜π）。両方 0 なら 0。</summary>
        public static float Atan2(float y, float x)
        {
            var (ax, ay) = (XMath.Abs(x), XMath.Abs(y));
            var large = XMath.Max(ax, ay);
            if (large == 0f)
                return 0f;
            // 0〜45° に畳んでから、さらに 22.5° で分ける。
            var t = XMath.Min(ax, ay) / large;
            var upper = t > 0.41421356f;
            var u = upper ? (t - 1f) / (t + 1f) : t;
            var z = u * u;
            var a = (((8.05374449538e-2f * z - 1.38776856032e-1f) * z + 1.99777106478e-1f) * z - 3.33329491539e-1f) * z * u + u;
            if (upper)
                a += XMath.PI / 4f;
            if (ay > ax)
                a = XMath.PI / 2f - a;
            if (x < 0f)
                a = XMath.PI - a;
            return y < 0f ? -a : a;
        }

        public static float Atan(float x) => Atan2(x, 1f);

        /// <summary>余弦が x の角（0〜π）。</summary>
        public static float Acos(float x) => Atan2(XMath.Sqrt(XMath.Max(0f, (1f - x) * (1f + x))), x);
    }
}
