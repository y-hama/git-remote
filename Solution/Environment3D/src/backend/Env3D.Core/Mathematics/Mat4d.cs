namespace Env3D.Core.Mathematics;

/// <summary>4×4 行列 (倍精度)。計量テンソル (添字 0=t, 1..3=x,y,z) と変換行列に使う。</summary>
public sealed class Mat4d
{
    private readonly double[] _m = new double[16];

    public double this[int r, int c] { get => _m[r * 4 + c]; set => _m[r * 4 + c] = value; }

    public static Mat4d Identity() { var m = new Mat4d(); for (int i = 0; i < 4; i++) m[i, i] = 1; return m; }

    /// <summary>ミンコフスキー計量 diag(-1, 1, 1, 1)。</summary>
    public static Mat4d Minkowski() { var m = Identity(); m[0, 0] = -1; return m; }

    /// <summary>二次形式 a^μ M_μν b^ν。</summary>
    public double Contract(Vec4d a, Vec4d b)
    {
        double s = 0;
        for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) s += a[i] * this[i, j] * b[j];
        return s;
    }

    public static Mat4d operator *(Mat4d a, Mat4d b)
    {
        var m = new Mat4d();
        for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) { double s = 0; for (int k = 0; k < 4; k++) s += a[i, k] * b[k, j]; m[i, j] = s; }
        return m;
    }
}
