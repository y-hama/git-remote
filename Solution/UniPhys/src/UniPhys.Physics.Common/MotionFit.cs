using UniPhys.Core;

namespace UniPhys.Physics;

/// <summary>ある点の速度と変形を、周りの格子や粒子の値から求める。</summary>
/// <remarks>
/// 速度は、周りの値に1次式を当てはめて求める。表面では片側にしか物体が無く、平均するだけだと内側の速度に偏り、回る物体の表面が遅れるため。
/// </remarks>
public struct MotionFit
{
    private double weight;
    private Vector3D middle, velocity, x, y, z;
    private Matrix square, metric;

    public readonly bool Empty => weight == 0;

    /// <param name="d">求める点から見た、値の位置。</param>
    /// <param name="w">重み。</param>
    /// <param name="v">速度。</param>
    /// <param name="g">変形していない時の長さを決める行列 AᵀA。</param>
    public void Add(Vector3D d, double w, Vector3D v, Matrix g)
    {
        weight += w;
        middle += d * w;
        velocity += v * w;
        square += Matrix.Square(d, w);
        metric += g * w;
        (x, y, z) = (x + d * (v.X * w), y + d * (v.Y * w), z + d * (v.Z * w));
    }

    /// <summary>当てはめた1次式の、求める点での値。</summary>
    public readonly LocalMotion Result()
    {
        var s = 1 / weight;
        var (m, v) = (middle * s, velocity * s);
        // 広がりの無い方向の傾きは 0 に近づける。
        const double ridge = 1e-3;
        var spread = square * s + Matrix.Square(m, -1) + new Matrix(ridge, ridge, ridge, 0, 0, 0);
        var share = spread.Inverse() * m;
        return new(new(v.X - Vector3D.Dot(x * s - m * v.X, share), v.Y - Vector3D.Dot(y * s - m * v.Y, share), v.Z - Vector3D.Dot(z * s - m * v.Z, share)), metric * s);
    }
}
