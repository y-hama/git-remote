using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>物体1つ分の格子の状態と、その領域の位置。</summary>
/// <param name="first">cells の中で、この物体の格子が始まる番号。</param>
internal sealed class BodyCells(GprState<float>[] cells, int first, (int X, int Y, int Z) low, (int X, int Y, int Z) size)
{
    /// <summary>格子の単位で表した点 p の速度と変形。近くに物体が無ければ null。</summary>
    /// <remarks>
    /// 速度は、周りの格子の値に1次式を当てはめて求める。表面では片側にしか物体が無く、平均するだけだと内側の速度に偏り、回る物体の表面が遅れるため。
    /// </remarks>
    public LocalMotion? At(Vector3D p)
    {
        for (var reach = 2; reach <= 3; reach++)
        {
            var (cx, cy, cz) = ((int)Math.Floor(p.X) - low.X, (int)Math.Floor(p.Y) - low.Y, (int)Math.Floor(p.Z) - low.Z);
            var (weight, middle, velocity) = (0.0, Vector3D.Zero, Vector3D.Zero);
            var (square, metric) = (new Matrix(), new Matrix());
            var (gx, gy, gz) = (Vector3D.Zero, Vector3D.Zero, Vector3D.Zero);
            for (var z = Math.Max(0, cz - reach); z <= Math.Min(size.Z - 1, cz + reach); z++)
            for (var y = Math.Max(0, cy - reach); y <= Math.Min(size.Y - 1, cy + reach); y++)
            for (var x = Math.Max(0, cx - reach); x <= Math.Min(size.X - 1, cx + reach); x++)
            {
                ref readonly var q = ref cells[first + (z * size.Y + y) * size.X + x];
                if (q.Mass <= 0)
                    continue;
                var d = new Vector3D(x + low.X + 0.5, y + low.Y + 0.5, z + low.Z + 0.5) - p;
                // わずかしか物体の無い格子は、値の代表する位置が中心からずれているので、重みを小さくする。
                var w = (double)q.Mass * q.Mass * Math.Exp(-Vector3D.Dot(d, d) / 2);
                var each = 1.0 / q.Mass;
                var v = new Vector3D(q.Momentum.X, q.Momentum.Y, q.Momentum.Z) * each;
                weight += w;
                middle += d * w;
                velocity += v * w;
                square += Matrix.Square(d, w);
                (gx, gy, gz) = (gx + d * (v.X * w), gy + d * (v.Y * w), gz + d * (v.Z * w));
                var a = q.Distortion;
                metric += Matrix.Square(new Vector3D(1 + a.M00 * each, a.M01 * each, a.M02 * each), w)
                    + Matrix.Square(new Vector3D(a.M10 * each, 1 + a.M11 * each, a.M12 * each), w)
                    + Matrix.Square(new Vector3D(a.M20 * each, a.M21 * each, 1 + a.M22 * each), w);
            }
            if (weight == 0)
                continue;
            var s = 1 / weight;
            (middle, velocity) = (middle * s, velocity * s);
            // 広がりの無い方向の傾きは 0 に近づける。
            const double ridge = 1e-3;
            var spread = square * s + Matrix.Square(middle, -1) + new Matrix(ridge, ridge, ridge, 0, 0, 0);
            // 当てはめた1次式の、点 p での値。
            var share = spread.Inverse() * middle;
            return new(new(velocity.X - Vector3D.Dot(gx * s - middle * velocity.X, share), velocity.Y - Vector3D.Dot(gy * s - middle * velocity.Y, share),
                velocity.Z - Vector3D.Dot(gz * s - middle * velocity.Z, share)), metric * s);
        }
        return null;
    }
}
