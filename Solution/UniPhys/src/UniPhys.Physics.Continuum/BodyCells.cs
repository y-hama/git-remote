using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>物体1つ分の格子の状態と、その領域の位置。</summary>
/// <param name="first">cells の中で、この物体の格子が始まる番号。</param>
internal sealed class BodyCells(GprState<float>[] cells, int first, (int X, int Y, int Z) low, (int X, int Y, int Z) size)
{
    /// <summary>格子の単位で表した点 p の速度と変形。近くに物体が無ければ null。</summary>
    public LocalMotion? At(Vector3D p)
    {
        for (var reach = 2; reach <= 3; reach++)
        {
            var (cx, cy, cz) = ((int)Math.Floor(p.X) - low.X, (int)Math.Floor(p.Y) - low.Y, (int)Math.Floor(p.Z) - low.Z);
            var fit = new MotionFit();
            var (yielded, weights) = (0.0, 0.0);
            for (var z = Math.Max(0, cz - reach); z <= Math.Min(size.Z - 1, cz + reach); z++)
            for (var y = Math.Max(0, cy - reach); y <= Math.Min(size.Y - 1, cy + reach); y++)
            for (var x = Math.Max(0, cx - reach); x <= Math.Min(size.X - 1, cx + reach); x++)
            {
                ref readonly var q = ref cells[first + (z * size.Y + y) * size.X + x];
                if (q.Mass <= 0)
                    continue;
                var d = new Vector3D(x + low.X + 0.5, y + low.Y + 0.5, z + low.Z + 0.5) - p;
                var each = 1.0 / q.Mass;
                var a = q.Distortion;
                // わずかしか物体の無い格子は、値の代表する位置が中心からずれているので、重みを小さくする。
                var weight = (double)q.Mass * q.Mass * Math.Exp(-Vector3D.Dot(d, d) / 2);
                (yielded, weights) = (yielded + q.Plastic * each * weight, weights + weight);
                fit.Add(d, weight, new Vector3D(q.Momentum.X, q.Momentum.Y, q.Momentum.Z) * each,
                    Matrix.Square(new(1 + a.M00 * each, a.M01 * each, a.M02 * each), 1) + Matrix.Square(new(a.M10 * each, 1 + a.M11 * each, a.M12 * each), 1)
                    + Matrix.Square(new(a.M20 * each, a.M21 * each, 1 + a.M22 * each), 1));
            }
            if (!fit.Empty)
                return fit.Result() with { Plastic = yielded / weights };
        }
        return null;
    }
}
