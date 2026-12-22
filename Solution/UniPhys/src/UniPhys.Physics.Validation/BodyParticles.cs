using UniPhys.Core;

namespace UniPhys.Physics.Validation;

/// <summary>物体1つ分の粒子を、位置で引けるようにしたもの。</summary>
internal sealed class BodyParticles
{
    private readonly Dictionary<(int, int, int), List<(Vector3D Position, double Fill, LocalMotion Motion)>> cells = [];

    /// <param name="origin">粒子の位置の原点。格子の番号で表す。</param>
    public BodyParticles(IEnumerable<MpmParticle<float>> particles, (int X, int Y, int Z) origin)
    {
        foreach (var q in particles)
        {
            var p = new Vector3D(q.Position.X + (double)origin.X, q.Position.Y + (double)origin.Y, q.Position.Z + (double)origin.Z);
            if (!p.IsFinite)
                continue;
            var f = q.Displacement;
            // 変形勾配 F の逆が、GPR の A にあたる。AᵀA = (F Fᵀ)⁻¹。
            var stretched = Matrix.Square(new(1 + (double)f.M00, f.M10, f.M20), 1) + Matrix.Square(new(f.M01, 1 + (double)f.M11, f.M21), 1) + Matrix.Square(new(f.M02, f.M12, 1 + (double)f.M22), 1);
            var key = Cell(p);
            if (!cells.TryGetValue(key, out var list))
                cells.Add(key, list = new(8));
            list.Add((p, q.Fill, new(new(q.Velocity.X, q.Velocity.Y, q.Velocity.Z), stretched.Inverse())));
        }
    }

    private static (int X, int Y, int Z) Cell(Vector3D p) => ((int)Math.Floor(p.X), (int)Math.Floor(p.Y), (int)Math.Floor(p.Z));

    /// <summary>格子の単位で表した点 p の速度と変形。近くに粒子が無ければ null。</summary>
    public LocalMotion? At(Vector3D p)
    {
        var (cx, cy, cz) = Cell(p);
        for (var reach = 1; reach <= 3; reach++)
        {
            var fit = new MotionFit();
            for (var z = cz - reach; z <= cz + reach; z++)
            for (var y = cy - reach; y <= cy + reach; y++)
            for (var x = cx - reach; x <= cx + reach; x++)
                if (cells.TryGetValue((x, y, z), out var list))
                    foreach (var (at, fill, motion) in list)
                    {
                        var d = at - p;
                        fit.Add(d, fill * Math.Exp(-2 * Vector3D.Dot(d, d)), motion.Velocity, motion.Metric);
                    }
            if (!fit.Empty)
                return fit.Result();
        }
        return null;
    }
}
