using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>
/// たくさんの世界で使う、式で表した水。水は止まっていて、水面は平らとする。
/// 体が押しのけても水は動かず、周りの流れ、ほかの体が作る乱れ、波は入らない。
/// </summary>
/// <param name="Low">水のある直方体の角。</param>
/// <param name="High">反対の角。Z が水面の高さ。</param>
/// <param name="Density">水の密度 [kg/m³]。</param>
public sealed record BatchWater(Vector3D Low, Vector3D High, double Density)
{
    /// <summary>付加質量の係数。体を加速する時は、押しのける水の重さのこの割合だけ、重くなる（球の値）。</summary>
    public const double Added = 0.5;
    /// <summary>面に向かって進む水の抵抗の係数（面積あたり ½ρv² の倍数）と、面に沿う摩擦の係数。</summary>
    public const double Drag = 1, Friction = 0.01;
    /// <summary>1つの向きを分ける数。</summary>
    private const int cuts = 4;

    /// <summary>形の表面を分けた点の、位置と、外向きの法線に面積を掛けたもの。座標は形の中心が原点。</summary>
    internal static IEnumerable<(Vector3D Point, Vector3D Area)> Surface(SolidKind kind, Vector3D size)
    {
        switch (kind)
        {
            case SolidKind.Box:
                for (var axis = 0; axis < 3; axis++)
                    for (var side = -1; side <= 1; side += 2)
                        for (var i = 0; i < cuts; i++)
                            for (var j = 0; j < cuts; j++)
                            {
                                var (u, v) = ((2 * i + 1.0) / cuts - 1, (2 * j + 1.0) / cuts - 1);
                                var (a, b) = ((axis + 1) % 3, (axis + 2) % 3);
                                double[] p = new double[3], n = new double[3], half = [size.X, size.Y, size.Z];
                                (p[axis], p[a], p[b]) = (side * half[axis], u * half[a], v * half[b]);
                                n[axis] = side * 4 * half[a] * half[b] / (cuts * cuts);
                                yield return (new(p[0], p[1], p[2]), new(n[0], n[1], n[2]));
                            }
                break;
            case SolidKind.Sphere:
            {
                // 面積が同じになるように、高さを等分して、らせん状に並べる。
                const int count = 64;
                var area = 4 * Math.PI * size.X * size.X / count;
                for (var i = 0; i < count; i++)
                {
                    var z = 1 - (2 * i + 1.0) / count;
                    var (sin, cos) = Math.SinCos(i * Math.PI * (3 - Math.Sqrt(5)));
                    var n = new Vector3D(Math.Sqrt(1 - z * z) * cos, Math.Sqrt(1 - z * z) * sin, z);
                    yield return (n * size.X, n * area);
                }
                break;
            }
            case SolidKind.Cylinder:
            case SolidKind.Cone:
            {
                var (r, h, cone) = (size.X, size.Y, kind == SolidKind.Cone);
                const int around = 16;
                for (var i = 0; i < around; i++)
                {
                    var (sin, cos) = Math.SinCos(2 * Math.PI * (i + 0.5) / around);
                    var way = new Vector3D(cos, sin, 0);
                    for (var k = 0; k < cuts; k++)
                    {
                        // 側面。円錐では、上ほど細い。
                        var t = (k + 0.5) / cuts;
                        var radius = cone ? r * (1 - t) : r;
                        var width = 2 * Math.PI * radius / around;
                        var rise = 2 * h / cuts;
                        yield return (way * radius + new Vector3D(0, 0, h * (2 * t - 1)), (way * rise + new Vector3D(0, 0, cone ? r / cuts : 0)) * width);
                        // 底（円柱では上も）。輪に分ける。
                        var inner = r * Math.Sqrt(t);
                        var cap = Math.PI * r * r / (around * cuts);
                        yield return (way * inner + new Vector3D(0, 0, -h), new(0, 0, -cap));
                        if (!cone)
                            yield return (way * inner + new Vector3D(0, 0, h), new(0, 0, cap));
                    }
                }
                break;
            }
            default:
            {
                var (major, minor) = (size.X, size.Y);
                const int around = 16, across = 8;
                for (var i = 0; i < around; i++)
                    for (var k = 0; k < across; k++)
                    {
                        var (sin, cos) = Math.SinCos(2 * Math.PI * (i + 0.5) / around);
                        var (up, out_) = Math.SinCos(2 * Math.PI * (k + 0.5) / across);
                        var way = new Vector3D(cos, sin, 0);
                        var n = way * out_ + new Vector3D(0, 0, up);
                        var area = 2 * Math.PI * minor / across * (2 * Math.PI * (major + minor * out_) / around);
                        yield return (way * major + n * minor, n * area);
                    }
                break;
            }
        }
    }
}
