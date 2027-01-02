using UniPhys.Core;
using UniPhys.Physics.Continuum;

namespace UniPhys.Physics.Tests;

public class WaterSurfaceTests
{
    // 床に薄く広がった水は、面が床から水の量の深さの所にできる。格子の半分より薄くても消えない。
    [Theory]
    [InlineData(0.05, 1.0)]
    [InlineData(0.2, 0.52)]
    [InlineData(0.2, 0.74)]
    [InlineData(0.5, 0.52)]
    [InlineData(0.9, 1.0)]
    [InlineData(1.0, 0.3)]
    public void ThinLayerKeepsItsDepth(double fill, double room)
    {
        const int n = 8, nz = 5;
        const double dx = 0.018;
        var values = new double[n * n * nz];
        var open = new double[values.Length];
        for (var i = 0; i < values.Length; i++)
        {
            var z = i / (n * n);
            (values[i], open[i]) = z == 0 ? (-1, 0) : z == 1 ? (fill, room) : (0.0, 1.0);
        }
        var surface = WaterSurface.Of(values, n, n, nz, Vector3D.Zero, dx, new FilmSupport(open, 2, 1))!;
        // 床の表面は、下から2番目の格子の上端から、塞がれていない分だけ下にある。
        var top = (2 - room + fill * room) * dx;
        var inner = surface.Vertices.Where(p => p.X > 2 * dx && p.X < 6 * dx && p.Y > 2 * dx && p.Y < 6 * dx).ToArray();
        Assert.Equal(top, inner.Max(p => p.Z), 1e-9);
    }

    [Fact]
    public void AlmostDryFloorHasNoSurface()
    {
        const int n = 4, nz = 4;
        var values = new double[n * n * nz];
        for (var i = 0; i < values.Length; i++)
            values[i] = i < n * n ? -1 : i < 2 * n * n ? 1e-3 : 0;
        Assert.Null(WaterSurface.Of(values, n, n, nz, Vector3D.Zero, 0.018, new FilmSupport([.. values.Select(v => v < 0 ? 0.0 : 1.0)], 2, 1)));
    }
}
