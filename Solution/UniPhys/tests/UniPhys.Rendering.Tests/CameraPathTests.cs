using UniPhys.Core;

namespace UniPhys.Rendering.Tests;

public class CameraPathTests
{
    private static FreeCamera View(double x, double distance, double azimuth) => new(new(x, 0, 0), distance, azimuth, 0.3, 0.8);

    [Fact]
    public void Camera_passes_every_key_and_never_overshoots()
    {
        var path = new CameraPath([(4, View(3, 1, -3)), (0, View(0, 4, 3)), (1, View(1, 4, 3))]);
        Assert.Equal(View(0, 4, 3).Target, path.At(-1).Target);
        Assert.Equal(1, path.At(1).Target.X, 1e-12);
        Assert.Equal(1, path.At(9).Distance, 1e-12);
        var previous = path.At(0);
        for (var t = 0.0; t <= 4; t += 1.0 / 64)
        {
            var now = path.At(t);
            Assert.InRange(now.Target.X - previous.Target.X, 0, 0.05);
            Assert.InRange(now.Distance - previous.Distance, -0.08, 1e-12);
            // 3 rad から −3 rad へは、近い方（0.28 rad）を回る。
            Assert.InRange(now.Azimuth, 3 - 1e-12, 2 * Math.PI - 3 + 1e-12);
            previous = now;
        }
    }

    [Fact]
    public void Single_key_keeps_the_view() => Assert.Equal(2, new CameraPath([(1, View(2, 1, 0))]).At(0.3).Target.X);
}
