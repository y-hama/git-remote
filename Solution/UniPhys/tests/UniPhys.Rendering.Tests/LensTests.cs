using UniPhys.Core;

namespace UniPhys.Rendering.Tests;

/// <summary>開口のあるカメラ（薄いレンズ）の見え方。</summary>
public class LensTests
{
    [Fact]
    public void Points_on_the_focal_plane_stay_on_the_same_pixel_through_any_part_of_the_lens()
    {
        var camera = new Camera(new(0, 0, 0), new(1, 0, 0), new(0, 0, 1), new(0, 1, 0), Math.PI / 4, 3) { Aperture = 0.2, FocusDistance = 2 };
        var target = camera.Direction(100.5, 40.5, 320, 180);
        target *= 2 / Vector3D.Dot(target, camera.Forward);
        for (var sample = 1; sample < 20; sample++)
        {
            var (moved, shift) = camera.Through(sample, 320, 180);
            Assert.True((moved.Position - camera.Position).Length <= 0.1 + 1e-12);
            var seen = moved.Direction(100.5 + shift.X, 40.5 + shift.Y, 320, 180);
            var at = moved.Position + seen * (Vector3D.Dot(target - moved.Position, camera.Forward) / Vector3D.Dot(seen, camera.Forward));
            Assert.True((at - target).Length < 1e-9);
        }
    }
}
