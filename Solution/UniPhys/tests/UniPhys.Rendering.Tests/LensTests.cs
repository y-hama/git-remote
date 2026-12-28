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

    [Fact]
    public void The_kernel_lens_rays_meet_on_the_focal_plane()
    {
        var camera = new Camera(new(0, 0, 0), new(1, 0, 0), new(0, 0, 1), new(0, 1, 0), Math.PI / 4, 1) { Aperture = 0.2, FocusDistance = 2 };
        var view = new CameraData(camera, 320, 180);
        var center = view.Direction(100.5f, 40.5f);
        var target = center * (2f / Float3.Dot(center, view.Forward));
        for (var sample = 1; sample < 20; sample++)
        {
            var (origin, way) = view.Through(100.5f, 40.5f, sample);
            Assert.True(origin.Length() <= 0.1f + 1e-6f);
            var at = origin + way * (Float3.Dot(target - origin, view.Forward) / Float3.Dot(way, view.Forward));
            Assert.True((at - target).Length() < 1e-5f);
        }
    }
}
