using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;

namespace Env3D.Validation.Tests.Rendering;

/// <summary>検証用: 空を「内側が光る天球」という普通の物体で作る (設計 04 §4.1)。</summary>
public static class SkyScenes
{
    public const long SkyId = 9000;

    /// <summary>天球を足す。atInfinity = false なら半径 radius の有限の球 (中心は原点)。</summary>
    public static EntityDocument AddSky(SceneDocument s, Vec3d radiance, string pattern = "uniform", string? image = null,
        bool atInfinity = true, double radius = 1000)
    {
        double k = Math.Max(radiance.X, Math.Max(radiance.Y, radiance.Z));
        var e = new EntityDocument { Id = new EntityId(SkyId), Name = "天球" };
        e.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "sphere", Radius = radius, Interior = "surface", AtInfinity = atInfinity });
        e.SetComponent(CommonComponents.Material, new MaterialComponent { BaseColor = Vec3d.Zero, Metallic = 1, Sides = "both" });   // 反射率 0 (黒い金属 = 完全な吸収体)
        e.SetComponent(CommonComponents.Emission, new EmissionComponent
        {
            Color = k > 0 ? radiance / k : new Vec3d(1, 1, 1), Radiance = k > 0 ? k : (pattern == "uniform" ? 0 : 1),
            Pattern = pattern, ImagePath = image, Side = "back",
        });
        s.Entities.Add(e);
        return e;
    }

    public static EntityDocument AddSky(SceneDocument s, double radiance, bool atInfinity = true, double radius = 1000) =>
        AddSky(s, new Vec3d(radiance, radiance, radiance), atInfinity: atInfinity, radius: radius);
}
