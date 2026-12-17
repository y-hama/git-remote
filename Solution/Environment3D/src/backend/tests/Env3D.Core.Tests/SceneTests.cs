using System.Text.Json;
using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;

namespace Env3D.Core.Tests;

public class SceneTests
{
    private static SceneDocument Sample()
    {
        var s = new SceneDocument();
        var e = new EntityDocument
        {
            Id = new EntityId(1), Name = "地面",
            Transform = new Transform(new Vec3d(0.1, 1.0 / 3.0, -2e-17), Quatd.FromAxisAngle(new Vec3d(1, 1, 0), 0.3), new Vec3d(1, 2, 3)),
        };
        e.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(5, 0.1, 5) });
        e.SetComponent(CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { Fixed = true });
        e.Components["FutureComponent"] = JsonDocument.Parse("""{"a":[1,2,{"b":true}]}""").RootElement.Clone();
        s.Entities.Add(e);
        s.Entities.Add(new EntityDocument { Id = new EntityId(7), Name = "子", Parent = new EntityId(1) });
        return s;
    }

    [Fact]
    public void RoundTrip_IsExact()
    {
        var s = Sample();
        var json = SceneSerializer.Serialize(s);
        var back = SceneSerializer.Deserialize(json);
        Assert.Equal(json, SceneSerializer.Serialize(back));
        Assert.Equal(1.0 / 3.0, back.Entities[0].Transform.Position.Y);   // 倍精度がビット単位で往復
        Assert.Equal(-2e-17, back.Entities[0].Transform.Position.Z);
        Assert.Equal(new EntityId(1), back.Entities[1].Parent);
        Assert.Equal("box", back.Entities[0].GetComponent<ShapeComponent>(CommonComponents.Shape)!.Kind);
    }

    [Fact]
    public void UnknownComponent_IsPreserved()
    {
        var back = SceneSerializer.Deserialize(SceneSerializer.Serialize(Sample()));
        Assert.True(back.Entities[0].Components["FutureComponent"].GetProperty("a")[2].GetProperty("b").GetBoolean());
    }

    [Fact]
    public void Migration_FromVersion0()
    {
        var json = """{ "entities": [ { "id": 3, "name": "x" } ] }""";
        var s = SceneSerializer.Deserialize(json);
        Assert.Equal(SceneDocument.CurrentFormatVersion, s.FormatVersion);
        Assert.Equal(new EntityId(3), s.Entities.Single(e => e.Name == "x").Id);
        Assert.Equal(1e-3, s.Settings.BaseDt);
    }

    /// <summary>版 1 → 2 (設計 04 v1.5): 空の設定は無限遠の天球に、材質の発光 (RGB) は Emission に移る。</summary>
    [Theory]
    [InlineData("stars", 2.0, null, "stars", 2.0)]
    [InlineData("image", 3.0, "sky.hdr", "image", 3.0)]
    [InlineData("procedural", 1.5, null, "uniform", 150.0)]
    [InlineData("color", 4.0, null, "uniform", 4.0)]
    public void Migration_SkyBecomesCelestialSphere(string sky, double k, string? image, string pattern, double radiance)
    {
        string extra = image is null ? "" : ", \"skyImage\": \"" + image + "\"";
        var json = $$"""
        { "formatVersion": 1,
          "render": { "exposureEv": 9, "sky": "{{sky}}", "skyIntensity": {{k}}, "skyColor": [0.5, 1, 0.25]{{extra}} },
          "entities": [ { "id": 5, "name": "光る箱", "components": { "Shape": { "kind": "box" }, "Material": { "baseColor": [1,1,1], "emission": [2, 4, 0] } } } ] }
        """;
        var s = SceneSerializer.Deserialize(json);
        Assert.Equal(SceneDocument.CurrentFormatVersion, s.FormatVersion);
        var skyE = s.Entities.Single(e => e.Name == SceneMigrator.SkyEntityName);
        Assert.Equal(new EntityId(6), skyE.Id);
        var shape = skyE.GetComponent<ShapeComponent>(CommonComponents.Shape)!;
        Assert.True(shape.AtInfinity);
        Assert.Equal("surface", shape.Interior);
        var em = skyE.GetComponent<EmissionComponent>(CommonComponents.Emission)!;
        Assert.Equal(pattern, em.Pattern);
        Assert.Equal(radiance, em.Radiance, 9);
        Assert.Equal("back", em.Side);
        Assert.Equal(image, em.ImagePath);
        if (sky == "color") Assert.Equal(new Vec3d(0.5, 1, 0.25), em.Color);
        var box = s.Entities.Single(e => e.Name == "光る箱");
        var be = box.GetComponent<EmissionComponent>(CommonComponents.Emission)!;
        Assert.Equal(new Vec3d(2, 4, 0), be.Color * be.Radiance);
        Assert.False(box.Components[CommonComponents.Material].TryGetProperty("emission", out _));
        Assert.DoesNotContain("\"sky\"", SceneSerializer.Serialize(s));
    }

    /// <summary>版 2 → 3: 光源の色温度は黒体のスペクトルに、色だけなら RGB のスペクトルになる。</summary>
    [Fact]
    public void Migration_LightColorTemperature_BecomesBlackbody()
    {
        var s = SceneSerializer.Deserialize("""
            { "formatVersion": 2, "entities": [
              { "id": 1, "name": "電球", "components": { "Light": { "kind": "point", "color": [1, 1, 1], "colorTemperatureK": 2700 } } },
              { "id": 2, "name": "白", "components": { "Light": { "kind": "point", "color": [1, 0.5, 0.2] } } } ] }
            """);
        var bulb = s.Entities.Single(e => e.Name == "電球").GetComponent<LightComponent>(CommonComponents.Light)!;
        Assert.Equal(("blackbody", 2700.0), (bulb.Spectrum, bulb.TemperatureK));
        var white = s.Entities.Single(e => e.Name == "白").GetComponent<LightComponent>(CommonComponents.Light)!;
        Assert.Equal(("rgb", new Vec3d(1, 0.5, 0.2)), (white.Spectrum, white.Color));
        Assert.DoesNotContain("colorTemperatureK", SceneSerializer.Serialize(s));
    }

    /// <summary>黒い単色の空は天球を作らない (何もない空間)。</summary>
    [Fact]
    public void Migration_BlackSky_NoSphere()
    {
        var s = SceneSerializer.Deserialize("""{ "formatVersion": 1, "render": { "sky": "color", "skyColor": [0, 0, 0] }, "entities": [] }""");
        Assert.Empty(s.Entities);
    }

    /// <summary>質量 = 密度 × 体積 (詰まっている)、殻は外 − 内、面は面密度 × 面積 (設計 04 §4.2)。</summary>
    [Fact]
    public void MassProperties_ByInterior()
    {
        var pm = new PhysicalMaterialComponent { Density = 1000 };
        var ball = new ShapeComponent { Kind = "sphere", Radius = 1 };
        Assert.Equal(4.0 / 3 * Math.PI * 1000, MassProperties.Mass(ball, pm), 9);
        ball.Interior = "shell"; ball.ShellThickness = 0.1;
        Assert.Equal(4.0 / 3 * Math.PI * (1 - 0.9 * 0.9 * 0.9) * 1000, MassProperties.Mass(ball, pm), 9);
        ball.Interior = "surface";
        Assert.Equal(4 * Math.PI * 1000, MassProperties.Mass(ball, pm), 9);
        var box = new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(1, 2, 3) };
        Assert.Equal(48 * 1000 * 8, MassProperties.Mass(box, pm, scale: 2), 9);
        Assert.Equal(double.PositiveInfinity, MassProperties.Mass(new ShapeComponent { Kind = "plane" }, pm));
        var cap = new ShapeComponent { Kind = "capsule", Radius = 0.5, HalfHeight = 1 };
        Assert.Equal(Math.PI * 0.25 * 2 + 4.0 / 3 * Math.PI * 0.125, MassProperties.Volume(cap), 12);
        // 質量の指定は密度より優先し、密度はそこから逆算
        var given = new PhysicalMaterialComponent { Mass = 8 };
        Assert.Equal(8, MassProperties.Mass(box, given));
        Assert.Equal(8.0 / 48, MassProperties.Density(box, given), 12);
    }

    [Fact]
    public void NewerVersion_IsRejected()
    {
        Assert.Throws<JsonException>(() => SceneSerializer.Deserialize("""{ "formatVersion": 999 }"""));
    }

    [Fact]
    public void JsonFormat_MatchesDesign()
    {
        var json = SceneSerializer.Serialize(Sample());
        using var d = JsonDocument.Parse(json);
        var e = d.RootElement.GetProperty("entities")[0];
        Assert.Equal(3, e.GetProperty("transform").GetProperty("position").GetArrayLength());
        Assert.Equal(4, e.GetProperty("transform").GetProperty("rotation").GetArrayLength());
        Assert.True(d.RootElement.GetProperty("settings").TryGetProperty("baseDt", out _));
        Assert.Contains("地面", json);   // 日本語をエスケープしない
    }

    [Fact]
    public void Constants_RoundTripAndLegacyGravitationalConstant()
    {
        var s = new SceneDocument();
        s.Settings.Constants.C = 10;
        s.Settings.GravitationalConstant = 2;
        var back = SceneSerializer.Deserialize(SceneSerializer.Serialize(s));
        Assert.Equal(10, back.Settings.Constants.C);
        Assert.Equal(2, back.Settings.Constants.G);
        Assert.DoesNotContain("gravitationalConstant", SceneSerializer.Serialize(s));

        // 旧形式: settings.gravitationalConstant だけがあるファイル
        var json = SceneSerializer.Serialize(new SceneDocument()).Replace("\"constants\":", "\"gravitationalConstant\": 3, \"unusedConstants\":");
        var old = SceneSerializer.Deserialize(json);
        Assert.Equal(3, old.Settings.GravitationalConstant);
        Assert.Equal(Units.Constants.C, old.Settings.Constants.C);
    }
}
