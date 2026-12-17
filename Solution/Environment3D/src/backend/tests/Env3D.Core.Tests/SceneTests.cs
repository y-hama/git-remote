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
        Assert.Equal(new EntityId(3), s.Entities[0].Id);
        Assert.Equal(1e-3, s.Settings.BaseDt);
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
}
