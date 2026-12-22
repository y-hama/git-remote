namespace UniPhys.Core.Tests;

public class SceneSerializerTests
{
    private static Scene Sample()
    {
        Guid group = Guid.NewGuid(), ball = Guid.NewGuid(), camera = Guid.NewGuid();
        var scene = SceneEditor.Apply(Scene.Create(SceneScale.Micro), new SceneEdit.Batch([
            new SceneEdit.AddGroup(group, "グループ<A>", null),
            new SceneEdit.SetUnified(group, true),
            new SceneEdit.AddObject(ball, "球", group, [TraitKeys.Dynamics, TraitKeys.Shape]),
            new SceneEdit.SetPose(ball, new(new(0.1, 1e-9, -1 / 3.0), QuaternionD.FromAxisAngle(new(1, 2, 3), 0.7))),
            new SceneEdit.AddObject(camera, "カメラ", null, [TraitKeys.Camera]),
            new SceneEdit.SetProperty(camera, TraitKeys.Camera, "target", new PropertyValue.Reference(ball)),
        ])).Scene;
        return scene with { View = scene.View with { ActiveCamera = camera, ShowGrid = false } };
    }

    [Fact]
    public void Round_trip_is_exact()
    {
        var json = SceneSerializer.Serialize(Sample());
        Assert.Contains("グループ", json);
        Assert.Equal(json, SceneSerializer.Serialize(SceneSerializer.Deserialize(json)));
    }

    [Theory]
    [InlineData("\"version\": 1", "\"version\": 2")]
    [InlineData("\"version\": 1", "\"version\": \"x\"")]
    [InlineData("\"uniphys-scene\"", "\"other\"")]
    [InlineData("\"Micro\"", "\"7\"")]
    [InlineData("\"dynamics\"", "\"magic\"")]
    [InlineData("\"density\": 1000", "\"density\": -1")]
    [InlineData("\"density\"", "\"weight\"")]
    [InlineData("\"type\": \"group\"", "\"type\": \"thing\"")]
    [InlineData("\"nodes\"", "\"node\"")]
    [InlineData("{", "")]
    public void Broken_files_are_rejected_with_message(string from, string to)
    {
        var json = SceneSerializer.Serialize(Sample());
        Assert.Contains(from, json);
        var error = Assert.Throws<SceneFormatException>(() => SceneSerializer.Deserialize(json.Replace(from, to)));
        Assert.NotEmpty(error.Text.Ja);
    }

    [Fact]
    public void Save_replaces_file_and_leaves_no_temporary()
    {
        var directory = Directory.CreateTempSubdirectory();
        try
        {
            var path = Path.Combine(directory.FullName, "a.uniphys.json");
            File.WriteAllText(path, "old");
            var scene = Sample();
            SceneSerializer.Save(scene, path);
            Assert.Equal(SceneSerializer.Serialize(scene), SceneSerializer.Serialize(SceneSerializer.Load(path)));
            Assert.Single(directory.GetFiles());
        }
        finally
        {
            directory.Delete(true);
        }
    }
}
