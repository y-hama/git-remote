namespace UniPhys.Core.Tests;

public class SceneSerializerTests
{
    private static Scene Sample()
    {
        Guid group = Guid.NewGuid(), ball = Guid.NewGuid(), camera = Guid.NewGuid();
        var scene = SceneEditor.Apply(Scene.Create(), new SceneEdit.Batch([
            new SceneEdit.AddGroup(group, "グループ<A>", null),
            new SceneEdit.SetUnified(group, true),
            new SceneEdit.AddObject(ball, "球", group, [TraitKeys.Dynamics, TraitKeys.Shape]),
            new SceneEdit.SetPose(ball, new(new(0.1, 1e-9, -1 / 3.0), QuaternionD.FromAxisAngle(new(1, 2, 3), 0.7))),
            new SceneEdit.AddObject(camera, "カメラ", null, [TraitKeys.Camera]),
            new SceneEdit.SetProperty(camera, TraitKeys.Camera, "target", new PropertyValue.Reference(ball)),
        ])).Scene;
        return scene with { Method = ElasticMethod.Mpm, View = scene.View with { ActiveCamera = camera, ShowGrid = false, AmbientLight = true, IndirectLight = true, ShowHeat = true, HeatRange = (280, 350.5), Glow = 1500 } };
    }

    [Fact]
    public void Round_trip_is_exact()
    {
        var json = SceneSerializer.Serialize(Sample());
        Assert.Contains("グループ", json);
        Assert.Equal(json, SceneSerializer.Serialize(SceneSerializer.Deserialize(json)));
    }

    [Fact]
    public void The_chosen_brightness_of_a_clear_sky_is_saved_and_missing_means_physical()
    {
        var sample = Sample();
        var chosen = sample with { View = sample.View with { Surroundings = Surroundings.Clear, ClearLux = 500 } };
        var saved = SceneSerializer.Deserialize(SceneSerializer.Serialize(chosen)).View;
        Assert.Equal(500, saved.ClearLux);
        Assert.Equal(500, saved.DaylightLux * saved.ClearScale, 6);
        var old = SceneSerializer.Deserialize(SceneSerializer.Serialize(chosen).Replace("    \"clearLux\": 500,\n", "")).View;
        Assert.Null(old.ClearLux);
        Assert.Equal(1, old.ClearScale);
    }

    [Fact]
    public void Files_saved_before_the_ambient_light_setting_have_it_off()
    {
        var json = SceneSerializer.Serialize(Sample()).Replace("    \"ambientLight\": true,\n", "").Replace("    \"indirectLight\": true,\n", "");
        Assert.DoesNotContain("ambientLight", json);
        Assert.DoesNotContain("indirectLight", json);
        Assert.False(SceneSerializer.Deserialize(json).View.AmbientLight);
        Assert.False(SceneSerializer.Deserialize(json).View.IndirectLight);
    }

    [Fact]
    public void Gravity_and_time_scale_are_saved_and_default_when_missing()
    {
        var scene = SceneEditor.Apply(Sample(), new SceneEdit.SetGravity(new(0, 0, -9.80665))) is { RequiresReset: true } r ? r.Scene with { TimeScale = 100, Detail = 1 } : null;
        var json = SceneSerializer.Serialize(scene!);
        Assert.Equal((new Vector3D(0, 0, -9.80665), 100), (SceneSerializer.Deserialize(json).Gravity, SceneSerializer.Deserialize(json).TimeScale));
        var old = System.Text.RegularExpressions.Regex.Replace(json, "  \"gravity\": \\[[^\\]]*\\],\n  \"timeScale\": 100,\n", "");
        Assert.DoesNotContain("timeScale", old);
        Assert.Equal((Vector3D.Zero, 1), (SceneSerializer.Deserialize(old).Gravity, SceneSerializer.Deserialize(old).TimeScale));
    }

    [Fact]
    public void Files_saved_before_the_method_setting_use_the_main_solver()
    {
        var json = SceneSerializer.Serialize(Sample());
        Assert.Equal(ElasticMethod.Mpm, SceneSerializer.Deserialize(json).Method);
        Assert.Equal(ElasticMethod.Gpr, SceneSerializer.Deserialize(json.Replace("  \"method\": \"Mpm\",\n", "")).Method);
    }

    /// <summary>新しい物体は剛体。保存した値はそのまま、書かれていない古いファイルは「自動」のまま読む。</summary>
    [Fact]
    public void New_bodies_are_rigid_and_saved_ones_keep_their_deformation()
    {
        static string Model(Scene scene) => scene.InTreeOrder().OfType<SceneObject>().Select(n => n.Trait(TraitKeys.Dynamics)).Single(t => t is not null)!.Text("model");
        var json = SceneSerializer.Serialize(Sample());
        Assert.Equal(("rigid", "rigid"), (Model(Sample()), Model(SceneSerializer.Deserialize(json))));
        Assert.Equal("auto", Model(SceneSerializer.Deserialize(json.Replace("\"model\": \"rigid\"", "\"model\": \"auto\""))));
        var old = System.Text.RegularExpressions.Regex.Replace(json, "\\s*\"model\": \"rigid\",", "");
        Assert.DoesNotContain("\"model\"", old);
        Assert.Equal("auto", Model(SceneSerializer.Deserialize(old)));
    }

    [Theory]
    [InlineData("\"version\": 1", "\"version\": 2")]
    [InlineData("\"version\": 1", "\"version\": \"x\"")]
    [InlineData("\"uniphys-scene\"", "\"other\"")]
    [InlineData("\"Mpm\"", "\"7\"")]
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
    public void Mesh_files_are_stored_relative_to_the_scene()
    {
        var root = Directory.CreateTempSubdirectory();
        try
        {
            var from = root.CreateSubdirectory("a");
            var mesh = Path.Combine(from.CreateSubdirectory("meshes").FullName, "形.obj");
            File.WriteAllText(mesh, "v 0 0 0");
            var id = Guid.NewGuid();
            var scene = SceneEditor.Apply(Scene.Create(), new SceneEdit.Batch([
                new SceneEdit.AddObject(id, "物体", null, [TraitKeys.Shape]),
                new SceneEdit.SetProperty(id, TraitKeys.Shape, "file", new PropertyValue.Text(mesh)),
            ])).Scene;
            SceneSerializer.Save(scene, Path.Combine(from.FullName, "s.uniphys.json"));

            var to = Path.Combine(root.FullName, "b");
            Directory.Move(from.FullName, to);
            string File_(Scene s) => ((SceneObject)s.Nodes[id]).Trait(TraitKeys.Shape)!.Text("file");
            var path = Path.Combine(to, "s.uniphys.json");
            Assert.Equal(Path.Combine(to, "meshes", "形.obj"), File_(SceneSerializer.Load(path, out var changed)));
            Assert.Empty(changed);

            File.WriteAllText(Path.Combine(to, "meshes", "形.obj"), "v 1 0 0");
            SceneSerializer.Load(path, out changed);
            Assert.Equal(["meshes/形.obj"], changed);
            File.Delete(Path.Combine(to, "meshes", "形.obj"));
            Assert.Contains("形.obj", Assert.Throws<SceneFormatException>(() => SceneSerializer.Load(path, out _)).Text.Ja);
        }
        finally
        {
            root.Delete(true);
        }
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
            Assert.Equal(SceneSerializer.Serialize(scene), SceneSerializer.Serialize(SceneSerializer.Load(path, out _)));
            Assert.Single(directory.GetFiles());
        }
        finally
        {
            directory.Delete(true);
        }
    }
}

/// <summary>周りの媒質の保存と、項目の無い古いシーンの読み方。</summary>
public sealed class MediumSerializationTests
{
    [Fact]
    public void Medium_is_saved_and_old_scenes_are_known()
    {
        var medium = Medium.Air with { Flow = new(2, 0, 0), Roughness = 0.1 };
        var json = SceneSerializer.Serialize(Scene.Create() with { Medium = medium, Gravity = new(0, 0, -9.80665) });
        Assert.Equal(medium, SceneSerializer.Deserialize(json).Medium);
        Assert.False(SceneSerializer.LacksMedium(json));
        var old = System.Text.Json.Nodes.JsonNode.Parse(json)!.AsObject();
        old.Remove("medium");
        Assert.True(SceneSerializer.LacksMedium(old.ToJsonString()));
        Assert.Equal(Medium.Air, SceneSerializer.Deserialize(old.ToJsonString()).Medium);
        old.Remove("gravity");
        Assert.Equal(Medium.Vacuum, SceneSerializer.Deserialize(old.ToJsonString()).Medium);
    }
}
