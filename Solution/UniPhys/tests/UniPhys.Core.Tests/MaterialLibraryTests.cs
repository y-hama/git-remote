namespace UniPhys.Core.Tests;

public class MaterialLibraryTests
{
    private static readonly Guid A = Guid.NewGuid();

    private static Scene Apply(Scene scene, params SceneEdit[] edits) => SceneEditor.Apply(scene, new SceneEdit.Batch([.. edits])).Scene;
    private static SceneEdit Set(string trait, string property, double value) => new SceneEdit.SetProperty(A, trait, property, new PropertyValue.Real(value));
    private static SceneEdit Choose(string material) => new SceneEdit.SetProperty(A, TraitKeys.Dynamics, "material", new PropertyValue.Text(material));
    private static Trait Of(Scene scene, string trait) => ((SceneObject)scene.Nodes[A]).Trait(trait)!;
    private static Scene Box() => Apply(Scene.Create(), new SceneEdit.AddObject(A, "箱", null, [TraitKeys.Shape, TraitKeys.Dynamics]));

    [Fact]
    public void Every_value_is_a_known_property_with_a_source_and_passes_the_check_of_the_field_it_fills()
    {
        Assert.NotEmpty(MaterialLibrary.All);
        foreach (var (material, key, entry) in MaterialLibrary.All)
        {
            var property = MaterialProperties.Find(key);
            Assert.True(property is not null, key);
            Assert.Contains(Materials.BuiltIn, m => m.Key == material);
            Assert.StartsWith("http", entry.Source.Url);
            Assert.True(entry.Table.Zip(entry.Table.Skip(1)).All(p => p.First.Temperature < p.Second.Temperature), $"{material}.{key}");
            if (property.Trait is not { } trait)
                continue;
            var field = SchemaCatalog.Find(trait)!.Find(property.Property!)!;
            foreach (var value in entry.Table.IsEmpty ? [entry.Value!] : entry.Table.Select(r => (PropertyValue)new PropertyValue.Real(r.Value)))
                Assert.True(Validator.CheckValue(field, value) is null, $"{material}.{key} = {value}");
        }
    }

    [Theory]
    [InlineData(293.15, 2.068e-4)]
    [InlineData(273.16, -6.76e-5)]
    public void A_fluid_takes_density_viscosity_and_expansion_from_water(double temperature, double expansion)
    {
        var scene = Apply(Box(), new SceneEdit.SetProperty(A, TraitKeys.Dynamics, "model", new PropertyValue.Text("fluid")), new SceneEdit.AddTrait(A, TraitKeys.Heat), Set(TraitKeys.Heat, "temperature", temperature), Choose("water"));
        var dynamics = Of(scene, TraitKeys.Dynamics);
        Assert.All(["density", "viscosity", "expansion"], p => Assert.True(dynamics.Follows(p), p));
        Assert.Equal(expansion, dynamics.Real("expansion"), 2e-7);
        Assert.True(Of(scene, TraitKeys.Heat).Follows("conductivity"));
    }

    [Fact]
    public void One_material_decides_the_values_of_every_trait()
    {
        var scene = Apply(Box(), Choose("copper"), new SceneEdit.AddTrait(A, TraitKeys.Heat), new SceneEdit.AddTrait(A, TraitKeys.Electromagnetism));
        Assert.Equal(8960, Of(scene, TraitKeys.Dynamics).Real("density"));
        Assert.Equal(1357.77, Of(scene, TraitKeys.Heat).Real("melting"));
        Assert.InRange(Of(scene, TraitKeys.Heat).Real("conductivity"), 401, 402);
        Assert.InRange(Of(scene, TraitKeys.Heat).Real("capacity"), 383, 386);
        Assert.InRange(Of(scene, TraitKeys.Electromagnetism).Real("conductivity"), 5.9e7, 6.0e7);
        Assert.True(Of(scene, TraitKeys.Heat).Follows("conductivity"));
    }

    [Fact]
    public void Values_that_change_with_temperature_are_read_at_the_initial_temperature()
    {
        var scene = Apply(Box(), new SceneEdit.AddTrait(A, TraitKeys.Heat), Choose("copper"), Set(TraitKeys.Heat, "temperature", 800));
        Assert.Equal(366, Of(scene, TraitKeys.Heat).Real("conductivity"), 9);
        var steel = MaterialLibrary.Entry("copper", "conductivity")!;
        Assert.True(MaterialLibrary.Read(steel, 50).OutOfRange);
        Assert.False(MaterialLibrary.Read(steel, 500).OutOfRange);
    }

    [Fact]
    public void A_changed_value_overrides_the_material_until_it_is_followed_again()
    {
        var scene = Apply(Box(), Choose("steel"), Set(TraitKeys.Dynamics, "density", 5000));
        Assert.False(Of(scene, TraitKeys.Dynamics).Follows("density"));
        Assert.True(Of(scene, TraitKeys.Dynamics).Follows("young"));
        // 温度を変えても、上書きした値は残る。
        var warmed = Apply(scene, new SceneEdit.AddTrait(A, TraitKeys.Heat), Set(TraitKeys.Heat, "temperature", 500));
        Assert.Equal(5000, Of(warmed, TraitKeys.Dynamics).Real("density"));
        var back = Apply(scene, new SceneEdit.FollowMaterial(A, TraitKeys.Dynamics, "density"));
        Assert.Equal(7850, Of(back, TraitKeys.Dynamics).Real("density"));
        Assert.True(Of(back, TraitKeys.Dynamics).Follows("density"));
    }

    [Fact]
    public void A_missing_value_is_not_guessed()
    {
        var scene = Apply(Box(), new SceneEdit.AddTrait(A, TraitKeys.Heat), Choose("copper"), Choose("concrete"));
        // コンクリートには融点の値が無い。前の材質の値は残さず、初めの値に戻して、連動させない。
        Assert.Equal(273.15, Of(scene, TraitKeys.Heat).Real("melting"));
        Assert.False(Of(scene, TraitKeys.Heat).Follows("melting"));
        Assert.Null(Materials.Read(scene, "concrete", "melting"));
        Assert.Throws<SceneEditException>(() => Apply(scene, new SceneEdit.FollowMaterial(A, TraitKeys.Heat, "melting")));
    }

    [Fact]
    public void Linked_values_and_overrides_survive_saving_and_old_files_keep_their_values()
    {
        var scene = Apply(Box(), Choose("aluminum"), Set(TraitKeys.Dynamics, "poisson", 0.2));
        var text = SceneSerializer.Serialize(scene);
        var read = SceneSerializer.Deserialize(text);
        Assert.Equal(Of(scene, TraitKeys.Dynamics).Linked.Order(), Of(read, TraitKeys.Dynamics).Linked.Order());
        Assert.Equal(0.2, Of(read, TraitKeys.Dynamics).Real("poisson"));
        // 連動している項目は、ファイルの数値ではなく、材質の値を読む。
        Assert.Equal(2700, Of(SceneSerializer.Deserialize(text.Replace("2700", "1234")), TraitKeys.Dynamics).Real("density"));
        // 連動の指定が無い古いファイルは、書かれた値のまま。
        var old = System.Text.Json.Nodes.JsonNode.Parse(text.Replace("2700", "1234"))!;
        foreach (var trait in old["nodes"]![0]!["traits"]!.AsArray())
            trait!.AsObject().Remove("linked");
        Assert.Equal(1234, Of(SceneSerializer.Deserialize(old.ToJsonString()), TraitKeys.Dynamics).Real("density"));
    }
}
