namespace UniPhys.Core.Tests;

public class SchemaTests
{
    public static TheoryData<SceneScale> Scales => [.. Enum.GetValues<SceneScale>()];

    [Theory, MemberData(nameof(Scales))]
    public void Every_property_is_complete_and_has_valid_default(SceneScale scale)
    {
        Assert.Distinct(SchemaCatalog.Traits.Select(t => t.Key));
        foreach (var trait in SchemaCatalog.Traits)
        {
            AssertText(trait.Name);
            Assert.Distinct(trait.Properties.Select(p => p.Key));
            foreach (var p in trait.Properties)
            {
                AssertText(p.Name);
                AssertText(p.Description);
                Assert.Null(Validator.CheckValue(scale, p, p.Default(scale)));
                Assert.True(p.WhenMissing is null || Validator.CheckValue(scale, p, p.WhenMissing) is null);
                Assert.Equal(p.Type == PropertyType.Choice, !p.Options.IsEmpty);
                Assert.All(p.Options, o => AssertText(o.Name));
                Assert.True(p.Dimension == Dimension.None || Units.Display(p.Dimension, scale).Symbol != "");
                Assert.True(!p.RequiresReset || trait.IsPhysical);
                if (p.VisibleWhen is { } condition)
                    Assert.Subset(trait.Find(condition.Key)!.Options.Select(o => o.Key).ToHashSet(), condition.Values.ToHashSet());
            }
        }
    }

    private static void AssertText(LocalizedText text)
    {
        Assert.False(string.IsNullOrWhiteSpace(text.Ja));
        Assert.False(string.IsNullOrWhiteSpace(text.En));
    }
}
