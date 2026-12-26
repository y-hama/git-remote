namespace UniPhys.Core.Tests;

public class SchemaTests
{
    [Fact]
    public void Every_property_is_complete_and_has_valid_default()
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
                Assert.Null(Validator.CheckValue(p, p.Default));
                Assert.True(p.WhenMissing is null || Validator.CheckValue(p, p.WhenMissing) is null);
                Assert.Equal(p.Type == PropertyType.Choice, !p.Options.IsEmpty);
                Assert.All(p.Options, o => AssertText(o.Name));
                Assert.True(p.Dimension == Dimension.None || Units.Display(p.Dimension).Symbol != "");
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
