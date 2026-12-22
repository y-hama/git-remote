using Microsoft.AspNetCore.Mvc.Testing;

namespace UniPhys.Api.Tests;

public class HealthTests(WebApplicationFactory<Program> factory) : IClassFixture<WebApplicationFactory<Program>>
{
    [Fact]
    public async Task Backend_starts_headless()
    {
        using var client = factory.CreateClient();
        Assert.Equal("ok", await client.GetStringAsync("/health"));
    }
}
