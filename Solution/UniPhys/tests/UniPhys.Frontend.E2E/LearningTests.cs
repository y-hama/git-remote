using System.Text.RegularExpressions;
using Microsoft.Playwright;
using static Microsoft.Playwright.Assertions;

namespace UniPhys.Frontend.E2E;

public sealed class LearningTests(AppFixture app) : IClassFixture<AppFixture>
{
    // 画面の操作を確かめるためだけのコード。学ばせる課題ではない。
    private const string Code = """
        static void Setup(Setup s)
        {
            s.Angle("左前の股", reach: 0.3f, most: 45);
            s.Angle("右前の股", reach: 0.3f, most: 45);
        }
        static void Image(Pixels p, ref Features f)
        {
            var blob = p.Find(1.0f, 0.5f, 0.0f);
            f.Add(blob.X);
            f.Add(blob.Size);
        }
        static void Observe(Unit u, ref Observation o)
        {
            o.Add(u.Joint("左前の股").Angle, u.Joint("右前の股").Angle);
            o.Add(u.Camera("頭のカメラ", 0), u.Camera("頭のカメラ", 1));
        }
        static float Reward(Unit u) => 0;
        static bool Done(Unit u) => false;
        """;

    private static async Task Shot(IPage page, string name)
    {
        if (Environment.GetEnvironmentVariable("UNIPHYS_SHOTS") is { Length: > 0 } folder)
        {
            await Task.Delay(1500);
            await page.ScreenshotAsync(new() { Path = Path.Combine(folder, name + ".png") });
        }
    }

    [Fact]
    public async Task 学習設定でコードを書いて実行し_進捗表示を切り替える()
    {
        var page = await app.Open();
        await app.Scenes.LoadSceneAsync(new() { Path = Path.Combine(AppFixture.Root.FullName, "scenes", "m2-quadruped.uniphys.json") });
        await page.SetViewportSizeAsync(1280, 720);
        await Expect(page.GetByTestId("node").First).ToBeVisibleAsync();
        await Shot(page, "1-シーン");

        await page.GetByTestId("learning-open").ClickAsync();
        await Expect(page.GetByTestId("learning-bar")).ToBeVisibleAsync();
        await Shot(page, "2-ユニット");

        await page.GetByTestId("learning-tab-code").ClickAsync();
        var source = page.GetByTestId("learning-source");
        await source.FillAsync(Code.Replace("左前の股\", reach", "無い関節\", reach"));
        await source.BlurAsync();
        await page.GetByTestId("learning-check").ClickAsync();
        await Expect(page.GetByTestId("learning-report")).ToContainTextAsync("無い関節", new() { Timeout = 30000 });
        await source.FillAsync(Code);
        await source.BlurAsync();
        await page.GetByTestId("learning-check").ClickAsync();
        await Expect(page.GetByTestId("learning-report")).ToContainTextAsync("方策に見せる値（4個）", new() { Timeout = 30000 });
        await Shot(page, "3-コード");

        // ユニットとコードを保存し、コードを消してから読み込むと、戻る。
        await page.GetByTestId("learning-save").ClickAsync();
        await page.GetByTestId("file-name").FillAsync("組の保存");
        await page.GetByTestId("file-accept").ClickAsync();
        await Expect(page.GetByTestId("files")).ToHaveCountAsync(0);
        var file = Path.Combine(AppFixture.Root.FullName, "scenes", "組の保存.uniphys-learn.json");
        await source.FillAsync("// 消した");
        await source.BlurAsync();
        await page.GetByTestId("learning-load").ClickAsync();
        await page.GetByTestId("file-name").WaitForAsync();
        await page.GetByTestId("entry").Filter(new() { HasText = "組の保存" }).ClickAsync();
        await page.GetByTestId("file-accept").ClickAsync();
        await Expect(source).ToHaveValueAsync(Code.ReplaceLineEndings("\n"));
        File.Delete(file);

        foreach (var (id, value) in new[] { ("units", "8"), ("image", "8") })
        {
            await page.GetByTestId($"learning-{id}").FillAsync(value);
            await page.GetByTestId($"learning-{id}").BlurAsync();
        }
        await page.GetByTestId("learning-run").ClickAsync();
        var status = page.GetByTestId("learning-status");
        await Expect(status).ToContainTextAsync(new Regex("8 ユニット  更新 [1-9]"), new() { Timeout = 60000 });
        await Expect(page.GetByTestId("learning-bar")).ToHaveCountAsync(0);
        await Shot(page, "4-学習中");

        var frame = page.Locator("canvas[data-frame]").First;
        var before = await frame.GetAttributeAsync("data-frame");
        await page.GetByTestId("learning-watch").ClickAsync();
        await Expect(page.GetByTestId("learning-watch")).ToHaveAttributeAsync("aria-pressed", "true");
        await Expect(frame).Not.ToHaveAttributeAsync("data-frame", before!);
        await Shot(page, "5-進捗表示");
        await page.GetByTestId("learning-watch").ClickAsync();
        await Expect(page.GetByTestId("learning-watch")).ToHaveAttributeAsync("aria-pressed", "false");

        await page.GetByTestId("learning-stop").ClickAsync();
        await Expect(status).ToHaveCountAsync(0);
    }
}
