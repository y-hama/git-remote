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
            s.Angle("FrontLeftHip", reach: 0.3f, most: 45);
            s.Angle("FrontRightHip", reach: 0.3f, most: 45);
        }
        static void Image(Pixels p, ref Features f)
        {
            var blob = p.Find(1.0f, 0.5f, 0.0f);
            f.Add(blob.X);
            f.Add(blob.Size);
        }
        static void Observe(Unit u, ref Observation o)
        {
            o.Add(u.Joint("FrontLeftHip").Angle, u.Joint("FrontRightHip").Angle);
            o.Add(u.Camera("HeadCamera", 0), u.Camera("HeadCamera", 1));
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

    /// <summary>エディタの中身を入れ替え、続きを打てるように末尾へ移る。打つと括弧が補われるので、直接入れる。</summary>
    private static async Task Until(Func<Task<bool>> reached)
    {
        for (var i = 0; i < 100 && !await reached(); i++)
            await Task.Delay(100);
        Assert.True(await reached());
    }

    private static async Task Replace(IPage page, string text)
    {
        await page.GetByTestId("learning-source").Locator(".view-lines").ClickAsync();
        await page.EvaluateAsync("text => document.querySelector('[data-testid=learning-source]').load(text)", text.ReplaceLineEndings("\n"));
        await page.Keyboard.PressAsync("Control+End");
    }

    [Fact]
    public async Task 現実とのずれを加えて_値を直し_外せる()
    {
        var page = await app.Open();
        await app.Scenes.LoadSceneAsync(new() { Path = Path.Combine(AppFixture.Root.FullName, "scenes", "m2-quadruped.uniphys.json") });
        await page.SetViewportSizeAsync(1280, 720);
        await Expect(page.GetByTestId("node").First).ToBeVisibleAsync();
        await page.GetByTestId("inspect-scene").ClickAsync();
        await page.GetByTestId("learning-open").ClickAsync();
        await page.GetByTestId("learning-variations").ClickAsync();
        var rows = page.GetByTestId("variation-row");
        await page.GetByTestId("variation-example").ClickAsync();
        await Expect(rows).ToHaveCountAsync(5);
        await page.GetByTestId("variation-add-sensor").SelectOptionAsync("sensorBias");
        await page.GetByTestId("variation-add-body").SelectOptionAsync("bodyMass");
        await Expect(rows).ToHaveCountAsync(7);
        await Shot(page, "現実とのずれ");
        await rows.First.GetByTestId("variation-remove").ClickAsync();
        await Expect(rows).ToHaveCountAsync(6);
        // 開き直しても残る。
        await page.GetByTestId("variation-close").ClickAsync();
        await Expect(page.GetByTestId("learning-variations")).ToContainTextAsync("6");
        await page.GetByTestId("learning-variations").ClickAsync();
        await Expect(rows).ToHaveCountAsync(6);
        await page.GetByTestId("variation-clear").ClickAsync();
        await Expect(rows).ToHaveCountAsync(0);
        await page.GetByTestId("variation-close").ClickAsync();
        await page.GetByTestId("learning-close").ClickAsync();
    }

    [Fact]
    public async Task 学習設定でコードを書いて実行し_進捗表示を切り替える()
    {
        var page = await app.Open();
        page.Console += (_, m) => Console.WriteLine("CONSOLE " + m.Type + " " + m.Text);
        page.PageError += (_, m) => Console.WriteLine("CONSOLE pageerror " + m);
        await app.Scenes.LoadSceneAsync(new() { Path = Path.Combine(AppFixture.Root.FullName, "scenes", "m2-quadruped.uniphys.json") });
        await page.SetViewportSizeAsync(1280, 720);
        await Expect(page.GetByTestId("node").First).ToBeVisibleAsync();
        await Shot(page, "1-シーン");

        await page.GetByTestId("inspect-scene").ClickAsync();
        await page.GetByTestId("learning-open").ClickAsync();
        await Expect(page.GetByTestId("learning-bar")).ToBeVisibleAsync();
        await Shot(page, "2-ユニット");

        await page.GetByTestId("learning-tab-code").ClickAsync();
        var source = page.GetByTestId("learning-source");
        await Expect(source.Locator(".monaco-editor")).ToBeVisibleAsync(new() { Timeout = 30000 });
        await Replace(page, Code.Replace("FrontLeftHip\", reach", "無い関節\", reach"));
        // 無い名前は、打った所に間違いとして出る。
        await Expect(source).ToHaveAttributeAsync("data-errors", "1", new() { Timeout = 30000 });
        await Shot(page, "3-間違い");
        await page.GetByTestId("learning-check").ClickAsync();
        await Expect(page.GetByTestId("learning-report")).ToContainTextAsync("無い関節", new() { Timeout = 30000 });
        await Replace(page, Code);
        await Expect(source).ToHaveAttributeAsync("data-errors", "0", new() { Timeout = 30000 });

        // 入力候補（物の名前、型のメンバー）と、引数の説明。
        await Replace(page, "static float Reward(Unit u) => u.Body(\"");
        await page.Keyboard.PressAsync("Control+Space");
        var suggest = page.Locator(".suggest-widget.visible");
        await Expect(suggest).ToContainTextAsync("Torso");
        await Shot(page, "3-名前の候補");
        await page.Keyboard.PressAsync("Escape");
        await Replace(page, "static void Image(Pixels p, ref Features f)\n{\n    p");
        await page.Keyboard.TypeAsync(".");
        await Expect(suggest).ToContainTextAsync("Find");
        await Shot(page, "3-候補");
        await page.Keyboard.TypeAsync("Fin");
        await page.Keyboard.PressAsync("Enter");
        await page.Keyboard.TypeAsync("(");
        await Expect(page.Locator(".parameter-hints-widget")).ToContainTextAsync("tolerance");
        await Shot(page, "3-引数");
        await page.Keyboard.PressAsync("Escape");
        await Replace(page, Code);
        await Expect(source).ToHaveAttributeAsync("data-errors", "0", new() { Timeout = 30000 });
        await page.GetByTestId("learning-check").ClickAsync();
        await Expect(page.GetByTestId("learning-report")).ToContainTextAsync("方策に見せる値（4個）", new() { Timeout = 30000 });
        await Shot(page, "3-コード");

        // コードの横にユニットがあり、名前を押すと物を選べて、行動や式をコードに入れられる。
        await Expect(page.GetByTestId("viewport")).ToBeVisibleAsync();
        await page.GetByTestId("names-LearningJoints").GetByRole(AriaRole.Button, new() { Name = "Robot.RearLeftHip" }).Or(page.GetByTestId("names-LearningJoints").GetByRole(AriaRole.Button, new() { Name = "RearLeftHip" })).First.ClickAsync();
        await Expect(page.GetByTestId("learning-picked")).ToContainTextAsync("RearLeftHip");
        await Shot(page, "10-関節を選ぶ");
        await page.GetByTestId("insert-action").ClickAsync();
        await page.WaitForFunctionAsync("() => /s\\.Angle\\(\"[^\"]*RearLeftHip\", reach/.test(document.querySelector('[data-testid=learning-source]').value())");
        await Expect(source).ToHaveAttributeAsync("data-errors", "0", new() { Timeout = 30000 });
        await Shot(page, "11-行動に加えた");

        // 新しいコードでは、流れの段階を押すと、無い関数の形が入る。
        await Replace(page, "static float Reward(Unit unit) => 0;\n");
        await Expect(page.GetByTestId("flow-0")).ToContainTextAsync("必須", new() { Timeout = 30000 });
        await page.GetByTestId("flow-0").ClickAsync();
        await page.WaitForFunctionAsync("() => document.querySelector('[data-testid=learning-source]').value().startsWith('static void Actions')");
        await Expect(page.GetByTestId("flow-0")).Not.ToContainTextAsync("必須", new() { Timeout = 30000 });
        await page.GetByTestId("names-LearningJoints").GetByRole(AriaRole.Button).First.ClickAsync();
        await page.GetByTestId("insert-action").ClickAsync();
        await page.WaitForFunctionAsync("() => document.querySelector('[data-testid=learning-source]').value().includes('maxTorque: 50);\\n}')");
        await Shot(page, "12-流れから書く");
        await Replace(page, Code);
        await Expect(source).ToHaveAttributeAsync("data-errors", "0", new() { Timeout = 30000 });

        // ユニットとコードを保存し、コードを消してから読み込むと、戻る。
        var file = Path.Combine(AppFixture.Root.FullName, "scenes", "組の保存.uniphys-learn.json");
        // 前の実行が途中で失敗して残ったファイルがあると、上書きの確認が出るので、先に消す。
        File.Delete(file);
        await page.GetByTestId("learning-save").ClickAsync();
        await page.GetByTestId("file-name").FillAsync("組の保存");
        await page.GetByTestId("file-accept").ClickAsync();
        await Expect(page.GetByTestId("files")).ToHaveCountAsync(0);
        await Replace(page, "// 消した");
        await page.GetByTestId("learning-load").ClickAsync();
        await page.GetByTestId("file-name").WaitForAsync();
        await page.GetByTestId("entry").Filter(new() { HasText = "組の保存" }).ClickAsync();
        await page.GetByTestId("file-accept").ClickAsync();
        await page.WaitForFunctionAsync("code => document.querySelector('[data-testid=learning-source]').value() === code", Code.ReplaceLineEndings("\n"));
        File.Delete(file);

        foreach (var (id, value) in new[] { ("units", "8"), ("image", "8") })
        {
            await page.GetByTestId($"learning-{id}").FillAsync(value);
            await page.GetByTestId($"learning-{id}").BlurAsync();
        }
        // 入れた数がバックエンドに届いたことを確かめてから実行する。届かなければ、ここで失敗する。
        await Until(async () => await app.Learning.GetAsync(new()) is { Units: 8, ImageSize: 8 });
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

        // 学習結果を保存する。
        await page.GetByTestId("result-save").ClickAsync();
        await page.GetByTestId("file-name").FillAsync("結果の保存");
        await page.GetByTestId("file-accept").ClickAsync();
        await Expect(page.GetByTestId("files")).ToHaveCountAsync(0);
        var result = Path.Combine(AppFixture.Root.FullName, "scenes", "結果の保存.uniphys-policy.json");
        await page.GetByTestId("learning-stop").ClickAsync();
        await Expect(status).ToHaveCountAsync(0);

        // 読み込むと、学習していなくても、普段のシーンの体が動く。
        try
        {
            before = await frame.GetAttributeAsync("data-frame");
            await page.GetByTestId("inspect-scene").ClickAsync();
            await page.GetByTestId("result-load").ClickAsync();
            var results = page.GetByTestId("results-dialog");
            // 学習を止めた時に、学習結果が記録されている。
            await Expect(results.GetByTestId("results-run").First).ToBeVisibleAsync(new() { Timeout = 30000 });
            // チェックを付けた学習の記録を、グラフと表で見比べる。
            await results.GetByTestId("results-compare").First.CheckAsync();
            await Expect(results.GetByTestId("compare-reward").Locator("polyline")).ToHaveCountAsync(1);
            await Expect(results.GetByTestId("compare-settings")).ToBeVisibleAsync();
            await Shot(page, "learning-compare");
            await results.GetByTestId("results-compare").First.UncheckAsync();
            await Expect(results.GetByTestId("compare-view")).ToHaveCountAsync(0);
            await Shot(page, "7-学習結果の一覧");
            await results.GetByTestId("results-open").ClickAsync();
            await page.GetByTestId("entry").Filter(new() { HasText = "結果の保存" }).ClickAsync();
            await page.GetByTestId("file-accept").ClickAsync();
            var autonomy = page.GetByTestId("autonomy-status");
            await Expect(autonomy).ToContainTextAsync("自律動作中", new() { Timeout = 30000 });
            await Expect(frame).Not.ToHaveAttributeAsync("data-frame", before!);
            await Shot(page, "6-自律動作");
            await page.GetByTestId("autonomy-stop").ClickAsync();
            await Expect(autonomy).ToHaveCountAsync(0);

            // 一覧から選んでも動く。
            await page.GetByTestId("inspect-scene").ClickAsync();
            await page.GetByTestId("result-load").ClickAsync();
            await results.GetByTestId("results-run").First.ClickAsync();
            await Expect(autonomy).ToContainTextAsync("自律動作中", new() { Timeout = 30000 });
            await page.GetByTestId("autonomy-stop").ClickAsync();

            // 次の学習は、記録した学習結果を引き継いで始められる。
            await page.GetByTestId("inspect-scene").ClickAsync();
            await page.GetByTestId("learning-open").ClickAsync();
            await page.GetByTestId("learning-carry").ClickAsync();
            await Shot(page, "13-引き継ぐ結果を選ぶ");
            await results.GetByTestId("results-source").First.ClickAsync();
            await Expect(page.GetByTestId("learning-carry-name")).ToBeVisibleAsync();
            await Shot(page, "14-引き継ぐ結果を選んだ");
            await page.GetByTestId("learning-run").ClickAsync();
            await Expect(status).ToContainTextAsync(new Regex("8 ユニット  更新 [1-9]"), new() { Timeout = 60000 });
            await page.GetByTestId("learning-stop").ClickAsync();
            // 止めるのは進行中の更新が終わってから。負荷が高いと数秒かかる。
            await Expect(status).ToHaveCountAsync(0, new() { Timeout = 30000 });
            await page.GetByTestId("inspect-scene").ClickAsync();
            await page.GetByTestId("learning-open").ClickAsync();
            await page.GetByTestId("learning-carry-clear").ClickAsync();
            await Expect(page.GetByTestId("learning-carry-name")).ToHaveCountAsync(0);

            // 学習の計画を選ぶと、段階を順に学ぶ。
            await page.GetByTestId("learning-save").ClickAsync();
            await page.GetByTestId("file-name").FillAsync("計画の段階");
            await page.GetByTestId("file-accept").ClickAsync();
            await Expect(page.GetByTestId("files")).ToHaveCountAsync(0);
            var stage = Path.Combine(AppFixture.Root.FullName, "scenes", "計画の段階.uniphys-learn.json");
            var plan = Path.Combine(AppFixture.Root.FullName, "scenes", "計画の確認.uniphys-plan.json");
            await File.WriteAllTextAsync(plan, """{"stages":[{"name":"土台","setup":"計画の段階.uniphys-learn.json","rounds":2},{"name":"応用","setup":"計画の段階.uniphys-learn.json","rounds":1000}]}""");
            try
            {
                await page.GetByTestId("learning-plan").ClickAsync();
                await page.GetByTestId("entry").Filter(new() { HasText = "計画の確認" }).ClickAsync();
                await page.GetByTestId("file-accept").ClickAsync();
                await Expect(page.GetByTestId("learning-plan-stage")).ToHaveTextAsync("2/2 応用", new() { Timeout = 60000 });
                await Expect(status).ToContainTextAsync(new Regex("8 ユニット  更新 [1-9]"), new() { Timeout = 60000 });
                await Shot(page, "16-計画の実行");
                await page.GetByTestId("learning-stop").ClickAsync();
                await Expect(status).ToHaveCountAsync(0);
            }
            finally
            {
                File.Delete(stage);
                File.Delete(plan);
            }
            await page.GetByTestId("inspect-scene").ClickAsync();
            await page.GetByTestId("learning-open").ClickAsync();

            // 学習手法は SAC に替えられ、選んだ手法はユニットと一緒に残る。
            var method = page.GetByTestId("learning-method");
            await Expect(method).ToHaveValueAsync("ppo");
            await method.SelectOptionAsync("sac");
            await Shot(page, "15-手法をSACにする");
            await page.GetByTestId("learning-run").ClickAsync();
            await Expect(status).ToContainTextAsync(new Regex("8 ユニット  更新 [1-9]"), new() { Timeout = 60000 });
            await page.GetByTestId("learning-stop").ClickAsync();
            // 止めるのは進行中の更新が終わってから。負荷が高いと数秒かかる。
            await Expect(status).ToHaveCountAsync(0, new() { Timeout = 30000 });
            await page.GetByTestId("inspect-scene").ClickAsync();
            await page.GetByTestId("learning-open").ClickAsync();
            await Expect(method).ToHaveValueAsync("sac");
            await method.SelectOptionAsync("ppo");
            await Expect(method).ToHaveValueAsync("ppo");
            await page.GetByTestId("learning-close").ClickAsync();
            // 閉じる前に物を押すと、閉じた時に選択が消えるので、閉じ終えるのを待つ。
            await Expect(page.GetByTestId("learning-bar")).ToHaveCountAsync(0);

            // ロボットの無いシーンでは、学んだロボットを呼び出して動かす。
            var robot = page.GetByTestId("node").Filter(new() { HasText = "四足歩行ロボット" });
            await robot.First.ClickAsync();
            await page.GetByTestId("delete").ClickAsync();
            await Expect(robot).ToHaveCountAsync(0);
            await Shot(page, "8-ロボットを消したシーン");
            await page.GetByTestId("inspect-scene").ClickAsync();
            await page.GetByTestId("result-load").ClickAsync();
            await results.GetByTestId("results-run").First.ClickAsync();
            await Expect(autonomy).ToContainTextAsync("自律動作中", new() { Timeout = 30000 });
            await Expect(robot.First).ToBeVisibleAsync();
            await Shot(page, "9-呼び出して自律動作");
            await page.GetByTestId("autonomy-stop").ClickAsync();

            // 学んだ動きは体が持つ。体を保存して置くと付いていき、再生するとどちらも動く。
            var badges = page.Locator("[data-testid^=skill-]");
            await Expect(badges).ToHaveCountAsync(1);
            var saved = Path.Combine(AppFixture.Root.FullName, "scenes", "学んだ体.uniphys-group.json");
            try
            {
                await robot.First.ClickAsync(new() { Button = MouseButton.Right });
                await page.GetByTestId("context-save-group").ClickAsync();
                await page.GetByTestId("file-name").FillAsync("学んだ体");
                await page.GetByTestId("file-accept").ClickAsync();
                await Expect(page.GetByTestId("files")).ToHaveCountAsync(0);
                await page.GetByTestId("add").ClickAsync();
                await page.Locator("[data-testid=add-GroupFile], [data-testid=add-StructureFile]").First.ClickAsync();
                await page.GetByTestId("entry").Filter(new() { HasText = "学んだ体" }).ClickAsync();
                await page.GetByTestId("file-accept").ClickAsync();
                await Expect(badges).ToHaveCountAsync(2);
                await page.GetByTestId("menu-Simulation").ClickAsync();
                await page.GetByTestId("play").ClickAsync();
                await Expect(autonomy).ToContainTextAsync("自律動作中", new() { Timeout = 30000 });
                var shown = await frame.GetAttributeAsync("data-frame");
                await Expect(frame).Not.ToHaveAttributeAsync("data-frame", shown!);
                await Shot(page, "skill-2体が動く");
                await page.GetByTestId("autonomy-stop").ClickAsync();
                await Expect(autonomy).ToHaveCountAsync(0);

                // 持たせた動きは、学習の画面でも引き継がれる。
                await page.GetByTestId("inspect-scene").ClickAsync();
                await page.GetByTestId("learning-open").ClickAsync();
                await page.GetByTestId("learning-recopy").ClickAsync();
                await page.GetByTestId("learning-close").ClickAsync();
                // 閉じる前に物を押すと、閉じた時に選択が消えるので、閉じ終えるのを待つ。
                await Expect(page.GetByTestId("learning-bar")).ToHaveCountAsync(0);
                await robot.First.ClickAsync(new() { Button = MouseButton.Right });
                await Shot(page, "skill-メニュー");
                await page.GetByTestId("context-delete").ClickAsync();
                await Expect(badges).ToHaveCountAsync(1);
                await page.GetByTestId("inspect-scene").ClickAsync();
                await page.GetByTestId("learning-open").ClickAsync();
                await page.GetByTestId("learning-recopy").ClickAsync();
                // 持っている動きは、直前に SAC で学んだもの。手法が違えば、理由と直し方を知らせる。
                await page.GetByTestId("learning-run").ClickAsync();
                await Expect(page.GetByText("学んだ動きを外す").First).ToBeVisibleAsync(new() { Timeout = 30000 });
                await page.GetByTestId("learning-method").SelectOptionAsync("sac");
                await page.GetByTestId("learning-run").ClickAsync();
                await Expect(page.GetByTestId("learning-inherited")).ToBeVisibleAsync(new() { Timeout = 60000 });
                await Expect(status).ToContainTextAsync(new Regex("8 ユニット  更新 [1-9]"), new() { Timeout = 60000 });
                await Shot(page, "skill-引き継いで学習");
                await page.GetByTestId("learning-stop").ClickAsync();
                await Expect(status).ToHaveCountAsync(0);
            }
            finally
            {
                File.Delete(saved);
            }
        }
        finally
        {
            File.Delete(result);
        }
    }

    [Fact]
    public async Task 水中の学習の進捗表示に流体と式の水の差が出る()
    {
        var page = await app.Open();
        await app.Scenes.LoadSceneAsync(new() { Path = Path.Combine(AppFixture.Root.FullName, "scenes", "learning", "swimmer.uniphys-learn.json") });
        await page.SetViewportSizeAsync(1280, 720);
        await Expect(page.GetByTestId("node").First).ToBeVisibleAsync();
        await Shot(page, "water-1-シーン");
        await page.GetByTestId("inspect-scene").ClickAsync();
        await page.GetByTestId("learning-open").ClickAsync();
        await page.GetByTestId("learning-units").FillAsync("8");
        await page.GetByTestId("learning-units").BlurAsync();
        await Expect(page.GetByTestId("learning-fluid")).Not.ToBeCheckedAsync();
        await Shot(page, "water-0-学習設定");
        await page.GetByTestId("learning-run").ClickAsync();
        await Expect(page.GetByTestId("learning-status")).ToContainTextAsync(new Regex("更新 [1-9]"), new() { Timeout = 30000 });
        // 学習結果を保存してシーンで動かすと、流体と式の水の差が下に出る。
        await page.GetByTestId("result-save").ClickAsync();
        await page.GetByTestId("file-name").FillAsync("泳ぎの保存");
        await page.GetByTestId("file-accept").ClickAsync();
        await Expect(page.GetByTestId("files")).ToHaveCountAsync(0);
        var result = Path.Combine(AppFixture.Root.FullName, "scenes", "learning", "泳ぎの保存.uniphys-policy.json");
        await page.GetByTestId("learning-stop").ClickAsync();
        await Expect(page.GetByTestId("learning-status")).ToHaveCountAsync(0);
        try
        {
            await page.GetByTestId("inspect-scene").ClickAsync();
            await page.GetByTestId("result-load").ClickAsync();
            await page.GetByTestId("results-dialog").GetByTestId("results-open").ClickAsync();
            await page.GetByTestId("entry").Filter(new() { HasText = "泳ぎの保存" }).ClickAsync();
            await page.GetByTestId("file-accept").ClickAsync();
            await Expect(page.GetByTestId("fluid-check")).ToBeVisibleAsync(new() { Timeout = 20000 });
            // 流体の計算は CPU では実時間より遅いので、少し進んで差が出てから撮る。
            if (Environment.GetEnvironmentVariable("UNIPHYS_SHOTS") is { Length: > 0 })
                await Task.Delay(8000);
            await Shot(page, "water-2-差の表示");
            // 「近似」タブに、学習の水が式であることを示す。
            await page.GetByTestId("StatApproximation").ClickAsync();
            await Expect(page.GetByTestId("approximations")).ToContainTextAsync("学習の水");
            await Shot(page, "water-3-近似");
            await page.GetByTestId("autonomy-stop").ClickAsync();
        }
        finally
        {
            File.Delete(result);
        }
    }

    [Fact]
    public async Task 学習中の体に指示を与える()
    {
        var page = await app.Open();
        await app.Scenes.LoadSceneAsync(new() { Path = Path.Combine(AppFixture.Root.FullName, "scenes", "learning", "follow-angle.uniphys-learn.json") });
        await page.SetViewportSizeAsync(1280, 720);
        await Expect(page.GetByTestId("node").First).ToBeVisibleAsync();
        await page.GetByTestId("inspect-scene").ClickAsync();
        await page.GetByTestId("learning-open").ClickAsync();
        await page.GetByTestId("learning-run").ClickAsync();
        await Expect(page.GetByTestId("learning-status")).ToBeVisibleAsync(new() { Timeout = 30000 });
        var watch = page.GetByTestId("learning-watch");
        if (await watch.GetAttributeAsync("aria-pressed") != "true")
            await watch.ClickAsync();
        var slider = page.GetByTestId("command-angle-0");
        await Expect(slider).ToBeVisibleAsync();
        await slider.FillAsync("1.5");
        await Expect(page.GetByTestId("command-value-angle-0")).ToHaveTextAsync("1.50");
        await page.GetByTestId("learning-stop").ClickAsync();
        await Expect(page.GetByTestId("commands")).ToHaveCountAsync(0);
    }

    [Fact]
    public async Task 関節の無い物に力を出させる行動を画面から加えて学ぶ()
    {
        var page = await app.Open();
        await app.Scenes.LoadSceneAsync(new() { Path = Path.Combine(AppFixture.Root.FullName, "scenes", "learning", "push-car.uniphys-learn.json") });
        await page.SetViewportSizeAsync(1280, 720);
        await Expect(page.GetByTestId("node").First).ToBeVisibleAsync();
        await page.GetByTestId("inspect-scene").ClickAsync();
        await page.GetByTestId("learning-open").ClickAsync();
        var source = page.GetByTestId("learning-source");
        await page.GetByTestId("learning-tab-code").ClickAsync();
        await Expect(source).ToHaveAttributeAsync("data-errors", "0", new() { Timeout = 30000 });
        await page.GetByTestId("names-LearningBodies").GetByRole(AriaRole.Button, new() { Name = "Car" }).ClickAsync();
        await Shot(page, "push-1-物を選ぶ");
        await page.GetByTestId("insert-spin").ClickAsync();
        await page.WaitForFunctionAsync("() => document.querySelector('[data-testid=learning-source]').value().includes('.Spin(\\\"Car\\\", maxTorque: 1);')");
        await Expect(source).ToHaveAttributeAsync("data-errors", "0", new() { Timeout = 30000 });
        await page.GetByTestId("insert-push").ClickAsync();
        await page.WaitForFunctionAsync("() => document.querySelector('[data-testid=learning-source]').value().includes('.Push(\\\"Car\\\", maxForce: 5);')");
        await Expect(source).ToHaveAttributeAsync("data-errors", "0", new() { Timeout = 30000 });
        await Shot(page, "push-2-行動に加えた");
        await page.GetByTestId("learning-units").FillAsync("16");
        await page.GetByTestId("learning-units").BlurAsync();
        await page.GetByTestId("learning-run").ClickAsync();
        await Expect(page.GetByTestId("learning-status")).ToContainTextAsync(new Regex("更新 [1-9]"), new() { Timeout = 30000 });
        await page.GetByTestId("learning-stop").ClickAsync();
        await Expect(page.GetByTestId("learning-status")).ToHaveCountAsync(0);
    }

    [Fact]
    public async Task 学習済みの泳ぐロボットは再生で動き_確かめタブで高さを見られる()
    {
        var page = await app.Open();
        await app.Scenes.LoadSceneAsync(new() { Path = Path.Combine(AppFixture.Root.FullName, "scenes", "md-swimmer.uniphys.json") });
        await page.SetViewportSizeAsync(1280, 720);
        await Expect(page.GetByTestId("node").First).ToBeVisibleAsync();
        await page.GetByTestId("quick-play").ClickAsync();
        await Expect(page.GetByTestId("fluid-check")).ToBeVisibleAsync(new() { Timeout = 20000 });
        if (Environment.GetEnvironmentVariable("UNIPHYS_SHOTS") is { Length: > 0 })
            await Task.Delay(9000);
        await Shot(page, "sample-1-学習済み");
        await page.GetByTestId("autonomy-stop").ClickAsync();

        // 学んだ動きを持たない同じシーンを再生すると、流体の中の体の高さが、理論の線と重なって出る。
        await app.Scenes.LoadSceneAsync(new() { Path = Path.Combine(AppFixture.Root.FullName, "scenes", "learning", "swimmer.uniphys-learn.json") });
        await page.GetByTestId("StatCheck").ClickAsync();
        await page.GetByTestId("quick-play").ClickAsync();
        await Expect(page.GetByTestId("stats")).ToContainTextAsync("頭の高さ", new() { Timeout = 15000 });
        if (Environment.GetEnvironmentVariable("UNIPHYS_SHOTS") is { Length: > 0 })
            await Task.Delay(12000);
        await Shot(page, "sample-2-確かめ");
        await page.GetByTestId("quick-pause").ClickAsync();
    }

    [Fact]
    public async Task 学習済みのドローンは再生で飛び_確かめタブで高さを見られる()
    {
        var page = await app.Open();
        await app.Scenes.LoadSceneAsync(new() { Path = Path.Combine(AppFixture.Root.FullName, "scenes", "md-flyer.uniphys.json") });
        await page.SetViewportSizeAsync(1280, 720);
        await Expect(page.GetByTestId("node").First).ToBeVisibleAsync();
        await page.GetByTestId("StatCheck").ClickAsync();
        await page.GetByTestId("quick-play").ClickAsync();
        await Expect(page.GetByTestId("stats")).ToContainTextAsync("ドローンの高さ", new() { Timeout = 25000 });
        if (Environment.GetEnvironmentVariable("UNIPHYS_SHOTS") is { Length: > 0 })
            await Task.Delay(40000);
        await Shot(page, "flyer-1-確かめ");
        await page.GetByTestId("autonomy-stop").ClickAsync();
    }
}
