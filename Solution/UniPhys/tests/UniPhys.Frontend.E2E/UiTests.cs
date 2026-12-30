using System.Text.RegularExpressions;
using System.Xml.Linq;
using Microsoft.Playwright;
using UniPhys.Contracts;
using static Microsoft.Playwright.Assertions;

namespace UniPhys.Frontend.E2E;

public class UiTests(AppFixture app) : IClassFixture<AppFixture>
{
    private static ILocator Node(IPage page, string name) => page.GetByTestId("node").Filter(new() { HasText = name });

    /// <summary>「追加」で物を加え、それが選ばれてプロパティに出るまで待つ。</summary>
    /// <remarks>一覧に並ぶのは選ばれるより先のことがある。すぐ次の操作をすると、欄がまだ無いか、前に選んでいた物を変えてしまう。</remarks>
    private async Task Add(IPage page, string kind)
    {
        async Task<IReadOnlyList<NodeData>> Nodes() => [.. (await app.Scenes.GetSceneAsync(new())).Nodes];
        var before = (await Nodes()).Select(n => n.Id).ToHashSet();
        var count = await page.GetByTestId("node").CountAsync();
        await page.GetByTestId("add").ClickAsync();
        await page.GetByTestId($"add-{kind}").ClickAsync();
        await Expect(page.GetByTestId("node")).ToHaveCountAsync(count + 1);
        await Expect(page.GetByTestId("object-name")).ToHaveTextAsync((await Nodes()).Single(n => !before.Contains(n.Id)).Name);
    }

    /// <summary>画面を通さずに物を X の位置へ動かし、画面がそれを受け取るまで待つ。</summary>
    /// <remarks>受け取る前に画面から編集すると、古いシーンへの編集として断られる。</remarks>
    private async Task MoveOutside(IPage page, string name, double x)
    {
        var scene = await app.Scenes.GetSceneAsync(new());
        var moved = await app.Scenes.EditAsync(new() { Edits = { new EditItem { SetTransform = new() { Id = scene.Nodes.Single(n => n.Name == name).Id, Position = new() { X = x } } } }, BaseRevision = scene.Revision });
        Assert.Equal(UniPhys.Contracts.Status.Applied, moved.Status);
        await Node(page, name).ClickAsync();
        await Expect(page.GetByTestId("position.x")).ToHaveValueAsync(x.ToString(System.Globalization.CultureInfo.InvariantCulture));
    }

    private static async Task Context(IPage page, ILocator node, string action)
    {
        await node.ClickAsync(new() { Button = MouseButton.Right });
        await page.GetByTestId($"context-{action}").ClickAsync();
    }

    private static async Task Menu(IPage page, string menu, string item)
    {
        await page.GetByTestId($"menu-{menu}").ClickAsync();
        await page.GetByTestId(item).ClickAsync();
    }

    private async Task<NodeData> Get(string name) => (await app.Scenes.GetSceneAsync(new())).Nodes.Single(n => n.Name == name);

    /// <summary>最新のシーンが領域の実寸で表示されるまで待ち、画面の中央の位置を返す。</summary>
    /// <summary>操作の結果が画像に写るまで待つ。変化がなければ新しい画像は届かないため、しばらく届かなくなったら写ったとみなす。</summary>
    private static async Task Still(IPage page)
    {
        // CPU では1枚の描画に1秒近くかかることがある。
        for (var (last, quiet) = ("", 0); quiet < 12; quiet++)
        {
            var frame = await page.Locator("canvas").GetAttributeAsync("data-frame") ?? "";
            if (frame != last)
                (last, quiet) = (frame, 0);
            await page.WaitForTimeoutAsync(100);
        }
    }

    private async Task<(float X, float Y)> Settle(IPage page)
    {
        var revision = (await app.Scenes.GetSceneAsync(new())).Revision;
        await page.WaitForFunctionAsync("""
            revision => {
                const canvas = document.querySelector('canvas'), host = canvas.parentElement;
                return Number(canvas.dataset.revision) >= revision && canvas.width === host.clientWidth && canvas.height === host.clientHeight;
            }
            """, revision);
        var box = (await page.Locator("canvas").BoundingBoxAsync())!;
        return (box.X + box.Width / 2, box.Y + box.Height / 2);
    }

    /// <summary>キー操作で、削除して、元に戻し、Esc で開いた画面を閉じられる。名前の欄では、Delete は文字を消すだけ。</summary>
    [Fact]
    public async Task Keys_delete_undo_and_close_dialogs()
    {
        var page = await app.Open();
        await Add(page, "Sphere");
        await page.GetByTestId("node").First.ClickAsync();
        await page.Keyboard.PressAsync("F2");
        await page.GetByTestId("rename").PressAsync("Delete");
        await page.GetByTestId("rename").PressAsync("Tab");
        await Expect(page.GetByTestId("node")).ToHaveCountAsync(1);
        await page.GetByTestId("node").First.ClickAsync();
        await page.Keyboard.PressAsync("Delete");
        await Expect(page.GetByTestId("node")).ToHaveCountAsync(0);
        await page.Keyboard.PressAsync("Control+z");
        await Expect(page.GetByTestId("node")).ToHaveCountAsync(1);
        await page.Keyboard.PressAsync("Control+y");
        await Expect(page.GetByTestId("node")).ToHaveCountAsync(0);
        await Menu(page, "Edit", "undo");
        await Expect(page.GetByTestId("node")).ToHaveCountAsync(1);
        await page.Keyboard.PressAsync("Control+o");
        await Expect(page.Locator(".modal").First).ToBeVisibleAsync();
        await page.Keyboard.PressAsync("Escape");
        await Expect(page.Locator(".modal")).ToHaveCountAsync(0);
    }

    /// <summary>右クリックした物への操作は、低い画面でも、スクロールせずに押せる。</summary>
    [Fact]
    public async Task Object_actions_are_visible_in_the_context_menu_of_a_group()
    {
        var page = await app.Open();
        await Add(page, "Group");
        await page.GetByTestId("node").First.ClickAsync(new() { Button = MouseButton.Right });
        foreach (var action in new[] { "delete", "rename", "group", "add", "structure", "save-group", "save-joined" })
            await Expect(page.GetByTestId($"context-{action}")).ToBeInViewportAsync(new() { Ratio = 1 });
    }

    /// <summary>「照明」の種類「面」は、形のある物だけで選べる。</summary>
    [Fact]
    public async Task Area_light_is_offered_only_to_objects_with_a_shape()
    {
        var page = await app.Open();
        async Task AddLight()
        {
            await page.GetByTestId("trait-choice").SelectOptionAsync("light");
            await page.GetByTestId("trait-add").ClickAsync();
        }
        await Add(page, "Sphere");
        await AddLight();
        await page.GetByTestId("light.kind").SelectOptionAsync("area");
        await Expect(page.GetByTestId("light.kind")).ToHaveValueAsync("area");
        await Expect(page.GetByTestId("light.kind").Locator("option")).ToHaveCountAsync(3);
        await Add(page, "Light");
        await page.GetByTestId("tab-light").ClickAsync();
        await Expect(page.GetByTestId("light.kind").Locator("option")).ToHaveCountAsync(2);
    }

    [Fact]
    public async Task Objects_can_be_selected_together_duplicated_and_edited_at_once()
    {
        var page = await app.Open();
        await Add(page, "Box");
        await Add(page, "Sphere");
        // 加えた物は床に乗り、重ならない。
        var (box, ball) = (await Get("直方体01"), await Get("球体01"));
        Assert.Equal(0.5, box.Position.Z, 6);
        Assert.Equal(0.5, ball.Position.Z, 6);
        Assert.True(ball.Position.X > box.Position.X + 1);

        // Shift で範囲を選び、複製すると、写しが元と重ならない所にできて、写しが選ばれる。
        await Node(page, "直方体01").ClickAsync(new() { Modifiers = [KeyboardModifier.Shift] });
        await Expect(page.GetByTestId("multi-note")).ToContainTextAsync("2");
        await page.GetByTestId("duplicate").ClickAsync();
        await Expect(page.GetByTestId("node")).ToHaveCountAsync(4);
        // 選択が写しに移るまで待つ。
        await Expect(Node(page, "直方体02")).ToHaveAttributeAsync("aria-selected", "true");
        await Expect(page.Locator("[data-testid=node][aria-selected=true]")).ToHaveCountAsync(2);
        var copies = (await app.Scenes.GetSceneAsync(new())).Nodes.Where(n => n.Name is not ("直方体01" or "球体01")).ToList();
        Assert.All(copies, c => Assert.True(c.Position.X > ball.Position.X));

        // まとめて選んでいれば、値の変更はすべてに適用し、変えていない成分は保つ。
        await page.GetByTestId("position.y").FillAsync("3");
        await page.GetByTestId("position.y").PressAsync("Enter");
        await Expect(page.GetByTestId("position.y")).ToHaveValueAsync("3");
        // 欄の値は入力した時点で変わるので、待つ目印にならない。シーンに届くまで待つ。
        async Task<List<NodeData>> Copies() => (await app.Scenes.GetSceneAsync(new())).Nodes.Where(n => copies.Any(c => c.Id == n.Id)).ToList();
        var after = await Copies();
        for (var i = 0; i < 100 && after.Any(n => n.Position.Y != 3); i++)
        {
            await page.WaitForTimeoutAsync(100);
            after = await Copies();
        }
        Assert.All(after, n => Assert.Equal(3, n.Position.Y));
        Assert.Equal(2, after.Select(n => n.Position.X).Distinct().Count());

        // 描画領域の右クリックで、一覧と同じメニューが出る。
        var view = (await page.GetByTestId("viewport").BoundingBoxAsync())!;
        await Still(page);
        await page.Mouse.ClickAsync(view.X + 30, view.Y + view.Height - 30, new() { Button = MouseButton.Right });
        await Expect(page.GetByTestId("context")).ToBeVisibleAsync();
        await page.CloseAsync();
    }

    [Fact]
    public async Task Layout_follows_the_design_and_language_switches()
    {
        var page = await app.Open();
        async Task<LocatorBoundingBoxResult> Box(string id) => (await page.GetByTestId(id).BoundingBoxAsync())!;
        var (tree, viewport, stats, inspector) = (await Box("tree"), await Box("viewport"), await Box("stats"), await Box("inspector"));
        // 左が一覧、中央が描画領域と下の欄、右が選択オブジェクトとシーンの欄。
        Assert.True(tree.X < viewport.X && viewport.Y < stats.Y && viewport.X < inspector.X);
        Assert.True(viewport.Width > 400 && inspector.X + inspector.Width <= 1000);

        await Expect(page.GetByTestId("menu-File")).ToHaveTextAsync("ファイル");
        await Menu(page, "View", "language-en");
        await Expect(page.GetByTestId("menu-File")).ToHaveTextAsync("File");
        await Add(page, "Sphere");
        await page.GetByTestId("tab-shape").ClickAsync();
        await Expect(page.GetByTestId("properties")).ToContainTextAsync("Radius");
        await Menu(page, "View", "language-ja");
        await Expect(page.GetByTestId("properties")).ToContainTextAsync("半径");
        await page.CloseAsync();
    }

    [Fact]
    public async Task Tree_supports_rename_group_unify_drag_duplicate_and_delete()
    {
        var page = await app.Open();
        await Add(page, "Sphere");
        await Add(page, "Box");
        await Context(page, Node(page, "球体01"), "rename");
        await page.GetByTestId("rename").FillAsync("ボール");
        await page.GetByTestId("rename").PressAsync("Enter");
        await Expect(Node(page, "ボール")).ToBeVisibleAsync();

        await Context(page, Node(page, "ボール"), "group");
        await Expect(page.GetByTestId("node")).ToHaveCountAsync(3);
        await Node(page, "直方体01").DragToAsync(Node(page, "グループ"));
        await Expect(Node(page, "直方体01")).ToHaveAttributeAsync("style", new Regex("22px"));
        var group = await Get("グループ");
        Assert.Equal(group.Id, (await Get("直方体01")).Parent);

        await Context(page, Node(page, "グループ"), "unified");
        await Expect(Node(page, "グループ").Locator(".badge")).ToBeVisibleAsync();
        await page.GetByTestId("duplicate").ClickAsync();
        await Expect(page.GetByTestId("node")).ToHaveCountAsync(6);
        await page.GetByTestId("delete").ClickAsync();
        await Expect(page.GetByTestId("node")).ToHaveCountAsync(3);
        await page.CloseAsync();
    }

    [Fact]
    public async Task Groups_and_hulls_are_saved_and_added_from_the_parts_folder()
    {
        var page = await app.Open();
        await Add(page, "Sphere");
        await Context(page, Node(page, "球体01"), "group");
        await Expect(page.GetByTestId("node")).ToHaveCountAsync(2);
        async Task Save(string action, string name, string done)
        {
            await Context(page, Node(page, "グループ").First, action);
            await Expect(page.GetByTestId("folder")).ToHaveValueAsync(app.Parts);
            await Expect(page.GetByTestId("file-name")).ToHaveValueAsync("グループ");
            await page.GetByTestId("file-name").FillAsync(name);
            // つなぐ太さは、なめらかにつなぐ時だけ選べる。初めは標準。
            await Expect(page.GetByTestId("file-choice-2")).ToHaveCountAsync(action == "save-joined" ? 1 : 0);
            if (action == "save-joined")
            {
                await Expect(page.GetByTestId("file-choice-1")).ToBeCheckedAsync();
                await page.GetByTestId("file-choice-2").CheckAsync();
            }
            await page.GetByTestId("file-accept").ClickAsync();
            // 輪郭を作る計算は、混んだ環境では数秒かかる。
            await Expect(page.GetByTestId("notice")).ToContainTextAsync(done, new() { Timeout = 15_000 });
        }
        await Save("save-group", "玉", "グループを保存しました");
        await Save("save-hull", "包み", "凸包メッシュを保存しました");
        await Save("save-outline", "輪郭", "輪郭メッシュを保存しました");
        await Save("save-joined", "つなぎ", "つないだメッシュを保存しました");
        Assert.Equal(["つなぎ.stl", "包み.stl", "玉.uniphys-group.json", "輪郭.stl"], Directory.GetFiles(app.Parts).Select(Path.GetFileName).Order(StringComparer.Ordinal));

        async Task Choose(string name)
        {
            await page.GetByTestId("entry").Filter(new() { HasText = name }).ClickAsync();
            await page.GetByTestId("file-accept").ClickAsync();
        }
        for (var count = 4; count <= 6; count += 2)
        {
            await page.GetByTestId("add").ClickAsync();
            await page.GetByTestId("add-GroupFile").ClickAsync();
            await Choose("玉");
            await Expect(page.GetByTestId("node")).ToHaveCountAsync(count);
        }
        await Expect(page.GetByTestId("object-name")).ToHaveTextAsync("グループ 3");
        await page.GetByTestId("tree").Locator(".tail").ClickAsync();
        await page.GetByTestId("add").ClickAsync();
        await page.GetByTestId("add-Mesh").ClickAsync();
        await Expect(page.GetByTestId("folder")).ToHaveValueAsync(app.Parts);
        await Choose("包み");
        await Expect(page.GetByTestId("node")).ToHaveCountAsync(7);
        await page.CloseAsync();
    }

    [Fact]
    public async Task Objects_are_joined_from_the_context_menu()
    {
        var page = await app.Open();
        await Add(page, "Box");
        await Add(page, "Box");
        await MoveOutside(page, "直方体02", 1);
        await Context(page, Node(page, "直方体02"), "joint-hinge");
        await Expect(page.GetByTestId("node")).ToHaveCountAsync(3);
        await Expect(page.GetByTestId("object-name")).ToHaveTextAsync("関節01");
        // 種類や動く範囲をすぐ変えられるように、「関節」のタブを開いてある。
        await Expect(page.GetByTestId("joint.kind")).ToHaveValueAsync("hinge");
        await Expect(page.GetByTestId("joint.high")).ToHaveCountAsync(0);
        await page.GetByTestId("joint.turnRange").SelectOptionAsync("limited");
        await Expect(page.GetByTestId("joint.high")).ToHaveValueAsync("45");
        await page.GetByTestId("joint.kind").SelectOptionAsync("ball");
        await Expect(page.GetByTestId("joint.high")).ToHaveCountAsync(0);
        await Context(page, Node(page, "直方体02"), "joint-ball");
        await Expect(page.GetByTestId("notice")).ToContainTextAsync("ありません");
        await page.GetByTestId("quick-play").ClickAsync();
        await Expect(page.GetByTestId("run-state")).ToContainTextAsync("実行中");
        await page.CloseAsync();
    }

    [Fact]
    public async Task Fixed_joint_moves_the_joined_object_from_the_panel()
    {
        var page = await app.Open();
        await Add(page, "Box");
        await Add(page, "Box");
        await MoveOutside(page, "直方体02", 1);
        await Context(page, Node(page, "直方体02"), "joint-hinge");
        await Expect(page.GetByTestId("joint.fix")).ToHaveValueAsync("off");
        await Context(page, Node(page, "関節01"), "fix");
        await Expect(page.GetByTestId("joint.fix")).ToHaveValueAsync("on");
        await page.GetByTestId("joint.turnRange").SelectOptionAsync("limited");
        await page.GetByTestId("joint.turnStart").FillAsync("90");
        await page.GetByTestId("joint.turnStart").PressAsync("Enter");
        await Expect(page.GetByTestId("joint.turnStart")).ToHaveValueAsync("45");
        var turned = (await app.Scenes.GetSceneAsync(new())).Nodes.Single(n => n.Name == "直方体02");
        Assert.Equal(Math.PI / 4, Math.Abs(turned.Euler.Y), 1e-6);
        await Context(page, Node(page, "直方体02"), "unfix");
        await Node(page, "関節01").ClickAsync();
        await Expect(page.GetByTestId("joint.fix")).ToHaveValueAsync("off");
        await page.CloseAsync();
    }

    [Fact]
    public async Task Properties_are_edited_validated_and_traits_added()
    {
        var page = await app.Open();
        await Add(page, "Sphere");
        await page.GetByTestId("position.z").FillAsync("1.5");
        await page.GetByTestId("position.z").PressAsync("Enter");
        await Expect(page.GetByTestId("current-state")).ToContainTextAsync("0, 0, 1.5");
        await page.GetByTestId("rotation.x").FillAsync("90");
        await page.GetByTestId("rotation.x").PressAsync("Tab");
        await Expect(page.GetByTestId("current-state")).ToContainTextAsync("90, 0, 0");

        await page.GetByTestId("tab-shape").ClickAsync();
        await page.GetByTestId("shape.radius").FillAsync("-1");
        await page.GetByTestId("shape.radius").PressAsync("Enter");
        await Expect(page.GetByTestId("shape.radius-error")).ToContainTextAsync("現在の値: 0.5");
        await Expect(page.GetByTestId("shape.radius")).ToHaveValueAsync("-1");
        await page.GetByTestId("shape.kind").SelectOptionAsync("torus");
        await Expect(page.GetByTestId("shape.majorRadius")).ToBeVisibleAsync();
        await Expect(page.GetByTestId("shape.radius")).ToHaveCountAsync(0);

        await page.GetByTestId("inspect-scene").ClickAsync();
        await page.GetByTestId("group-lighting").ClickAsync();
        await Expect(page.GetByTestId("ambient-light")).Not.ToBeCheckedAsync();
        await page.GetByTestId("ambient-light").CheckAsync();
        await Expect(page.GetByTestId("ambient-light")).ToBeCheckedAsync();
        await Expect(page.GetByTestId("indirect-light")).Not.ToBeCheckedAsync();
        await page.GetByTestId("indirect-light").CheckAsync();
        await Expect(page.GetByTestId("indirect-light")).ToBeCheckedAsync();

        await page.GetByTestId("inspect-object").ClickAsync();
        await page.GetByTestId("trait-choice").SelectOptionAsync("camera");
        await page.GetByTestId("trait-add").ClickAsync();
        await Expect(page.GetByTestId("camera.fov")).ToHaveValueAsync("45");
        await Expect(page.GetByTestId("camera.axis")).ToHaveValueAsync("+y");
        await page.GetByTestId("camera.follow").SelectOptionAsync("point");
        await Expect(page.GetByTestId("camera.axis")).ToHaveCountAsync(0);
        await page.GetByTestId("camera.point.x").FillAsync("2");
        await page.GetByTestId("camera.point.x").PressAsync("Enter");
        await page.GetByTestId("camera.follow").SelectOptionAsync("lookAt");
        await Expect(page.GetByTestId("camera.target")).ToHaveValueAsync("");
        await page.GetByTestId("camera.follow").SelectOptionAsync("point");
        await Expect(page.GetByTestId("camera.point.x")).ToHaveValueAsync("2");
        await Expect(page.GetByTestId("camera")).ToHaveCountAsync(2);
        await page.GetByTestId("inspect-scene").ClickAsync();
        await page.GetByTestId("camera").Nth(1).ClickAsync();
        await Expect(page.GetByTestId("camera").Nth(1)).ToHaveAttributeAsync("aria-selected", "true");
        await page.GetByTestId("inspect-object").ClickAsync();
        await page.GetByTestId("trait-remove").ClickAsync();
        await Expect(page.GetByTestId("camera")).ToHaveCountAsync(1);
        await page.CloseAsync();
    }

    /// <summary>前の編集の結果を待たずに続けて編集しても、断られず、前の変更も消えない。</summary>
    [Fact]
    public async Task Edits_in_quick_succession_are_all_applied()
    {
        var page = await app.Open();
        await Add(page, "Sphere");
        await page.GetByTestId("inspect-scene").ClickAsync();
        await page.GetByTestId("group-gravity").ClickAsync();
        await page.GetByTestId("inspect-object").ClickAsync();
        const string change = """
            values => {
                for (const [id, value] of values) {
                    const input = document.querySelector(`[data-testid="${id}"]`);
                    input.value = value;
                    input.dispatchEvent(new Event('change', { bubbles: true }));
                }
            }
            """;
        await page.EvaluateAsync(change, new[] { new[] { "position.x", "1" }, ["position.y", "2"], ["position.z", "3"], ["gravity.x", "4"], ["gravity.y", "5"] });
        await Expect(page.GetByTestId("gravity.y")).ToHaveValueAsync("5");
        await Expect(page.GetByTestId("current-state")).ToContainTextAsync("1, 2, 3");
        // 欄の値は入力した時点で変わるので、待つ目印にならない。最後の編集がシーンに届くまで待つ。
        var scene = await app.Scenes.GetSceneAsync(new());
        for (var i = 0; i < 100 && scene.Gravity.Y != 5; i++)
        {
            await page.WaitForTimeoutAsync(100);
            scene = await app.Scenes.GetSceneAsync(new());
        }
        Assert.Equal((1, 2, 3), (scene.Nodes[0].Position.X, scene.Nodes[0].Position.Y, scene.Nodes[0].Position.Z));
        Assert.Equal((4, 5), (scene.Gravity.X, scene.Gravity.Y));
        // 前の欄が確定しても、次の欄に入力を続けられる。
        await page.GetByTestId("position.x").FillAsync("6");
        await page.GetByTestId("position.x").PressAsync("Tab");
        await Expect(page.GetByTestId("current-state")).ToContainTextAsync("6, 2, 3");
        await Expect(page.GetByTestId("position.y")).ToBeFocusedAsync();
        await page.CloseAsync();
    }

    /// <summary>使われなかった編集の値は、選択欄に残らない。</summary>
    [Fact]
    public async Task Refused_choice_returns_to_the_current_value()
    {
        var page = await app.Open();
        await Add(page, "Sphere");
        await page.GetByTestId("inspect-scene").ClickAsync();
        await page.GetByTestId("group-gravity").ClickAsync();
        await page.GetByTestId("gravity-preset").SelectOptionAsync("GravityMoon");
        await Expect(page.GetByTestId("gravity.z")).ToHaveValueAsync("-1.62");
        await app.Simulation.ControlAsync(new() { Action = ControlRequest.Types.Action.Step });
        await page.GetByTestId("gravity-preset").SelectOptionAsync("GravityMars");
        await page.GetByTestId("confirm-cancel").ClickAsync();
        await Expect(page.GetByTestId("gravity-preset")).ToHaveValueAsync("GravityMoon");
        await page.CloseAsync();
    }

    [Fact]
    public async Task Viewport_orbits_and_keeps_square_pixels_when_resized()
    {
        var page = await app.Open();
        var (x, y) = await Settle(page);
        var before = await page.Locator("canvas").GetAttributeAsync("data-frame");
        var state = (await app.Scenes.GetSceneAsync(new())).Revision;
        await page.Mouse.MoveAsync(x, y);
        await page.Mouse.DownAsync();
        await page.Mouse.MoveAsync(x + 80, y + 20, new() { Steps = 6 });
        await page.Mouse.UpAsync();
        await Expect(page.Locator("canvas")).Not.ToHaveAttributeAsync("data-frame", before!);
        Assert.Equal(state, (await app.Scenes.GetSceneAsync(new())).Revision);

        await page.SetViewportSizeAsync(1300, 640);
        await Settle(page);
        var ratio = await page.EvaluateAsync<double[]>("() => { const c = document.querySelector('canvas'), b = c.getBoundingClientRect(), h = c.parentElement; return [b.width / c.width, b.height / c.height, c.width / h.clientWidth]; }");
        Assert.Equal(ratio[0], ratio[1], 2);
        Assert.Equal(1, ratio[2], 2);
        await page.CloseAsync();
    }

    [Fact]
    public async Task Mouse_buttons_and_keys_move_the_view()
    {
        var page = await app.Open();
        await Add(page, "Sphere");
        var (x, y) = await Settle(page);
        // クリックで球が選ばれるかどうかで、球が写っている場所を確かめる。
        async Task Expects(bool hit, float px, float py)
        {
            await Still(page);
            await page.GetByTestId("tree").Locator(".tail").ClickAsync();
            await Expect(page.GetByTestId("object-name")).ToHaveCountAsync(0);
            await page.Mouse.ClickAsync(px, py);
            if (hit)
                await Expect(page.GetByTestId("object-name")).ToHaveTextAsync("球体01");
            else
            {
                await page.WaitForTimeoutAsync(300);
                await Expect(page.GetByTestId("object-name")).ToHaveCountAsync(0);
            }
        }
        async Task Drag(MouseButton button, float dx, float dy)
        {
            // 選択を外し、ハンドルをつかまないようにする。
            await page.GetByTestId("tree").Locator(".tail").ClickAsync();
            await Expect(page.GetByTestId("object-name")).ToHaveCountAsync(0);
            await page.WaitForTimeoutAsync(300);
            await page.Mouse.MoveAsync(x, y);
            await page.Mouse.DownAsync(new() { Button = button });
            await page.WaitForTimeoutAsync(100);
            await page.Mouse.MoveAsync(x + dx, y + dy, new() { Steps = 6 });
            await page.Mouse.UpAsync(new() { Button = button });
        }

        await Drag(MouseButton.Right, 90, 30);   // 注視点を中心に回るので、球は中央のまま
        await Expects(true, x, y);
        await page.Keyboard.DownAsync("r");      // R＋左ドラッグは右ドラッグと同じ。押したのがツリーの操作の前でも効く
        await Drag(MouseButton.Left, 100, 0);
        await page.Keyboard.UpAsync("r");
        await Expects(true, x, y);
        await Drag(MouseButton.Left, 100, 0);    // 球がポインタに付いて動く
        await Expects(false, x, y);
        await Expects(true, x + 100, y);
        await Drag(MouseButton.Middle, 100, 0);  // 視点が右へ動き、球は中央に戻る
        await Expects(true, x, y);

        await page.Keyboard.DownAsync("d");
        await page.WaitForTimeoutAsync(500);
        await page.Keyboard.UpAsync("d");
        await Expects(false, x, y);
        await page.CloseAsync();
    }

    /// <summary>何もない所でも物の上でも、ダブルクリックで初めの視点に戻る。ハンドルの上では戻らない。</summary>
    [Fact]
    public async Task Double_click_returns_to_the_first_view()
    {
        var page = await app.Open();
        await Add(page, "Sphere");
        // 画面の中央(原点)を押して選ぶので、床に乗った球を原点に下げる。
        await page.GetByTestId("position.z").FillAsync("0");
        await page.GetByTestId("position.z").PressAsync("Enter");
        await page.GetByTestId("tree").Locator(".tail").ClickAsync();
        await Expect(page.GetByTestId("object-name")).ToHaveCountAsync(0);
        var (x, y) = await Settle(page);
        async Task Pan()
        {
            await page.WaitForTimeoutAsync(300);
            await page.Mouse.MoveAsync(x, y);
            await page.Mouse.DownAsync();
            await page.Mouse.MoveAsync(x + 100, y, new() { Steps = 6 });
            await page.Mouse.UpAsync();
            await Still(page);
        }
        await Pan();
        await page.Mouse.DblClickAsync(x - 100, y + 60);
        await Still(page);
        await page.Mouse.ClickAsync(x, y);   // 球は中央に戻っている
        await Expect(page.GetByTestId("object-name")).ToHaveTextAsync("球体01");

        await page.GetByTestId("tree").Locator(".tail").ClickAsync();
        await Expect(page.GetByTestId("object-name")).ToHaveCountAsync(0);
        await Pan();
        await page.Mouse.ClickAsync(x + 100, y);
        await Expect(page.GetByTestId("object-name")).ToHaveTextAsync("球体01");
        await Still(page);
        var length = (float)((await page.Locator("canvas").BoundingBoxAsync())!.Height * 0.16 * 0.866);
        await page.Mouse.DblClickAsync(x + 100, y - length / 2, new() { Delay = 200 });
        await Still(page);
        // 視点が戻っていなければ、球は右にずれた所にある。止まった画面にも光線を足した画像が届くので、画像の番号では確かめない。
        await page.GetByTestId("tree").Locator(".tail").ClickAsync();
        await Expect(page.GetByTestId("object-name")).ToHaveCountAsync(0);
        await page.Mouse.ClickAsync(x + 100, y);
        await Expect(page.GetByTestId("object-name")).ToHaveTextAsync("球体01");
        await page.CloseAsync();
    }

    /// <summary>別の物を選んでもタブが変わらず、その特性が無い物を挟んでも戻る。直しかけの値は、次の物に移らない。</summary>
    [Fact]
    public async Task Property_tab_is_kept_when_another_object_is_selected()
    {
        var page = await app.Open();
        await Add(page, "Sphere");
        await Add(page, "Box");
        await Add(page, "Camera");
        await Node(page, "球体01").ClickAsync();
        await page.GetByTestId("tab-dynamics").ClickAsync();
        await page.GetByTestId("dynamics.density").FillAsync("-1");
        await page.GetByTestId("dynamics.density").PressAsync("Enter");
        await Expect(page.GetByTestId("dynamics.density-error")).ToBeVisibleAsync();
        await Node(page, "直方体01").ClickAsync();
        await Expect(page.GetByTestId("object-name")).ToHaveTextAsync("直方体01");
        await Expect(page.GetByTestId("tab-dynamics")).ToHaveAttributeAsync("aria-selected", "true");
        await Expect(page.GetByTestId("dynamics.density")).ToHaveValueAsync("1000");
        await Expect(page.GetByTestId("dynamics.density-error")).ToHaveCountAsync(0);
        await page.GetByTestId("dynamics.density").FillAsync("500");
        await page.GetByTestId("dynamics.density").PressAsync("Enter");
        await Expect(page.GetByTestId("title")).ToContainTextAsync("*");

        await Node(page, "カメラ01").ClickAsync();
        await Expect(page.GetByTestId("position.x")).ToBeVisibleAsync();
        await page.GetByTestId("position.x").FillAsync("abc");
        await page.GetByTestId("position.x").PressAsync("Enter");
        await Expect(page.GetByTestId("position-error")).ToBeVisibleAsync();
        await page.GetByTestId("tree").Locator(".tail").ClickAsync();
        await Expect(page.GetByTestId("object-name")).ToHaveCountAsync(0);
        await Node(page, "球体01").ClickAsync();
        await Expect(page.GetByTestId("dynamics.density")).ToHaveValueAsync("1000");
        await Node(page, "直方体01").ClickAsync();
        await Expect(page.GetByTestId("dynamics.density")).ToHaveValueAsync("500");
        await page.CloseAsync();
    }

    /// <summary>実行中に、カメラの注視する物を変えると、止まらずに画面が変わる。物理の項目は変えられないまま。</summary>
    [Fact]
    public async Task Camera_target_is_changed_while_running()
    {
        var page = await app.Open();
        await Add(page, "Sphere");
        await Add(page, "Box");
        await page.GetByTestId("position.x").FillAsync("3");   // 重なったままでは再生できない
        await page.GetByTestId("position.x").PressAsync("Enter");
        await Expect(page.GetByTestId("current-state")).ToContainTextAsync("3, 0, 0");
        await Add(page, "Camera");
        var box = (await Get("直方体01")).Id;
        await page.GetByTestId("quick-play").ClickAsync();
        await Expect(page.GetByTestId("read-only")).ToBeVisibleAsync();
        await page.GetByTestId("tab-camera").ClickAsync();
        await Expect(page.GetByTestId("read-only")).ToHaveCountAsync(0);
        await page.GetByTestId("camera.follow").SelectOptionAsync("lookAt");
        await page.GetByTestId("camera.target").SelectOptionAsync(box);
        for (var i = 0; i < 100 && (await Get("カメラ01")).Traits.Single(t => t.Key == "camera").Values["target"].Reference != box; i++)
            await Task.Delay(50);
        Assert.Equal(box, (await Get("カメラ01")).Traits.Single(t => t.Key == "camera").Values["target"].Reference);
        await Expect(page.GetByTestId("run-state")).ToContainTextAsync("実行中");
        await Expect(page.GetByTestId("trait-remove")).ToBeDisabledAsync();
        await Node(page, "球体01").ClickAsync();
        await page.GetByTestId("tab-dynamics").ClickAsync();
        await Expect(page.GetByTestId("dynamics.density")).ToBeDisabledAsync();
        await page.CloseAsync();
    }

    /// <summary>左ボタンの返事が届く前に終わる、素早いドラッグでも、動かした分だけ視点が動くこと。</summary>
    [Fact]
    public async Task Quick_drag_is_not_lost()
    {
        var page = await app.Open();
        await Add(page, "Sphere");
        await page.GetByTestId("tree").Locator(".tail").ClickAsync();
        await Expect(page.GetByTestId("object-name")).ToHaveCountAsync(0);
        var (x, y) = await Settle(page);
        await page.WaitForTimeoutAsync(300);
        await page.Mouse.MoveAsync(x, y);
        await page.Mouse.DownAsync();
        await page.Mouse.MoveAsync(x + 100, y);
        await page.Mouse.UpAsync();
        await Still(page);
        await page.Mouse.ClickAsync(x + 100, y);
        await Expect(page.GetByTestId("object-name")).ToHaveTextAsync("球体01");
        await page.CloseAsync();
    }

    [Fact]
    public async Task Click_selects_and_handle_drag_moves_only_when_editable()
    {
        var page = await app.Open();
        await Add(page, "Sphere");
        await page.GetByTestId("tree").Locator(".tail").ClickAsync();
        await Expect(page.GetByTestId("object-name")).ToHaveCountAsync(0);
        var (x, y) = await Settle(page);
        await page.Mouse.ClickAsync(x, y);
        await Expect(page.GetByTestId("object-name")).ToHaveTextAsync("球体01");

        await Settle(page);
        // Z 軸のハンドルは中心から真上に伸びる。長さは短辺の 16% に cos(30°) を掛けたもの。
        var length = (float)((await page.Locator("canvas").BoundingBoxAsync())!.Height * 0.16 * 0.866);
        async Task Drag()
        {
            await page.Mouse.MoveAsync(x, y - length / 2);
            await page.Mouse.DownAsync();
            await page.Mouse.MoveAsync(x, y - length * 1.5f, new() { Steps = 8 });
            await page.Mouse.UpAsync();
        }
        await Drag();
        await Expect(page.GetByTestId("position.z")).Not.ToHaveValueAsync("0");
        var moved = (await Get("球体01")).Position;
        Assert.True(moved.Z > 0.3 && Math.Abs(moved.X) < 1e-9, moved.ToString());

        await app.View.SetViewAsync(new() { Fps = 5 });
        await Menu(page, "Simulation", "play");
        await Expect(page.GetByTestId("read-only")).ToBeVisibleAsync();
        await Expect(page.GetByTestId("position.z")).ToBeDisabledAsync();
        await Drag();
        Assert.Equal(moved, (await Get("球体01")).Position);
        await page.CloseAsync();
    }

    [Fact]
    public async Task Values_keep_their_place_when_the_window_or_the_state_changes()
    {
        var page = await app.Open();
        await Add(page, "Sphere");
        // 統計の各値と、グラフの、統計欄の左上からの位置。
        async Task<List<(float, float)>> Places()
        {
            var origin = (await page.GetByTestId("stats").BoundingBoxAsync())!;
            var places = new List<(float, float)>();
            foreach (var id in new[] { "info-Time", "info-FpsSelected", "info-RenderDevice", "chart-fps", "chart-occupancy" })
            {
                var box = (await page.GetByTestId(id).BoundingBoxAsync())!;
                places.Add((box.X - origin.X, box.Y - origin.Y));
            }
            return places;
        }
        var narrow = await Places();
        await page.SetViewportSizeAsync(1600, 900);
        Assert.Equal(narrow, await Places());

        var field = (await page.GetByTestId("position.x").BoundingBoxAsync())!.Y;
        await page.GetByTestId("quick-play").ClickAsync();
        await Expect(page.GetByTestId("read-only")).ToBeVisibleAsync();
        Assert.Equal(field, (await page.GetByTestId("position.x").BoundingBoxAsync())!.Y);
        await page.CloseAsync();
    }

    [Fact]
    public async Task Run_buttons_work_without_opening_the_menu()
    {
        var page = await app.Open();
        var (play, pause, reset, state) = (page.GetByTestId("quick-play"), page.GetByTestId("quick-pause"), page.GetByTestId("quick-reset"), page.GetByTestId("run-state"));
        await Expect(play).ToBeEnabledAsync();
        await Expect(pause).ToBeDisabledAsync();
        await Expect(reset).ToBeDisabledAsync();
        await play.ClickAsync();
        await Expect(state).ToContainTextAsync("実行中");
        await Expect(play).ToBeDisabledAsync();
        await pause.ClickAsync();
        await Expect(state).ToContainTextAsync("一時停止中");
        await Expect(pause).ToBeDisabledAsync();
        await reset.ClickAsync();
        await Expect(state).ToContainTextAsync("停止（時刻0）");
        await Expect(reset).ToBeDisabledAsync();
        if (Environment.GetEnvironmentVariable("SHOT") is { } shot)
        {
            await play.ClickAsync();
            await page.ScreenshotAsync(new() { Path = shot });
        }
        await page.CloseAsync();
    }

    /// <summary>空のシーンの入口から見本を題名で選んで開き、キーで再生、一時停止、コマ送り、リセットができる。F1 で操作の一覧が出る。</summary>
    [Fact]
    public async Task A_sample_opens_by_title_and_keys_control_playback()
    {
        foreach (var name in new[] { "m2-blocks.uniphys.json", "index.json" })
            File.Copy(Path.Combine(AppFixture.Root.FullName, "scenes", name), Path.Combine(app.Folder, name), true);
        var page = await app.Open();
        await page.GetByTestId("start-samples").ClickAsync();
        await page.GetByTestId("file-filter").FillAsync("積み木くずし");
        await page.GetByTestId("entry").Filter(new() { HasText = "積み木くずし" }).DblClickAsync();
        await Expect(Node(page, "鉄球")).ToBeVisibleAsync();
        await Expect(page.GetByTestId("start")).ToHaveCountAsync(0);
        var state = page.GetByTestId("run-state");
        await page.Keyboard.PressAsync("Space");
        await Expect(state).ToContainTextAsync("実行中");
        await page.Keyboard.PressAsync("Space");
        await Expect(state).ToContainTextAsync("一時停止中");
        var before = await state.InnerTextAsync();
        await page.Keyboard.PressAsync(".");
        await Expect(state).Not.ToHaveTextAsync(before, new() { UseInnerText = true });
        await page.Keyboard.PressAsync("Home");
        await Expect(state).ToContainTextAsync("停止（時刻0）");
        await page.GetByTestId("quick-time-scale").SelectOptionAsync("0.1");
        await Expect(page.GetByTestId("quick-time-scale")).ToHaveValueAsync("0.1");
        await page.Keyboard.PressAsync("F1");
        await Expect(page.GetByTestId("help-dialog")).ToBeVisibleAsync();
        await page.Keyboard.PressAsync("Escape");
        await Expect(page.GetByTestId("help-dialog")).ToHaveCountAsync(0);
        await page.CloseAsync();
    }

    /// <summary>周りの光を画像や晴れた空に変えても画面は動き続け、それぞれの項目が現れる。SHOTS に書くフォルダがあれば、画面を保存する。</summary>
    [Fact]
    public async Task Surroundings_can_be_a_panorama_or_a_clear_sky()
    {
        foreach (var name in new[] { "m2-blocks.uniphys.json", "index.json" })
            File.Copy(Path.Combine(AppFixture.Root.FullName, "scenes", name), Path.Combine(app.Folder, name), true);
        var page = await app.Open();
        await page.GetByTestId("start-samples").ClickAsync();
        await page.GetByTestId("file-filter").FillAsync("積み木くずし");
        await page.GetByTestId("entry").Filter(new() { HasText = "積み木くずし" }).DblClickAsync();
        await Expect(Node(page, "鉄球")).ToBeVisibleAsync();
        await page.GetByTestId("inspect-scene").ClickAsync();
        await page.GetByTestId("group-lighting").ClickAsync();
        // 見本は写真を使わないので、画像の周りの光は、ここで選ぶ。
        await page.GetByTestId("surroundings").SelectOptionAsync("Image");
        await Expect(page.GetByTestId("surroundings-image")).ToHaveValueAsync("room-lobby");
        await page.GetByTestId("surroundings-image").SelectOptionAsync("outdoor-venice");
        await Expect(page.GetByTestId("surroundings-image")).ToHaveValueAsync("outdoor-venice");
        await page.GetByTestId("surroundings-image").SelectOptionAsync("room-lobby");
        if (Environment.GetEnvironmentVariable("SHOTS") is { } shots)
        {
            await page.WaitForTimeoutAsync(8000);
            await page.ScreenshotAsync(new() { Path = Path.Combine(shots, "lobby.png") });
        }
        await page.GetByTestId("surroundings").SelectOptionAsync("Clear");
        await Expect(page.GetByTestId("surroundings-image")).ToHaveCountAsync(0);
        await Expect(page.Locator("#sun-elevation")).ToHaveCountAsync(1);
        if (Environment.GetEnvironmentVariable("SHOTS") is { } more)
        {
            await page.WaitForTimeoutAsync(8000);
            await page.ScreenshotAsync(new() { Path = Path.Combine(more, "clear.png") });
        }
        await page.GetByTestId("surroundings").SelectOptionAsync("Image");
        await Expect(page.GetByTestId("surroundings-image")).ToBeVisibleAsync();
        await page.CloseAsync();
    }

    /// <summary>現れる時刻と消える時刻を付けて再生し、過去の時刻へ戻り、世界線と遅い光の見え方を重ねる。SHOTS に書くフォルダがあれば、画面を保存する。</summary>
    [Fact]
    public async Task Past_times_the_world_line_and_slow_light_can_be_viewed()
    {
        var shots = Environment.GetEnvironmentVariable("SHOTS");
        var context = await app.Open();
        if (shots is not null)
            await context.SetViewportSizeAsync(1500, 900);
        var page = context;
        async Task Shoot(string name)
        {
            if (shots is null)
                return;
            await page.WaitForTimeoutAsync(6000);
            await page.ScreenshotAsync(new() { Path = Path.Combine(shots, name + ".png") });
        }
        await Add(page, "Box");
        await Add(page, "Sphere");
        await Add(page, "Sphere");
        await Add(page, "Box");
        var scene = await app.Scenes.GetSceneAsync(new());
        var (floor, ball, late, post) = (scene.Nodes[0].Id, scene.Nodes[1].Id, scene.Nodes[2].Id, scene.Nodes[3].Id);
        EditItem Set(string id, string trait, string property, Value value) => new() { SetProperty = new() { Id = id, Trait = trait, Property = property, Value = value } };
        EditItem Move(string id, double x, double y, double z) => new() { SetTransform = new() { Id = id, Position = new() { X = x, Y = y, Z = z } } };
        EditItem Give(string id, string trait) => new() { AddTrait = new() { Id = id, Trait = trait } };
        var edited = await app.Scenes.EditAsync(new()
        {
            BaseRevision = scene.Revision,
            Edits =
            {
                new EditItem { SetGravity = new() { Z = -9.80665 } },
                Set(floor, "shape", "size", new() { Vector = new() { X = 3, Y = 1.6, Z = 0.1 } }), Move(floor, 0, 0, -0.05),
                Set(floor, "dynamics", "model", new() { Text = "fixed" }),
                Set(ball, "shape", "radius", new() { Real = 0.12 }), Move(ball, -1.2, 0, 0.6), Set(ball, "dynamics", "velocity", new() { Vector = new() { X = 1.2, Z = 2.5 } }),
                Set(ball, "appearance", "color", new() { Vector = new() { X = 0.8, Y = 0.15, Z = 0.1 } }),
                Set(late, "shape", "radius", new() { Real = 0.15 }), Move(late, 0.5, 0.5, 0.5),
                Give(late, "lifetime"), Set(late, "lifetime", "appear", new() { Real = 0.5 }),
                Set(late, "appearance", "color", new() { Vector = new() { X = 0.1, Y = 0.6, Z = 0.2 } }),
                Set(post, "shape", "size", new() { Vector = new() { X = 0.12, Y = 0.12, Z = 0.8 } }), Move(post, -0.2, 0.55, 0.4),
                Set(post, "dynamics", "model", new() { Text = "fixed" }),
                Give(post, "lifetime"), Set(post, "lifetime", "end", new() { Text = "at" }), Set(post, "lifetime", "disappear", new() { Real = 1 }),
            },
        });
        Assert.True(edited.Status == UniPhys.Contracts.Status.Applied, edited.ToString());
        await app.View.SetViewAsync(new() { AmbientLight = true });
        await page.GetByTestId("node").Nth(1).ClickAsync();
        await page.GetByTestId("quick-play").ClickAsync();
        var slider = page.GetByTestId("timeline-slider");
        await Expect(slider).ToBeVisibleAsync();
        await page.WaitForTimeoutAsync(1800);
        await page.GetByTestId("quick-pause").ClickAsync();
        await Shoot("1-now");
        await slider.FillAsync("0.3");
        await Expect(page.GetByTestId("timeline-time")).ToHaveTextAsync("0.30 s");
        await Shoot("2-past");
        await page.GetByTestId("inspect-scene").ClickAsync();
        await page.GetByTestId("group-view").ClickAsync();
        await page.GetByTestId("show-trail").CheckAsync();
        await page.GetByTestId("timeline-now").ClickAsync();
        await Expect(page.GetByTestId("timeline-now")).ToBeDisabledAsync();
        await Shoot("3-trail");
        await page.GetByTestId("light-speed").SelectOptionAsync("3");
        await Expect(page.GetByTestId("slow-light-note")).ToBeVisibleAsync();
        await Shoot("4-slow-light");
        await page.GetByTestId("light-speed").SelectOptionAsync("0");
        await Expect(page.GetByTestId("slow-light-note")).ToHaveCountAsync(0);
        await page.GetByTestId("show-trail").UncheckAsync();
        await page.GetByTestId("quick-reset").ClickAsync();
        await Expect(slider).ToHaveCountAsync(0);
        await page.CloseAsync();
    }

    /// <summary>剛体の球が動き、弾性体に触れる直前で止まり、理由が出る。</summary>
    [Fact]
    public async Task Playing_moves_the_object_and_shows_the_state_and_why_it_stopped()
    {
        var page = await app.Open();
        await Add(page, "Sphere");
        // 近づいたことを見落とすおそれがある時に止まるので、離れた所に、別の物体を置く。
        var single = await app.Scenes.GetSceneAsync(new());
        var ball = single.Nodes[0].Id;
        await Add(page, "Sphere");
        var scene = await app.Scenes.GetSceneAsync(new());
        var far = scene.Nodes.Single(n => n.Id != ball).Id;
        EditItem Set(string trait, string property, Value value) => new() { SetProperty = new() { Id = ball, Trait = trait, Property = property, Value = value } };
        // 落ちる速さが弾性波よりずっと速くなり、計算できなくなって止まる。
        var moved = await app.Scenes.EditAsync(new() { Edits = { Set("shape", "radius", new() { Real = 0.3 }), Set("dynamics", "model", new() { Text = "elastic" }), new EditItem { SetTransform = new() { Id = far, Position = new() { X = 5 } } }, new EditItem { SetGravity = new() { Z = -1e5 } } }, BaseRevision = scene.Revision });
        Assert.Equal(UniPhys.Contracts.Status.Applied, moved.Status);
        var state = page.GetByTestId("current-state");
        await Expect(state).ToContainTextAsync("—");
        await page.GetByTestId("StatErrors").ClickAsync();
        await Expect(page.GetByTestId("info-EnergyError")).ToHaveTextAsync("—");

        await page.GetByTestId("quick-play").ClickAsync();
        await Expect(page.GetByTestId("halt")).ToContainTextAsync("計算が不安定", new() { Timeout = 20_000 });
        await Expect(page.GetByTestId("run-state")).ToContainTextAsync("一時停止中");
        await Expect(page.GetByTestId("info-EnergyError")).ToContainTextAsync("%");
        await Expect(state).ToContainTextAsync("運動エネルギー");
        await Expect(state).Not.ToContainTextAsync("—");
        Assert.Equal(0.5, (await app.Scenes.GetSceneAsync(new())).Nodes.Single(n => n.Id == ball).Position.Z);

        if (Environment.GetEnvironmentVariable("SHOT") is { } shot)
            await page.ScreenshotAsync(new() { Path = shot });
        await page.GetByTestId("quick-reset").ClickAsync();
        await Expect(page.GetByTestId("halt")).ToHaveCountAsync(0);
        await Expect(state).ToContainTextAsync("—");
        await page.CloseAsync();
    }

    [Fact]
    public async Task Gravity_is_chosen_and_makes_a_rigid_body_fall()
    {
        var page = await app.Open();
        await Add(page, "Sphere");
        await page.GetByTestId("inspect-scene").ClickAsync();
        await page.GetByTestId("group-gravity").ClickAsync();
        await page.GetByTestId("gravity-preset").SelectOptionAsync("GravityMoon");
        await Expect(page.GetByTestId("gravity.z")).ToHaveValueAsync("-1.62");
        await page.GetByTestId("gravity.x").FillAsync("0.5");
        await page.GetByTestId("gravity.x").PressAsync("Enter");
        await Expect(page.GetByTestId("gravity-preset")).ToHaveValueAsync("GravityCustom");
        Assert.Equal((0.5, -1.62), ((await app.Scenes.GetSceneAsync(new())).Gravity.X, (await app.Scenes.GetSceneAsync(new())).Gravity.Z));
        await page.GetByTestId("inspect-object").ClickAsync();
        await page.GetByTestId("tab-dynamics").ClickAsync();
        await Expect(page.GetByTestId("dynamics.model")).ToHaveValueAsync("rigid");
        await page.GetByTestId("StatEnergy").ClickAsync();
        await page.GetByTestId("quick-play").ClickAsync();
        await Expect(page.GetByTestId("info-PotentialEnergy")).ToContainTextAsync("-");
        await Expect(page.GetByTestId("gravity-preset")).ToBeDisabledAsync();
        await page.CloseAsync();
    }

    [Fact]
    public async Task Solver_is_switched_and_charts_follow_the_run()
    {
        var page = await app.Open();
        await Add(page, "Sphere");
        var scene = await app.Scenes.GetSceneAsync(new());
        await app.Scenes.EditAsync(new() { BaseRevision = scene.Revision, Edits = { new EditItem { SetProperty = new() { Id = scene.Nodes[0].Id, Trait = "dynamics", Property = "model", Value = new() { Text = "elastic" } } } } });
        // 画面が外からの編集を受け取る前に選ぶと、古いシーンへの編集として断られる。
        await page.GetByTestId("tab-dynamics").ClickAsync();
        await Expect(page.GetByTestId("dynamics.model")).ToHaveValueAsync("elastic");
        await page.GetByTestId("StatApproximation").ClickAsync();
        await page.GetByTestId("method").SelectOptionAsync("Mpm");
        await Expect(page.GetByTestId("method")).ToHaveValueAsync("Mpm");
        // 画面の選択はすぐ変わる。サーバーへ届くまでを待つ。
        for (var i = 0; i < 100 && (await app.Scenes.GetSceneAsync(new())).Method != Method.Mpm; i++)
            await Task.Delay(50);
        Assert.Equal(Method.Mpm, (await app.Scenes.GetSceneAsync(new())).Method);

        await page.GetByTestId("quick-play").ClickAsync();
        await Expect(page.GetByTestId("approximations")).ToContainTextAsync("MPM");
        await Expect(page.GetByTestId("method")).ToBeDisabledAsync();
        await page.GetByTestId("StatEnergy").ClickAsync();
        var line = page.GetByTestId("chart-energy").Locator("polyline").First;
        var before = await line.GetAttributeAsync("points");
        await Expect(line).Not.ToHaveAttributeAsync("points", before!);

        // 一時停止中に変えると、時刻0に戻す確認が出る。
        await page.GetByTestId("quick-pause").ClickAsync();
        await page.GetByTestId("StatApproximation").ClickAsync();
        await page.GetByTestId("method").SelectOptionAsync("Gpr");
        await page.GetByTestId("confirm-accept").ClickAsync();
        await Expect(page.GetByTestId("run-state")).ToContainTextAsync("停止（時刻0）");
        await Expect(page.GetByTestId("method")).ToHaveValueAsync("Gpr");
        await page.CloseAsync();
    }

    [Fact]
    public async Task Paused_edit_asks_before_returning_to_time_zero()
    {
        var page = await app.Open();
        await Add(page, "Sphere");
        await Menu(page, "Simulation", "step");
        await Expect(page.GetByTestId("run-state")).ToContainTextAsync("一時停止中");
        await page.GetByTestId("position.x").FillAsync("2");
        await page.GetByTestId("position.x").PressAsync("Enter");
        await page.GetByTestId("confirm-cancel").ClickAsync();
        await Expect(page.GetByTestId("position.x")).ToHaveValueAsync("0");
        await Expect(page.GetByTestId("run-state")).ToContainTextAsync("一時停止中");

        await page.GetByTestId("position.x").FillAsync("2");
        await page.GetByTestId("position.x").PressAsync("Enter");
        await page.GetByTestId("confirm-accept").ClickAsync();
        await Expect(page.GetByTestId("run-state")).ToContainTextAsync("停止（時刻0）");
        await Expect(page.GetByTestId("position.x")).ToHaveValueAsync("2");
        await page.CloseAsync();
    }

    [Fact]
    public async Task Scene_with_mesh_is_saved_and_reopened()
    {
        var meshes = Directory.CreateDirectory(Path.Combine(app.Folder, "meshes")).FullName;
        File.WriteAllText(Path.Combine(meshes, "四面体.obj"), "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1 3 2\nf 1 2 4\nf 1 4 3\nf 2 3 4\n");
        File.WriteAllText(Path.Combine(meshes, "穴あき.obj"), "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n");
        var page = await app.Open();
        async Task Choose(string name)
        {
            await page.GetByTestId("entry").Filter(new() { HasText = name }).ClickAsync();
            await page.GetByTestId("file-accept").ClickAsync();
        }
        async Task Import(string name)
        {
            await Menu(page, "File", "import-mesh");
            await Expect(page.GetByTestId("folder")).ToHaveValueAsync(app.Parts);
            await page.GetByTestId("folder").FillAsync(meshes);
            await page.GetByTestId("folder").PressAsync("Enter");
            await Choose(name);
        }
        await Import("穴あき");
        await Expect(page.GetByTestId("notice")).ToContainTextAsync("閉じていない");
        await Import("四面体");
        await Expect(Node(page, "四面体01")).ToBeVisibleAsync();
        await Expect(page.GetByTestId("title")).ToContainTextAsync("*");

        // 使っているメッシュを選び直す時は、そのフォルダを開き、そのファイルを選んでおく。
        await page.GetByTestId("tab-shape").ClickAsync();
        await page.GetByTestId("shape.file").ClickAsync();
        await Expect(page.GetByTestId("folder")).ToHaveValueAsync(meshes);
        await Expect(page.GetByTestId("file-name")).ToHaveValueAsync("四面体.obj");
        await page.GetByTestId("parts-folder").ClickAsync();
        await Expect(page.GetByTestId("folder")).ToHaveValueAsync(app.Parts);
        await page.GetByTestId("files").GetByText("キャンセル").ClickAsync();

        await Menu(page, "File", "save-as");
        await page.GetByTestId("file-name").FillAsync("保存試験");
        await page.GetByTestId("file-accept").ClickAsync();
        await Expect(page.GetByTestId("title")).ToHaveTextAsync("UniPhys — 保存試験");
        await page.GetByTestId("delete").ClickAsync();
        await Expect(page.GetByTestId("node")).ToHaveCountAsync(0);
        await Menu(page, "File", "open");
        await page.GetByTestId("confirm-accept").ClickAsync();
        await Expect(page.GetByTestId("folder")).ToHaveValueAsync(app.Folder);
        await Choose("保存試験");
        await Expect(Node(page, "四面体01")).ToBeVisibleAsync();
        await page.CloseAsync();
    }

    [Fact]
    public void Both_languages_have_the_same_keys()
    {
        var root = new DirectoryInfo(AppContext.BaseDirectory);
        while (!File.Exists(Path.Combine(root!.FullName, "UniPhys.slnx")))
            root = root.Parent;
        var folder = Path.Combine(root.FullName, "src", "UniPhys.Frontend");
        HashSet<string> Keys(string file) => [.. XDocument.Load(Path.Combine(folder, "Resources", file)).Descendants("data").Select(d => d.Attribute("name")!.Value)];
        var ja = Keys("Texts.resx");
        Assert.Equal(ja.Order(), Keys("Texts.en.resx").Order());
        // 画面で使う文言が、すべて定義されている。
        var used = Directory.GetFiles(folder, "*.razor", SearchOption.AllDirectories).Concat(Directory.GetFiles(Path.Combine(folder, "Services"), "*.cs"))
            .SelectMany(f => Regex.Matches(File.ReadAllText(f), "\\bL\\[\"(\\w+)\"\\]").Select(m => m.Groups[1].Value));
        Assert.Empty(used.Except(ja));
    }

    /// <summary>設定を開くと出力する範囲の枠が出て、保存した画像と動画が指定した大きさになる。</summary>
    [Fact]
    public async Task Still_and_recording_are_saved_from_the_menus()
    {
        var page = await app.Open();
        await Add(page, "Sphere");
        async Task Save(string name)
        {
            await page.GetByTestId("output-start").ClickAsync();
            await Expect(page.GetByTestId("folder")).ToHaveValueAsync(app.Folder);
            await page.GetByTestId("file-name").FillAsync(name);
            await page.GetByTestId("file-accept").ClickAsync();
            await Expect(page.GetByTestId("notice")).ToContainTextAsync(Path.Combine(app.Folder, name), new() { Timeout = 15000 });
        }

        await Menu(page, "File", "save-still");
        await page.GetByTestId("aspect").SelectOptionAsync(new SelectOptionValue { Label = "1:1" });
        await page.GetByTestId("samples").SelectOptionAsync("0");
        await Expect(page.GetByTestId("output-size")).ToContainTextAsync("1920 × 1920");
        // 寸法の表示は画面側ですぐ変わるが、枠はバックエンドの状態が届いてから変わるので、正方形になるまで待つ。
        await page.WaitForFunctionAsync("() => { const r = document.querySelector('[data-testid=\"output-frame\"]')?.getBoundingClientRect(); return r && Math.abs(r.width / r.height - 1) < 0.01; }");
        var (frame, canvas) = ((await page.GetByTestId("output-frame").BoundingBoxAsync())!, (await page.Locator("canvas").BoundingBoxAsync())!);
        Assert.InRange(frame.Height, canvas.Height - 2, canvas.Height + 2);
        await Save("image");
        await Expect(page.GetByTestId("output-frame")).ToHaveCountAsync(0);
        Assert.True(new FileInfo(Path.Combine(app.Folder, "image.png")).Length > 1000);

        await Menu(page, "Recording", "record");
        await page.GetByTestId("duration").FillAsync("0.2");
        await page.GetByTestId("duration").PressAsync("Enter");
        await page.GetByTestId("resolution").SelectOptionAsync("0");
        await page.GetByTestId("key-add").ClickAsync();
        await Expect(page.GetByTestId("key-time")).ToHaveCountAsync(1);
        await Expect(page.GetByTestId("output-size")).ToContainTextAsync("6 枚");
        await Save("movie");
        Assert.True(new FileInfo(Path.Combine(app.Folder, "movie.mp4")).Length > 1000);
        Assert.True(File.Exists(Path.Combine(app.Folder, "movie.csv")));
        await Expect(page.GetByTestId("run-state")).ToContainTextAsync("一時停止");
    }

    /// <summary>見本の車を加え、矢印キーと画面のボタンで操作する。離すと操作は終わる。再生中にモーターも変えられる。</summary>
    [Fact]
    public async Task Sample_car_is_added_and_operated()
    {
        var page = await app.Open();
        await Expect(page.GetByTestId("pad")).ToHaveCountAsync(0);
        await page.GetByTestId("add").ClickAsync();
        await page.GetByTestId("add-sample-Car").ClickAsync();
        // 一覧では1つの行になり、部品は Structure の編集画面で選ぶ。
        await Expect(Node(page, "ハンドルの軸")).ToHaveCountAsync(0);
        await Node(page, "車").First.ClickAsync();
        await Expect(page.GetByTestId("pad")).ToBeVisibleAsync();
        await Node(page, "車").First.ClickAsync(new() { Button = MouseButton.Right });
        await page.GetByTestId("context-structure-edit").ClickAsync();
        await page.GetByTestId("quick-play").ClickAsync();
        await Expect(page.GetByTestId("quick-pause")).ToBeEnabledAsync();

        var (forward, left) = (page.Locator("[data-pad=ArrowUp]"), page.Locator("[data-pad=ArrowLeft]"));
        await page.GetByTestId("viewport").FocusAsync();
        await page.Keyboard.DownAsync("ArrowUp");
        await page.Keyboard.DownAsync("ArrowLeft");
        await Expect(forward).ToHaveAttributeAsync("aria-pressed", "true");
        await Expect(left).ToHaveAttributeAsync("aria-pressed", "true");
        await page.Keyboard.UpAsync("ArrowUp");
        await page.Keyboard.UpAsync("ArrowLeft");
        await Expect(forward).ToHaveAttributeAsync("aria-pressed", "false");

        var brake = (await page.Locator("[data-pad=Space]").BoundingBoxAsync())!;
        await page.Mouse.MoveAsync(brake.X + 10, brake.Y + 10);
        await page.Mouse.DownAsync();
        await Expect(page.Locator("[data-pad=Space]")).ToHaveAttributeAsync("aria-pressed", "true");
        await page.Mouse.UpAsync();
        await Expect(page.Locator("[data-pad=Space]")).ToHaveAttributeAsync("aria-pressed", "false");

        await Node(page, "ハンドルの軸").ClickAsync();
        await page.GetByTestId("tab-joint").ClickAsync();
        await Expect(page.GetByTestId("joint.angle")).ToBeEnabledAsync();
        await Expect(page.GetByTestId("joint.low")).ToBeDisabledAsync();
    }

    /// <summary>選択オブジェクトを Structure にして、調整する項目を選び、編集画面で部品を足し引きする。</summary>
    [Fact]
    public async Task Structure_is_made_adjusted_and_edited()
    {
        var page = await app.Open();
        foreach (var shape in new[] { "add-Box", "add-Sphere" })
        {
            await page.GetByTestId("add").ClickAsync();
            await page.GetByTestId(shape).ClickAsync();
        }
        await Expect(page.GetByTestId("node")).ToHaveCountAsync(2);
        await page.GetByTestId("node").First.ClickAsync(new() { Modifiers = [KeyboardModifier.Control] });
        await page.GetByTestId("node").First.ClickAsync(new() { Button = MouseButton.Right });
        await page.GetByTestId("context-structure").ClickAsync();
        await page.GetByTestId("candidate-dynamics.density").CheckAsync();
        await page.GetByTestId("structure-done").ClickAsync();
        await Expect(page.GetByTestId("node")).ToHaveCountAsync(1);
        await Expect(page.GetByTestId("structure-property")).ToHaveCountAsync(1);

        await page.GetByTestId("structure-edit").ClickAsync();
        await Expect(page.GetByTestId("structure-banner")).ToBeVisibleAsync();
        await Expect(page.GetByTestId("node")).ToHaveCountAsync(3);
        await page.GetByTestId("add").ClickAsync();
        await page.GetByTestId("add-Cylinder").ClickAsync();
        await Expect(page.GetByTestId("node")).ToHaveCountAsync(4);
        await page.GetByTestId("tab-dynamics").ClickAsync();
        await Expect(page.GetByTestId("publish-dynamics.density")).ToBeCheckedAsync();
        await page.GetByTestId("publish-dynamics.friction").CheckAsync();
        await page.GetByTestId("delete").ClickAsync();
        await Expect(page.GetByTestId("node")).ToHaveCountAsync(3);
        await page.GetByTestId("banner-structure-close").ClickAsync();
        await Expect(page.GetByTestId("node")).ToHaveCountAsync(1);
        await Expect(page.GetByTestId("structure-property")).ToHaveCountAsync(1);

        // Structure を選んだまま加えた物は、中に入らない。
        await page.GetByTestId("add").ClickAsync();
        await page.GetByTestId("add-Box").ClickAsync();
        await Expect(page.GetByTestId("node")).ToHaveCountAsync(2);
    }

    /// <summary>車に付けたカメラの映像が並び、押すとその視点に切り替わる。一覧のボタンで消せる。</summary>
    [Fact]
    public async Task Pictures_from_cameras_are_shown_and_chosen()
    {
        var page = await app.Open();
        await Expect(page.GetByTestId("monitor")).ToHaveCountAsync(0);
        await page.GetByTestId("add").ClickAsync();
        await page.GetByTestId("add-sample-Car").ClickAsync();
        await Expect(page.GetByTestId("monitor")).ToHaveTextAsync(["車-前のカメラ", "車-後ろのカメラ"]);
        // 同じ見本を2台置いても、どちらのカメラか分かる。
        await page.GetByTestId("add").ClickAsync();
        await page.GetByTestId("add-sample-Car").ClickAsync();
        await Expect(page.GetByTestId("monitor")).ToHaveTextAsync(["車-前のカメラ", "車-後ろのカメラ", "車 2-前のカメラ", "車 2-後ろのカメラ"]);
        await page.GetByTestId("monitor").Nth(1).ClickAsync();
        var chosen = page.GetByTestId("camera").Filter(new() { HasText = "車-後ろのカメラ" });
        await Expect(chosen).ToHaveAttributeAsync("aria-selected", "true");
        await page.GetByTestId("inspect-scene").ClickAsync();
        var toggle = page.Locator(".camera-row").Filter(new() { HasText = "車-後ろのカメラ" }).GetByTestId("watch");
        await Expect(toggle).ToHaveAttributeAsync("aria-pressed", "true");
        await toggle.ClickAsync();
        await Expect(page.GetByTestId("monitor")).ToHaveTextAsync(["車-前のカメラ", "車 2-前のカメラ", "車 2-後ろのカメラ"]);
        await Expect(toggle).ToHaveAttributeAsync("aria-pressed", "false");
    }

    /// <summary>新しいシーンは、周りの光と周りを満たすものが無く、重力は地球。設定のまとまりは、押すと小窓で開き、Esc で閉じる。</summary>
    [Fact]
    public async Task Scene_settings_open_in_popups_and_start_on_earth_in_a_vacuum()
    {
        var page = await app.Open();
        await page.GetByTestId("inspect-scene").ClickAsync();
        await Expect(page.GetByTestId("group-lighting")).ToContainTextAsync("なし");
        await Expect(page.GetByTestId("group-gravity")).ToContainTextAsync("地球");
        await Expect(page.GetByTestId("group-medium")).ToContainTextAsync("真空");
        await Expect(page.GetByTestId("gravity-preset")).ToHaveCountAsync(0);
        await page.GetByTestId("group-gravity").ClickAsync();
        await Expect(page.GetByTestId("gravity.z")).ToHaveValueAsync("-9.8066");
        await page.GetByTestId("group-medium").ClickAsync();
        await Expect(page.GetByTestId("medium-preset")).ToHaveValueAsync("MediumVacuum");
        await Expect(page.GetByTestId("gravity-preset")).ToHaveCountAsync(0);
        await page.Keyboard.PressAsync("Escape");
        await Expect(page.GetByTestId("medium-preset")).ToHaveCountAsync(0);
        await page.CloseAsync();
    }

    /// <summary>材質エディタで作って保存した材質は、選択オブジェクトの材質の一覧に並び、使える。保存する前は並ばない。</summary>
    [Fact]
    public async Task A_material_is_designed_in_the_editor_and_used()
    {
        var page = await app.Open();
        await Add(page, "Sphere");
        await page.GetByTestId("tab-dynamics").ClickAsync();
        await page.GetByTestId("material-editor-open").ClickAsync();
        await page.GetByTestId("material-add").ClickAsync();
        await page.GetByTestId("material-name").FillAsync("試作の樹脂");
        await page.GetByTestId("material-name").PressAsync("Tab");
        await page.GetByTestId("material-density").FillAsync("1234");
        await page.GetByTestId("material-density").PressAsync("Enter");
        await Expect(page.GetByTestId("material-density")).ToHaveValueAsync("1234");
        await Expect(page.GetByTestId("material-unsaved")).ToBeVisibleAsync();
        Assert.DoesNotContain((await app.Scenes.GetSceneAsync(new())).Materials, m => m.Custom);
        if (Environment.GetEnvironmentVariable("SHOTS") is { } before)
            await page.ScreenshotAsync(new() { Path = Path.Combine(before, "material-draft.png") });
        await page.GetByTestId("material-use").ClickAsync();
        await Expect(page.GetByTestId("material-unsaved")).ToHaveCountAsync(0);
        await Expect(page.GetByTestId("dynamics.material")).ToHaveValueAsync("m1");
        await Expect(page.GetByTestId("dynamics.density")).ToHaveValueAsync("1234");
        await page.GetByTestId("material-pick-steel").ClickAsync();
        await page.GetByTestId("material-copy").ClickAsync();
        await page.GetByTestId("material-save").ClickAsync();
        await Expect(page.GetByTestId("dynamics.material").Locator("option[value=m2]")).ToHaveCountAsync(1);
        await Expect(page.GetByTestId("dynamics.material")).ToHaveValueAsync("m1");
        await page.GetByTestId("material-delete").ClickAsync();
        await Expect(page.GetByTestId("dynamics.material").Locator("option[value=m2]")).ToHaveCountAsync(0);
        await page.CloseAsync();
    }

    /// <summary>空気が要る物を真空のシーンに置くと、理由と空気を入れるボタンが出る。押すと空気が入り、知らせは消える。</summary>
    [Fact]
    public async Task A_drone_in_a_vacuum_is_explained_and_air_can_be_added()
    {
        var page = await app.Open();
        await Add(page, "Sphere");
        await Expect(page.GetByTestId("medium-need")).ToHaveCountAsync(0);
        await page.GetByTestId("add").ClickAsync();
        await page.GetByTestId("add-sample-Drone").ClickAsync();
        await Expect(page.GetByTestId("medium-need")).ToContainTextAsync("空気か水が無いと", new() { Timeout = 30000 });
        if (Environment.GetEnvironmentVariable("SHOTS") is { } shots)
            await page.ScreenshotAsync(new() { Path = Path.Combine(shots, "need.png") });
        await page.GetByTestId("add-air").ClickAsync();
        await Expect(page.GetByTestId("medium-need")).ToHaveCountAsync(0);
        Assert.Equal(1, (int)(await app.Scenes.GetSceneAsync(new())).Medium.Kind);
        await page.CloseAsync();
    }

    /// <summary>曇り空や晴れた空を選んだ時の明るさは、露出を変えないままで白く飛ばない値で、画面で上げられる。露出は動かない。</summary>
    [Fact]
    public async Task A_chosen_sky_starts_at_a_brightness_that_does_not_wash_out()
    {
        var page = await app.Open();
        await Add(page, "Sphere");
        await page.GetByTestId("inspect-scene").ClickAsync();
        await page.GetByTestId("group-lighting").ClickAsync();
        foreach (var around in new[] { "Sky", "Clear" })
        {
            await page.GetByTestId("surroundings").SelectOptionAsync(around);
            await Expect(page.GetByTestId("surroundings-lux")).ToHaveValueAsync("500");
            await Expect(page.GetByTestId("exposure-stops")).ToHaveValueAsync("0");
            if (Environment.GetEnvironmentVariable("SHOTS") is { } shots)
            {
                await page.WaitForTimeoutAsync(6000);
                await page.ScreenshotAsync(new() { Path = Path.Combine(shots, $"sky-{around}.png") });
            }
        }
        await page.GetByTestId("surroundings-lux").FillAsync("100000");
        await page.GetByTestId("surroundings-lux").PressAsync("Enter");
        await Expect(page.GetByTestId("surroundings-lux")).ToHaveValueAsync("100000");
        await Expect(page.GetByTestId("exposure-stops")).ToHaveValueAsync("0");
        await page.CloseAsync();
    }
}
