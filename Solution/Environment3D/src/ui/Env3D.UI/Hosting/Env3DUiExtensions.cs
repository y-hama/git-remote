using System.Text.Encodings.Web;
using System.Text.Json;
using Env3D.Protocol;
using Env3D.UI.Components;
using Env3D.UI.Services;
using Microsoft.AspNetCore.Builder;
using Microsoft.AspNetCore.Components.Web;
using Microsoft.AspNetCore.Http;
using Microsoft.Extensions.DependencyInjection;

namespace Env3D.UI.Hosting;

/// <summary>画面 (Blazor Server) をバックエンドのホストに組み込む。</summary>
public static class Env3DUiExtensions
{
    private static readonly string[] PanelIds = ["scene", "hierarchy", "inspector", "console", "graphs", "approximations"];

    /// <summary>画面の部品を登録する。link は同一プロセスの Env3DServer への接続口。</summary>
    public static IServiceCollection AddEnv3DUi(this IServiceCollection services, ILocalLinkFactory link)
    {
        services.AddSingleton(link);
        services.AddScoped<Env3DClient>();
        services.AddServerSideBlazor(o =>
        {
            o.RootComponents.RegisterCustomElement<Toolbar>("e3d-toolbar");
            o.RootComponents.RegisterCustomElement<ShellHost>("e3d-shell");
            o.RootComponents.RegisterCustomElement<SceneView>("e3d-scene");
            o.RootComponents.RegisterCustomElement<Hierarchy>("e3d-hierarchy");
            o.RootComponents.RegisterCustomElement<Inspector>("e3d-inspector");
            o.RootComponents.RegisterCustomElement<Components.Console>("e3d-console");
            o.RootComponents.RegisterCustomElement<Graphs>("e3d-graphs");
            o.RootComponents.RegisterCustomElement<Approximations>("e3d-approximations");
        });
        return services;
    }

    /// <summary>Blazor の回線、静的ファイル、ルート (/) の骨組みページを割り当てる。</summary>
    public static WebApplication MapEnv3DUi(this WebApplication app)
    {
        app.MapBlazorHub();
        // blazor.server.js はランタイム (ASP.NET Core 10.0.16 の Internal.Assets) の同梱物。静的 Web アセットの仕組みに頼らず、埋め込んだものを配信する
        app.MapGet("/_framework/blazor.server.js", () => Results.Stream(
            typeof(Env3DUiExtensions).Assembly.GetManifestResourceStream("wwwroot/framework/blazor.server.js")!, "text/javascript"));
        var asm = typeof(Env3DUiExtensions).Assembly;
        var types = new Microsoft.AspNetCore.StaticFiles.FileExtensionContentTypeProvider();
        app.MapGet("/_content/Env3D.UI/{**path}", (string path) =>
        {
            var stream = asm.GetManifestResourceStream("wwwroot/" + path);
            if (stream is null) return Results.NotFound();
            types.TryGetContentType(path, out var ct);
            return Results.Stream(stream, ct ?? "application/octet-stream");
        });
        var html = ShellHtml();
        app.MapGet("/", () => Results.Content(html, "text/html; charset=utf-8"));
        return app;
    }

    private static string ShellHtml()
    {
        var titles = PanelIds.ToDictionary(id => id, id => I18n.T("panel." + id));
        var json = JsonSerializer.Serialize(new { titles }, new JsonSerializerOptions { Encoder = JavaScriptEncoder.UnsafeRelaxedJsonEscaping });
        return $$"""
            <!doctype html>
            <html lang="ja">
            <head>
              <meta charset="utf-8" />
              <meta name="viewport" content="width=device-width, initial-scale=1.0" />
              <title>Environment3D</title>
              <link rel="stylesheet" href="_content/Env3D.UI/css/uPlot.min.css" />
              <link rel="stylesheet" href="_content/Env3D.UI/css/theme.css" />
            </head>
            <body>
              <div class="app">
                <e3d-toolbar></e3d-toolbar>
                <e3d-shell></e3d-shell>
                <div class="dock" id="dock"></div>
              </div>
              <script type="module" src="_content/Env3D.UI/vendor/blazor-custom-elements.js"></script>
              <script src="_framework/blazor.server.js"></script>
              <script src="_content/Env3D.UI/vendor/uPlot.iife.min.js"></script>
              <script src="_content/Env3D.UI/vendor/dockview-core.min.js"></script>
              <script src="_content/Env3D.UI/js/sceneView.js"></script>
              <script src="_content/Env3D.UI/js/shell.js"></script>
              <script>env3dShell.start({{json}});</script>
            </body>
            </html>
            """;
    }
}
