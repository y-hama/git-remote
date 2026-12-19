using System.Diagnostics;
using Env3D.Server;
using Microsoft.Web.WebView2.Core;
using Microsoft.Web.WebView2.WinForms;

namespace Env3D.App.Windows;

/// <summary>WebView2 を全面に置いたフォーム 1 枚。メニューなどはすべて画面 (Blazor) 側で持つ。</summary>
internal sealed class MainForm : Form
{
    private const string RuntimeDownloadUrl = "https://developer.microsoft.com/microsoft-edge/webview2/";
    private readonly AppOptions _options;
    private readonly WebView2 _web = new() { Dock = DockStyle.Fill };
    private AppComposition? _app;
    private WebView2SharedBuffers? _shared;
    private bool _closing;

    private const string LoadingHtml = """
        <!DOCTYPE html><html><head><meta charset="utf-8"><title>Environment3D</title></head>
        <body style="margin:0;background:#1e1e1e;color:#ccc;font-family:'Segoe UI',sans-serif;display:flex;align-items:center;justify-content:center;height:100vh">
        <div>Environment3D を起動しています… (計算デバイスの準備中)</div></body></html>
        """;

    public MainForm(AppOptions options)
    {
        _options = options;
        Text = "Environment3D";
        BackColor = Color.FromArgb(0x1e, 0x1e, 0x1e);
        StartPosition = FormStartPosition.CenterScreen;
        var area = Screen.PrimaryScreen?.WorkingArea ?? new Rectangle(0, 0, 1600, 900);
        Size = new Size(Math.Min(1600, area.Width * 9 / 10), Math.Min(960, area.Height * 9 / 10));
        Controls.Add(_web);
        Load += async (_, _) => await StartAsync();
        FormClosing += OnFormClosing;
    }

    private async Task StartAsync()
    {
        try
        {
            // 1) WebView2 の環境 (共有メモリの確保に要るので先に作る)
            CoreWebView2Environment env;
            try
            {
                var userData = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "Environment3D", "WebView2");
                env = await CoreWebView2Environment.CreateAsync(null, userData);
            }
            catch (WebView2RuntimeNotFoundException)
            {
                var r = MessageBox.Show(this,
                    "WebView2 ランタイムが見つかりません。\nダウンロードページを開きますか? (導入後にもう一度起動してください)",
                    "Environment3D", MessageBoxButtons.YesNo, MessageBoxIcon.Error);
                if (r == DialogResult.Yes) Process.Start(new ProcessStartInfo(RuntimeDownloadUrl) { UseShellExecute = true });
                Close();
                return;
            }
            await _web.EnsureCoreWebView2Async(env);
            _web.CoreWebView2.Settings.AreDevToolsEnabled = _options.Dev;
            _web.CoreWebView2.Settings.IsStatusBarEnabled = false;

            // 起動を待つ間の表示 (計算デバイスの準備と核関数のコンパイルに時間がかかる)
            _web.CoreWebView2.NavigateToString(LoadingHtml);

            // 2) サーバ (共有メモリ転送路つき)
            // デバイスの作成・核関数のコンパイル (GPU では数十秒以上) は重い同期処理なので UI スレッドの外で行う。
            // UI スレッドで行うとメッセージループが止まり、画面が真っ白のまま固まる。
            var ui = SynchronizationContext.Current ?? new WindowsFormsSynchronizationContext();
            var shared = new WebView2SharedBuffers(env, () => _web.IsDisposed ? null : _web.CoreWebView2, ui);
            _shared = shared;
            var options = _options;
            var app = await Task.Run(() => AppComposition.StartAsync(options, [new Env3D.Physics.Deformable.Bodies.BodiesModule(), new Env3D.Physics.Electromagnetism.ElectromagnetismModule(), new Env3D.Physics.Statistical.StatisticalModule(), new Env3D.Physics.Fluid.FluidModule(), new Env3D.Physics.Relativity.Scene.RelativityModule()], shared));
            if (_closing || IsDisposed)
            {
                // 起動中に閉じられた
                shared.BeginShutdown();
                await app.DisposeAsync();
                shared.Dispose();
                return;
            }
            _app = app;
            _app.Server.FileDialogs = new WinFormsSceneDialogs(this);

            // 3) 画面を開く
            _web.CoreWebView2.Navigate(_app.Url.ToString());
            Text = $"Environment3D — {_app.Device.Kind} {_app.Device.Name}";
            // 画面 (Blazor) がシーン名と未保存の印を document.title に出す
            _web.CoreWebView2.DocumentTitleChanged += (_, _) =>
            {
                var title = _web.CoreWebView2.DocumentTitle;
                if (!string.IsNullOrWhiteSpace(title) && !title.StartsWith("http", StringComparison.Ordinal)) Text = title;
            };
        }
        catch (Exception ex)
        {
            if (_closing || IsDisposed) return;
            MessageBox.Show(this, $"起動できませんでした:\n{ex.Message}", "Environment3D", MessageBoxButtons.OK, MessageBoxIcon.Error);
            Close();
        }
    }

    /// <summary>終了はシミュレーション → 描画 → サーバの順に止める (AppComposition.DisposeAsync)。</summary>
    private async void OnFormClosing(object? sender, FormClosingEventArgs e)
    {
        if (_closing) return;
        if (_app is null)
        {
            // 起動処理の途中 (または失敗後)。起動が終わった側で後始末する
            _closing = true;
            return;
        }
        // 未保存の変更があれば確認する (設計 03 §7)
        if (_app.Server.SceneEditor?.History.Dirty == true &&
            MessageBox.Show(this, "保存していない変更があります。保存せずに終了しますか?", "Environment3D",
                MessageBoxButtons.OKCancel, MessageBoxIcon.Warning, MessageBoxDefaultButton.Button2) != DialogResult.OK)
        {
            e.Cancel = true;
            return;
        }
        e.Cancel = true;
        _closing = true;
        var app = _app;
        _app = null;
        _shared?.BeginShutdown();   // 描画スレッドが UI スレッドを待たないようにする
        try { await app.DisposeAsync(); }
        finally
        {
            _shared?.Dispose();
            Close();
        }
    }
}
