using System.Diagnostics;
using Env3D.Server;
using Microsoft.Web.WebView2.Core;
using Microsoft.Web.WebView2.WinForms;

namespace Env3D.App.Windows;

/// <summary>WebView2 を全面に置いたフォーム 1 枚。メニューなどはすべてフロント側で持つ。</summary>
internal sealed class MainForm : Form
{
    private const string RuntimeDownloadUrl = "https://developer.microsoft.com/microsoft-edge/webview2/";
    private const string DevServerUrl = "http://localhost:5173/";
    private readonly AppOptions _options;
    private readonly WebView2 _web = new() { Dock = DockStyle.Fill };
    private AppComposition? _app;
    private WebView2SharedBuffers? _shared;
    private bool _closing;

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

            // 2) サーバ (共有メモリ転送路つき)
            var ui = SynchronizationContext.Current ?? new WindowsFormsSynchronizationContext();
            _shared = new WebView2SharedBuffers(env, () => _web.CoreWebView2, ui);
            _app = await AppComposition.StartAsync(_options, [new Env3D.Physics.Deformable.Bodies.BodiesModule(), new Env3D.Physics.Electromagnetism.ElectromagnetismModule(), new Env3D.Physics.Statistical.StatisticalModule()], _shared);
            _app.Server.FileDialogs = new WinFormsSceneDialogs(this);
            if (_app.WebRoot is null && !_options.Dev)
                throw new InvalidOperationException("フロントのファイル (wwwroot) が見つかりません。build.bat または publish.bat を実行してください。");

            // 3) 画面を開く
            _web.CoreWebView2.Navigate(_options.Dev ? DevServerUrl : _app.Url.ToString());
            Text = $"Environment3D — {_app.Device.Kind} {_app.Device.Name}";
            // フロントがシーン名と未保存の印を document.title に出す
            _web.CoreWebView2.DocumentTitleChanged += (_, _) =>
            {
                var title = _web.CoreWebView2.DocumentTitle;
                if (!string.IsNullOrWhiteSpace(title) && !title.StartsWith("http", StringComparison.Ordinal)) Text = title;
            };
        }
        catch (Exception ex)
        {
            MessageBox.Show(this, $"起動できませんでした:\n{ex.Message}", "Environment3D", MessageBoxButtons.OK, MessageBoxIcon.Error);
            Close();
        }
    }

    /// <summary>終了はシミュレーション → 描画 → サーバの順に止める (AppComposition.DisposeAsync)。</summary>
    private async void OnFormClosing(object? sender, FormClosingEventArgs e)
    {
        if (_closing || _app is null) return;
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
