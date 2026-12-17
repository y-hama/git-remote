using Env3D.Server;

namespace Env3D.App.Windows;

/// <summary>
/// Windows ホストアプリ (WinForms + WebView2)。設計 02 §2。
/// 引数: [--dev] (Vite 開発サーバを開く) [--device auto|cuda|opencl|cpu] [--port N] [--www パス]
/// </summary>
internal static class Program
{
    [STAThread]
    private static void Main(string[] args)
    {
        ApplicationConfiguration.Initialize();
        // 通常は空きポート (0)。開発モードは Vite の転送先 (5170) に合わせる
        var options = AppOptions.Parse(args, defaultPort: 0);
        if (options.Dev && !args.Contains("--port")) options.Port = 5170;
        Application.Run(new MainForm(options));
    }
}
