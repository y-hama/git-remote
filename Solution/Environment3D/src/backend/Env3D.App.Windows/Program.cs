using Env3D.Server;

namespace Env3D.App.Windows;

/// <summary>
/// Windows ホストアプリ (WinForms + WebView2)。設計 02 §2。
/// 引数: [--dev] (開発者ツールを使う) [--device auto|cuda|opencl|cpu] [--port N]
/// </summary>
internal static class Program
{
    [STAThread]
    private static void Main(string[] args)
    {
        ApplicationConfiguration.Initialize();
        // 通常は空きポート (0)
        var options = AppOptions.Parse(args, defaultPort: 0);
        Application.Run(new MainForm(options));
    }
}
