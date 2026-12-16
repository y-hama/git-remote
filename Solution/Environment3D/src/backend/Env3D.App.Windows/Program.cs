namespace Env3D.App.Windows;

// Windows ホストアプリ (WinForms + WebView2)。S02-T01 で実装
internal static class Program
{
    [STAThread]
    private static void Main()
    {
        ApplicationConfiguration.Initialize();
        Application.Run(new Form { Text = "Environment3D" });
    }
}
