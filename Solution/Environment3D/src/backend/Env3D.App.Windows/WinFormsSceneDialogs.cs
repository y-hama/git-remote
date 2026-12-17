using Env3D.Server;

namespace Env3D.App.Windows;

/// <summary>シーンを開く・保存する標準ダイアログ (設計 03 §7)。UI スレッドで出す。</summary>
internal sealed class WinFormsSceneDialogs(Form owner) : ISceneFileDialogs
{
    private const string Filter = "Environment3D シーン (*.e3scene)|*.e3scene|すべてのファイル (*.*)|*.*";

    public Task<string?> OpenSceneAsync(string? initialDirectory) => OnUi(() =>
    {
        using var d = new OpenFileDialog { Filter = Filter, InitialDirectory = initialDirectory ?? "", Title = "シーンを開く", CheckFileExists = true };
        return d.ShowDialog(owner) == DialogResult.OK ? d.FileName : null;
    });

    public Task<string?> SaveSceneAsync(string? initialDirectory, string? suggestedName) => OnUi(() =>
    {
        using var d = new SaveFileDialog
        {
            Filter = Filter, InitialDirectory = initialDirectory ?? "", FileName = suggestedName ?? "", Title = "名前を付けて保存",
            DefaultExt = "e3scene", AddExtension = true, OverwritePrompt = true,
        };
        return d.ShowDialog(owner) == DialogResult.OK ? d.FileName : null;
    });

    private Task<string?> OnUi(Func<string?> f)
    {
        var tcs = new TaskCompletionSource<string?>(TaskCreationOptions.RunContinuationsAsynchronously);
        owner.BeginInvoke(() =>
        {
            try { tcs.SetResult(f()); }
            catch (Exception ex) { tcs.SetException(ex); }
        });
        return tcs.Task;
    }
}
