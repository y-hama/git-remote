namespace UniPhys.Frontend.Services;

/// <summary>
/// 専用の画面で起動した時に、画面が閉じられたらアプリを終える。閉じた通知だけでは再読み込みと区別できないため、
/// 少し待ってつなぎ直されなければ閉じられたとみなす。通信が切れただけでは終えない（未保存の変更を失わないため）。
/// </summary>
public sealed class WindowLifetime(IConfiguration configuration, IHostApplicationLifetime lifetime)
{
    private static readonly TimeSpan Grace = TimeSpan.FromSeconds(3);
    private int connected;

    /// <summary>画面を閉じることが、アプリの終了を意味するか。</summary>
    public bool Enabled { get; } = configuration.GetValue("exit-with-window", false);

    public void Connected() => Interlocked.Increment(ref connected);
    public void Disconnected() => Interlocked.Decrement(ref connected);

    public void Closing()
    {
        if (Enabled)
            _ = StopIfClosed();
    }

    private async Task StopIfClosed()
    {
        await Task.Delay(Grace);
        if (Volatile.Read(ref connected) == 0)
            lifetime.StopApplication();
    }
}
