namespace Env3D.Protocol;

/// <summary>
/// 同一プロセス内の画面 (Blazor) とサーバをつなぐ接続 (S12)。WebSocket と同じメッセージ (JSON 文字列) を、ソケットを通さずに流す。
/// 受信は <see cref="ILocalLinkFactory.OpenAsync"/> に渡したコールバックへ、任意のスレッドから呼ばれる。
/// </summary>
public interface ILocalLink : IAsyncDisposable
{
    /// <summary>メッセージ (封筒の JSON) をサーバへ送る。</summary>
    Task SendAsync(string json);
}

/// <summary>画面の回路 (circuit) ごとに接続を開く窓口。サーバが実装し、DI で画面へ渡す。</summary>
public interface ILocalLinkFactory
{
    Task<ILocalLink> OpenAsync(Func<string, Task> onMessage);
}
