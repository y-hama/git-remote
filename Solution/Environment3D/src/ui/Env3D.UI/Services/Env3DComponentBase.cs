using Microsoft.AspNetCore.Components;

namespace Env3D.UI.Services;

/// <summary>Env3DClient の変化を購読して再描画するコンポーネントの基底。Watch で関心のある変化の種類を指定する。</summary>
public abstract class Env3DComponentBase : ComponentBase, IDisposable
{
    [Inject] protected Env3DClient Client { get; set; } = default!;

    /// <summary>再描画のきっかけにする変化。</summary>
    protected virtual Change Watch => Change.All;

    protected static string T(string key, params (string, object)[] p) => I18n.T(key, p);

    protected override async Task OnInitializedAsync()
    {
        Client.Changed += OnChanged;
        await Client.EnsureStartedAsync();
    }

    private void OnChanged(Change c)
    {
        if ((c & Watch) == 0) return;
        _ = InvokeAsync(StateHasChanged);
    }

    public virtual void Dispose() => Client.Changed -= OnChanged;
}
