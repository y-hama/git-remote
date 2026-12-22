using Microsoft.AspNetCore.Components;
using UniPhys.Frontend.Services;

namespace UniPhys.Frontend.Components;

/// <summary>AppState が変わるたびに描き直す部品の共通部分。</summary>
public abstract class AppComponent : ComponentBase, IDisposable
{
    [Inject] protected AppState App { get; set; } = null!;
    protected Texts L => App.L;

    protected override void OnInitialized() => App.Changed += OnChanged;
    private void OnChanged() => _ = InvokeAsync(StateHasChanged);

    public virtual void Dispose()
    {
        App.Changed -= OnChanged;
        GC.SuppressFinalize(this);
    }
}
