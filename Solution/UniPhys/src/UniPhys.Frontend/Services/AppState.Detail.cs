using Grpc.Core;
using UniPhys.Contracts;

namespace UniPhys.Frontend.Services;

/// <summary>細かさごとの速さと誤差を測る画面の状態。</summary>
public sealed class DetailMeasurementState
{
    public int Finest { get; set; } = 1;
    public double Budget { get; set; } = 10;
    public List<DetailRow> Rows { get; } = [];
    public int? Measuring { get; set; }
    public int? Recommended { get; set; }
    public double Speed { get; set; }
    public Text? Message { get; set; }
    public CancellationTokenSource? Running { get; set; }
}

public sealed partial class AppState
{
    public DetailMeasurementState? DetailDialog { get; private set; }

    public void ShowDetail()
    {
        DetailDialog = new();
        Changed?.Invoke();
    }

    public void HideDetail()
    {
        DetailDialog?.Running?.Cancel();
        DetailDialog = null;
        Changed?.Invoke();
    }

    public void CancelDetail() => DetailDialog?.Running?.Cancel();

    public async Task MeasureDetail()
    {
        if (DetailDialog is not { Running: null } state)
            return;
        using var cancel = new CancellationTokenSource();
        state.Running = cancel;
        state.Rows.Clear();
        (state.Recommended, state.Message, state.Measuring) = (null, null, state.Finest);
        Changed?.Invoke();
        try
        {
            using var call = simulation.MeasureDetail(new() { Finest = state.Finest, Budget = state.Budget }, cancellationToken: cancel.Token);
            await foreach (var report in call.ResponseStream.ReadAllAsync(cancel.Token))
            {
                if (report.Row is { } row)
                    state.Rows.Add(row);
                state.Measuring = report.HasMeasuring ? report.Measuring : null;
                state.Recommended = report.HasRecommended ? report.Recommended : state.Recommended;
                state.Speed = report.Row is null && report.Speed == 0 ? state.Speed : report.Speed;
                state.Message = report.Message ?? state.Message;
                Changed?.Invoke();
            }
        }
        catch (RpcException e) when (e.StatusCode != StatusCode.Cancelled)
        {
            Notify(e.Status.Detail, true);
        }
        catch (Exception) when (cancel.IsCancellationRequested)
        {
            // 中止した。測り終えた分は残す。
        }
        finally
        {
            (state.Running, state.Measuring) = (null, null);
            Changed?.Invoke();
        }
    }
}
