using System.Diagnostics;
using ILGPU.Runtime;

namespace UniPhys.Compute;

/// <summary>
/// カーネルごとの起動の回数と時間を記録する。どの計算に時間がかかるかを調べる時だけ、そのスレッドで始める。
/// 記録する間は、1回の起動ごとに前後でデバイスを待つので、全体は普段より遅くなる。計算の結果は変わらない。
/// </summary>
public sealed class KernelProbe : IDisposable
{
    [ThreadStatic] private static KernelProbe? current;
    private readonly Dictionary<string, (int Launches, double Seconds)> kernels = [];
    private readonly KernelProbe? outer = current;

    private KernelProbe() { }

    internal static KernelProbe? Current => current;

    /// <summary>呼んだスレッドで記録を始める。捨てると終える。</summary>
    public static KernelProbe Start() => current = new();

    public int Launches => kernels.Values.Sum(k => k.Launches);
    public double Seconds => kernels.Values.Sum(k => k.Seconds);

    /// <summary>時間の長い順のカーネル。</summary>
    public IEnumerable<(string Name, int Launches, double Seconds)> Longest =>
        kernels.OrderByDescending(k => k.Value.Seconds).Select(k => (k.Key, k.Value.Launches, k.Value.Seconds));

    internal static long Begin(Accelerator accelerator)
    {
        accelerator.Synchronize();
        return Stopwatch.GetTimestamp();
    }

    internal void End(string name, Accelerator accelerator, long start)
    {
        accelerator.Synchronize();
        var (launches, seconds) = kernels.GetValueOrDefault(name);
        kernels[name] = (launches + 1, seconds + Stopwatch.GetElapsedTime(start).TotalSeconds);
    }

    public void Dispose() => current = outer;
}
