using System.Collections.Concurrent;
using System.Diagnostics;

namespace UniPhys.Compute;

/// <summary>
/// カーネルの読み込みの記録。GPU の読み込み（命令列への変換と、ドライバの変換）は、初めの1回は1つで数十秒かかることがあり、
/// その間は GPU が働かないので、画面で待っている物を示し、実機で時間を測るのに使う。
/// </summary>
public static class KernelLoads
{
    private static readonly ConcurrentDictionary<long, (string Name, long Start)> running = new();
    private static readonly ConcurrentQueue<(string Name, double Seconds)> done = new();
    private static long number;
    [ThreadStatic] private static int here;

    /// <summary>呼んだスレッドで読み込んだ回数。描く前の準備に漏れが無いことを確かめるのに使う。</summary>
    public static int OnThisThread => here;

    /// <summary>読み込み中のうち、いちばん前から続いている物の名前と、経った秒数。無ければ null。</summary>
    public static (string Name, double Seconds)? Current =>
        running.IsEmpty ? null : running.Values.OrderBy(v => v.Start).Select(v => ((string, double)?)(v.Name, Stopwatch.GetElapsedTime(v.Start).TotalSeconds)).FirstOrDefault();

    /// <summary>読み終えたカーネルの名前と秒数。古い順。</summary>
    public static IReadOnlyList<(string Name, double Seconds)> Done => [.. done];

    internal static TKernel Time<TKernel>(string name, Func<TKernel> load)
    {
        var (id, start) = (Interlocked.Increment(ref number), Stopwatch.GetTimestamp());
        running[id] = (name, start);
        try
        {
            return load();
        }
        finally
        {
            running.TryRemove(id, out _);
            here++;
            done.Enqueue((name, Stopwatch.GetElapsedTime(start).TotalSeconds));
        }
    }
}
