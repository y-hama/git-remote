namespace UniPhys.Compute;

/// <summary>
/// 計算量を数える。機器の速さによらず、何個の要素を何回更新し、およそ何バイトを読み書きするかを、処理の名前ごとに積み上げる。
/// 数える時だけ、そのスレッドで始める。計算の結果と速さは変わらない。
/// </summary>
/// <remarks>
/// カーネルは、起動の入口（<see cref="Kernels"/>）で自動で数える（起動の数 × 1つが受け持つ要素の数）。
/// バイト数は、引数の配列の要素の大きさを足したもので、目安（構造体の中の配列は数えず、全部の値を読むとは限らない）。
/// 区画の大きさは機器で変わるので、場面どうしの比較は CPU で数える。
/// </remarks>
public sealed class WorkMeter : IDisposable
{
    [ThreadStatic] private static WorkMeter? current;
    private readonly Dictionary<string, (double Updates, double Bytes)> parts = [];
    private readonly WorkMeter? outer = current;

    private WorkMeter() { }

    public static WorkMeter? Current => current;

    public static WorkMeter Start() => current = new();

    public double Updates { get; private set; }
    public double Bytes { get; private set; }

    /// <summary>更新の多い順。</summary>
    public IEnumerable<(string Name, double Updates, double Bytes)> Largest =>
        parts.OrderByDescending(p => p.Value.Updates).Select(p => (p.Key, p.Value.Updates, p.Value.Bytes));

    public void Add(string name, double updates, double bytesEach)
    {
        var (u, b) = parts.GetValueOrDefault(name);
        parts[name] = (u + updates, b + updates * bytesEach);
        Updates += updates;
        Bytes += updates * bytesEach;
    }

    public void Dispose() => current = outer;
}

/// <summary>1回の呼び出しが、いくつもの要素を受け持つカーネルの、区画の引数。</summary>
public interface IPerThread
{
    int Items { get; }
}
