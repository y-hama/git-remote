using ILGPU.Runtime;

namespace UniPhys.Compute;

/// <summary>
/// 区画ごとに途中の値（合計など）を出すカーネルで、1つの区画（1つのスレッドが順に受け持つ格子）の大きさを、実行する機器の性質から決める。
/// 特定の機種の測定値は使わない。
/// </summary>
/// <remarks>
/// GPU は、同時に実行できるスレッドが多い。区画が大きいとスレッドが足りず、演算器が遊び、隣のスレッドが離れた場所を読むのでメモリの読み出しもまとまらない。
/// そこで、同時に実行できる数の <see cref="Waiting"/> 倍のスレッドができる大きさまで小さくする（メモリを待つ間に、次のスレッドが進む）。
/// それより小さくしても並列は増えず、途中の値と、それをまとめる計算（<see cref="Reduction{T}"/>）が増えるだけになる。
/// CPU は、区画1つが呼び出し1回なので、呼び出しの手間が目立たない大きさにする。
/// </remarks>
public static class BlockSize
{
    /// <summary>CPU の区画の大きさ。</summary>
    public const int Cpu = 256;
    /// <summary>GPU で、同時に実行できる数の何倍のスレッドを作るか。</summary>
    public const int Waiting = 4;

    /// <param name="records">区画ごとの途中の値の数。区画の数との積が格子の数を超えないようにする（超えると、途中の値が格子1面分より多くのメモリを使う）。</param>
    public static int For(Accelerator accelerator, long cells, int records = 1) =>
        accelerator.AcceleratorType == AcceleratorType.CPU ? Cpu : Gpu(accelerator.MaxNumThreads, cells, records);

    /// <param name="threads">GPU が同時に実行できるスレッドの数。</param>
    public static int Gpu(long threads, long cells, int records = 1)
    {
        var wanted = Waiting * Math.Max(1, threads);
        return (int)Math.Max(Math.Max(1, records), (cells + wanted - 1) / wanted);
    }
}
