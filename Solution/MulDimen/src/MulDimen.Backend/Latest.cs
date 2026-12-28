using System.Threading.Channels;

namespace MulDimen.Backend;

/// <summary>最新の値だけを配る。受け取りが遅い相手には、途中の値を飛ばす。</summary>
public sealed class Latest<T> where T : class
{
    private readonly Lock gate = new();
    private readonly List<Channel<T>> readers = [];
    private T? last;

    public void Publish(T value)
    {
        lock (gate)
        {
            last = value;
            foreach (var reader in readers)
                reader.Writer.TryWrite(value);
        }
    }

    public async IAsyncEnumerable<T> Read([System.Runtime.CompilerServices.EnumeratorCancellation] CancellationToken stop)
    {
        var channel = Channel.CreateBounded<T>(new BoundedChannelOptions(1) { FullMode = BoundedChannelFullMode.DropOldest });
        lock (gate)
        {
            readers.Add(channel);
            if (last is not null)
                channel.Writer.TryWrite(last);
        }
        try
        {
            await foreach (var value in channel.Reader.ReadAllAsync(stop))
                yield return value;
        }
        finally
        {
            lock (gate)
                readers.Remove(channel);
        }
    }
}
