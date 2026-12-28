using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;
using ILGPU.Runtime.CPU;
using ILGPU.Runtime.Cuda;
using ILGPU.Runtime.OpenCL;

namespace UniPhys.Compute;

public enum DeviceKind { Cpu, Cuda, OpenCl }

public enum DeviceRole { Physics, Rendering, Analysis }

/// <param name="Id">PC の中で変わりにくい識別名。設定の保存に使う。</param>
/// <param name="MemoryBytes">デバイスのメモリ量。CPU では OS が使える量。</param>
/// <param name="Failure">使えない理由。使える場合は null。</param>
public sealed record DeviceInfo(string Id, string Name, DeviceKind Kind, long MemoryBytes, string? Failure)
{
    public bool IsUsable => Failure is null;
}

/// <summary>デバイスの列挙、動作確認、役割の割当を行う。GPU が使えなければ CPU で動く。</summary>
public sealed class ComputeDevices : IDisposable
{
    private readonly Context context;
    private readonly Dictionary<string, Accelerator> accelerators = [];
    /// <summary>物理の計算だけに使うアクセラレータ。描画と同じデバイスでも、命令の列を分けて、別々のスレッドから同時に使えるようにする。</summary>
    private readonly Dictionary<string, Accelerator> physics = [];
    private readonly Dictionary<DeviceRole, string> roles = [];

    /// <param name="cpuOnly">GPU を探さない。テストや比較に使う。</param>
    public ComputeDevices(bool cpuOnly = false)
    {
        context = Context.Create(b =>
        {
            Configure(b);
            // 既定の CPU デバイスは 16 スレッドの作業グループを模擬し、同期待ちで約3倍遅い。最小のグループを使う。
            b.CPU(new CPUDevice(2, 1, Math.Max(1, Environment.ProcessorCount / 2)));
            if (!cpuOnly)
                b.Cuda().OpenCL();
        }).FlattenStructures();
        var list = new List<DeviceInfo>();
        foreach (var device in context)
        {
            list.Add(Open(device, list.Count(d => d.Name == device.Name)));
        }
        Devices = list;
        foreach (var role in Enum.GetValues<DeviceRole>())
            roles[role] = Preferred(role).Id;
    }

    /// <summary>カーネルを GPU 向けに変換する時の設定。テストで、同じ設定の命令列を調べる。</summary>
    public static void Configure(Context.Builder b)
    {
        b.EnableAlgorithms().Optimize(OptimizationLevel.O2);
        // GPU のカーネルは、関数を全部は展開しない。全部展開すると、光線追跡のカーネルの準備（ドライバの変換）が1つ約40秒かかり、初めの画が出ない（D-291）。
        b.Inlining(Environment.GetEnvironmentVariable("UNIPHYS_GPU_INLINE") == "full" ? InliningMode.Default : InliningMode.Conservative);
        if (Environment.GetEnvironmentVariable("UNIPHYS_GPU_TRIG") != "xmath")
            Trig.Register(b);
    }

    public IReadOnlyList<DeviceInfo> Devices { get; }

    public DeviceInfo DeviceFor(DeviceRole role) => Devices.First(d => d.Id == roles[role]);

    public Accelerator AcceleratorFor(DeviceRole role)
    {
        var id = roles[role];
        if (role != DeviceRole.Physics)
            return accelerators[id];
        lock (physics)
            return physics.TryGetValue(id, out var own) ? own : physics[id] = accelerators[id].Device.CreateAccelerator(context);
    }

    /// <summary>役割のデバイスに、命令の列を分けたアクセラレータを新しく作る。呼んだ側が捨てる。</summary>
    public Accelerator CreateAccelerator(DeviceRole role)
    {
        lock (physics)
            return accelerators[roles[role]].Device.CreateAccelerator(context);
    }

    /// <summary>指定のデバイスに、アクセラレータを新しく作る。呼んだ側が捨てる。</summary>
    public Accelerator CreateAccelerator(DeviceInfo device)
    {
        lock (physics)
            return accelerators[device.Id].Device.CreateAccelerator(context);
    }

    /// <summary>CPU のアクセラレータを新しく作る。呼んだ側が捨てる。</summary>
    public Accelerator CreateCpuAccelerator()
    {
        lock (physics)
            return accelerators[Devices.First(d => d.Kind == DeviceKind.Cpu).Id].Device.CreateAccelerator(context);
    }

    public Accelerator Accelerator(DeviceInfo device) => accelerators[device.Id];

    /// <summary>役割を割り当てる。無くなった、または使えないデバイスなら false を返し、割当を変えない。</summary>
    public bool Assign(DeviceRole role, string deviceId)
    {
        if (!accelerators.ContainsKey(deviceId))
            return false;
        roles[role] = deviceId;
        return true;
    }

    public void Dispose()
    {
        foreach (var accelerator in accelerators.Values.Concat(physics.Values))
            accelerator.Dispose();
        context.Dispose();
    }

    private DeviceInfo Open(Device device, int duplicate)
    {
        var kind = device.AcceleratorType switch
        {
            AcceleratorType.Cuda => DeviceKind.Cuda,
            AcceleratorType.OpenCL => DeviceKind.OpenCl,
            _ => DeviceKind.Cpu,
        };
        var id = $"{kind}:{device.Name}" + (duplicate > 0 ? $"#{duplicate + 1}" : "");
        var memory = kind == DeviceKind.Cpu ? GC.GetGCMemoryInfo().TotalAvailableMemoryBytes : device.MemorySize;
        Accelerator? accelerator = null;
        try
        {
            accelerator = device.CreateAccelerator(context);
            SelfTest(accelerator);
            accelerators.Add(id, accelerator);
            return new(id, device.Name, kind, memory, null);
        }
        catch (Exception e) when (kind != DeviceKind.Cpu)
        {
            // ドライバの不具合などで GPU が使えなくても、起動は続ける。
            accelerator?.Dispose();
            return new(id, device.Name, kind, memory, e.Message);
        }
    }

    /// <summary>GPU は CUDA、OpenCL の順。解析は、物理と描画の邪魔をしないよう CUDA 以外を優先する。</summary>
    private DeviceInfo Preferred(DeviceRole role)
    {
        DeviceKind[] order = role == DeviceRole.Analysis
            ? [DeviceKind.OpenCl, DeviceKind.Cpu]
            : [DeviceKind.Cuda, DeviceKind.OpenCl, DeviceKind.Cpu];
        return Devices.Where(d => d.IsUsable && order.Contains(d.Kind))
            .OrderBy(d => Array.IndexOf(order, d.Kind)).ThenByDescending(d => d.MemoryBytes).First();
    }

    private static void SelfTest(Accelerator accelerator)
    {
        using var buffer = accelerator.Allocate1D<float>(256);
        accelerator.LoadAutoGroupedStreamKernel<Index1D, ArrayView<float>>(SelfTestKernel)(256, buffer.View);
        accelerator.Synchronize();
        var values = buffer.GetAsArray1D();
        for (var i = 0; i < values.Length; i++)
            if (Math.Abs(values[i] - Math.Sqrt(i)) > 1e-4)
                throw new InvalidOperationException($"計算結果が正しくありません（{i}: {values[i]}）");
    }

    private static void SelfTestKernel(Index1D i, ArrayView<float> v) => v[i] = XMath.Sqrt((float)i.X);
}
