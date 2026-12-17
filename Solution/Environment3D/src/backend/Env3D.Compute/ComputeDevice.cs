using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;
using ILGPU.Runtime.CPU;
using ILGPU.Runtime.Cuda;
using ILGPU.Runtime.OpenCL;

namespace Env3D.Compute;

public enum DeviceKind { Cuda, OpenCL, Cpu }

/// <summary>デバイスの希望。Auto は CUDA → OpenCL (倍精度対応のみ) → CPU の順に選ぶ (設計 01 §6.1)。</summary>
public enum DevicePreference { Auto, Cuda, OpenCL, Cpu }

/// <summary>ILGPU のアクセラレータを包む計算デバイス。</summary>
public sealed class ComputeDevice : IDisposable
{
    private readonly Context _context;

    private ComputeDevice(Context context, Accelerator accelerator, DeviceKind kind)
    {
        _context = context; Accelerator = accelerator; Kind = kind;
    }

    public DeviceKind Kind { get; }
    public Accelerator Accelerator { get; }
    public string Name => Accelerator.Name;
    /// <summary>CPU と CUDA は倍精度に対応。OpenCL は cl_khr_fp64 を持つ機器のみ選ぶ。</summary>
    public bool SupportsFp64 => true;

    public static ComputeDevice Create(DevicePreference pref = DevicePreference.Auto)
    {
        // Atan2 などは ILGPU.Algorithms を有効にしないと CUDA/OpenCL で使えない (CPU では動くので見落としやすい)
        // 決定的な計算のため、高速演算モード (精度を落とす数学関数) は使わない (設計 01 §6.2)
        var context = Context.Create(b => b.Default().EnableAlgorithms().Optimize(OptimizationLevel.O1).Math(MathMode.Default));
        try
        {
            if (pref is DevicePreference.Auto or DevicePreference.Cuda)
            {
                var cuda = context.GetCudaDevices();
                if (cuda.Count > 0) return new(context, cuda[0].CreateAccelerator(context), DeviceKind.Cuda);
                if (pref == DevicePreference.Cuda) throw new InvalidOperationException("CUDA デバイスが見つかりません");
            }
            if (pref is DevicePreference.Auto or DevicePreference.OpenCL)
            {
                foreach (var cl in context.GetCLDevices())
                {
                    if (cl.Capabilities.Float64)
                        return new(context, cl.CreateAccelerator(context), DeviceKind.OpenCL);
                }
                if (pref == DevicePreference.OpenCL) throw new InvalidOperationException("倍精度対応の OpenCL デバイスが見つかりません");
            }
            return new(context, context.CreateCPUAccelerator(0), DeviceKind.Cpu);
        }
        catch
        {
            context.Dispose();
            throw;
        }
    }

    /// <summary>物理用・描画用など、別々の処理の流れ (ストリーム) を作る。</summary>
    public AcceleratorStream CreateStream() => Accelerator.CreateStream();

    public static DevicePreference ParsePreference(string? s) => s?.ToLowerInvariant() switch
    {
        "cuda" => DevicePreference.Cuda,
        "opencl" => DevicePreference.OpenCL,
        "cpu" => DevicePreference.Cpu,
        _ => DevicePreference.Auto,
    };

    public void Dispose()
    {
        Accelerator.Dispose();
        _context.Dispose();
    }
}
