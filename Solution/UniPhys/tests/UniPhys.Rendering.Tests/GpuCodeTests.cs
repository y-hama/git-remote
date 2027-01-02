using System.Reflection;
using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Backends;
using ILGPU.Backends.EntryPoints;
using ILGPU.Runtime.Cuda;
using UniPhys.Compute;

namespace UniPhys.Rendering.Tests;

/// <summary>GPU が無くても、CUDA 向けの命令列を作って、遅くなる計算が混ざっていないかを調べる。</summary>
public class GpuCodeTests
{
    [Fact]
    public void Ray_tracing_kernels_stay_small_and_fast()
    {
        using var context = Context.Create(ComputeDevices.Configure).FlattenStructures();
        // CUDA の変換器は、GPU の無い PC では公開の方法で作れない。
        var type = typeof(Context).Assembly.GetType("ILGPU.Backends.PTX.PTXBackend", true)!;
        var make = type.GetConstructors(BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Instance)[0];
        using var backend = (Backend)make.Invoke([.. make.GetParameters().Select(p =>
            p.ParameterType == typeof(Context) ? context
            : p.ParameterType == typeof(CudaArchitecture) ? CudaArchitecture.SM_75
            : p.ParameterType == typeof(CudaInstructionSet) ? (object)CudaInstructionSet.ISA_64 : null)]);
        foreach (var name in new[] { "TraceBlock", "SupersampleBlock", "BounceBlock", "ReflectBlock", "BlendBlock", "SettleBlock" })
        {
            var method = typeof(RayTracer).GetMethod(name, BindingFlags.NonPublic | BindingFlags.Static)!;
            var compiled = backend.Compile(EntryPointDescription.FromImplicitlyGroupedKernel(method), default);
            var code = (string)compiled.GetType().GetProperty("PTXAssembly")!.GetValue(compiled)!;
            Assert.DoesNotContain("NextVectorIteration", code);
            Assert.DoesNotContain("NextRotateIteration", code);
            // ドライバの変換の時間は、命令の数より急に増える。全部展開していた時の TraceBlock は10万行を超え、約40秒かかった。
            Assert.True(code.Count(c => c == '\n') < 50_000, $"{name} {code.Count(c => c == '\n')} 行");
        }
    }
}

/// <summary>画面の初めの画像で使うカーネルは、描く前の準備で読み込み終えている。GPU では、描画のスレッドで変換すると、その間は画面も計算も止まる。</summary>
public class KernelPreparationTests
{
    [Fact]
    public void The_first_picture_loads_no_kernel_after_preparation()
    {
        using var devices = new ComputeDevices(true);
        using var tracer = new RayTracer(devices.AcceleratorFor(DeviceRole.Rendering), _ => null);
        tracer.PrepareSmoothing();
        var path = Path.Combine(AppContext.BaseDirectory, "../../../../../scenes/mb-water-spill.uniphys.json");
        var scene = UniPhys.Core.SceneSerializer.Load(path, out _);
        var before = KernelLoads.OnThisThread;
        tracer.Render(scene, Camera.Of(scene), 64, 36, smooth: true);
        Assert.True(before == KernelLoads.OnThisThread, string.Join(",", KernelLoads.Done.TakeLast(KernelLoads.OnThisThread - before).Select(k => k.Name)));
    }
}

/// <summary>CUDA へ渡すプログラムは、先に何を作ったかによらず同じ文字列になる（違うと、ドライバが変換をやり直す）。</summary>
public class StableCodeTests
{
    [Fact]
    public void Renumbered_code_does_not_depend_on_what_was_compiled_before()
    {
        string Code(params string[] names)
        {
            using var context = Context.Create(ComputeDevices.Configure).FlattenStructures();
            var type = typeof(Context).Assembly.GetType("ILGPU.Backends.PTX.PTXBackend", true)!;
            var make = type.GetConstructors(BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Instance)[0];
            using var backend = (Backend)make.Invoke([.. make.GetParameters().Select(p =>
                p.ParameterType == typeof(Context) ? context
                : p.ParameterType == typeof(CudaArchitecture) ? CudaArchitecture.SM_75
                : p.ParameterType == typeof(CudaInstructionSet) ? (object)CudaInstructionSet.ISA_64 : null)]);
            var code = "";
            foreach (var name in names)
            {
                StableKernels.Forget(context);
                var compiled = backend.Compile(EntryPointDescription.FromImplicitlyGroupedKernel(typeof(RayTracer).GetMethod(name, BindingFlags.NonPublic | BindingFlags.Static)!), default);
                code = (string)compiled.GetType().GetProperty("PTXAssembly")!.GetValue(compiled)!;
            }
            return code;
        }
        foreach (var name in new[] { "TraceBlock", "SupersampleBlock", "BounceBlock", "ReflectBlock" })
        {
            var (first, later) = (Code(name), Code("BlendBlock", name));
            Assert.NotEqual(first, later);
            Assert.Equal(StableKernels.Renumber(first), StableKernels.Renumber(later));
            Assert.Contains(".target sm_75", StableKernels.Renumber(first));
        }
    }
}
