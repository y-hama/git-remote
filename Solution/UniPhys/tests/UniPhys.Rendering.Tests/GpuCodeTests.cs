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
        foreach (var name in new[] { "TraceBlock", "SupersampleBlock", "BounceBlock", "ReflectBlock" })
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
