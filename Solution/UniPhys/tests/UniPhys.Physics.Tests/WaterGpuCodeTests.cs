using System.Reflection;
using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Backends;
using ILGPU.Backends.EntryPoints;
using ILGPU.Runtime.Cuda;
using UniPhys.Compute;
using UniPhys.Physics.Continuum;

namespace UniPhys.Physics.Tests;

/// <summary>水の計算のカーネルは、GPU が無くても、CUDA 向けの命令列にできることを確かめる。CPU では通って GPU で落ちる書き方を、ここで見つける。</summary>
public class WaterGpuCodeTests
{
    [Fact]
    public void すべての水のカーネルがCUDA向けに変換できる()
    {
        using var context = Context.Create(ComputeDevices.Configure).FlattenStructures();
        // CUDA の変換器は、GPU の無い PC では公開の方法で作れない。
        var type = typeof(Context).Assembly.GetType("ILGPU.Backends.PTX.PTXBackend", true)!;
        var make = type.GetConstructors(BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Instance)[0];
        using var backend = (Backend)make.Invoke([.. make.GetParameters().Select(p =>
            p.ParameterType == typeof(Context) ? context
            : p.ParameterType == typeof(CudaArchitecture) ? CudaArchitecture.SM_75
            : p.ParameterType == typeof(CudaInstructionSet) ? (object)CudaInstructionSet.ISA_64 : null)]);
        var solver = typeof(WaterField).Assembly.GetTypes().Single(t => t.Name == "WaterSolver`2").MakeGenericType(typeof(float), typeof(Fp32));
        var kernels = solver.GetMethods(BindingFlags.NonPublic | BindingFlags.Static)
            .Where(m => !m.IsGenericMethod && m.ReturnType == typeof(void) && m.GetParameters() is [var first, ..] && first.ParameterType == typeof(Index1D)).ToArray();
        Assert.True(kernels.Length > 30, $"{kernels.Length} 個");
        var failed = new List<string>();
        foreach (var method in kernels)
        {
            try
            {
                backend.Compile(EntryPointDescription.FromImplicitlyGroupedKernel(method), default);
            }
            catch (Exception e)
            {
                failed.Add($"{method.Name}: {e.Message} {e.InnerException?.Message}");
            }
            var hidden = method.GetParameters().SelectMany(p => p.ParameterType.GetGenericArguments().Append(p.ParameterType)).Where(t => !t.IsVisible);
            failed.AddRange(hidden.Select(t => $"{method.Name}: {t.Name} が public でない"));
        }
        Assert.Empty(failed);
    }
}
