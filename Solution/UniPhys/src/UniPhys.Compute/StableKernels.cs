using System.Collections.Concurrent;
using System.Reflection;
using System.Runtime.CompilerServices;
using System.Text.RegularExpressions;
using ILGPU;
using ILGPU.Backends;
using ILGPU.Backends.EntryPoints;
using ILGPU.Runtime;

namespace UniPhys.Compute;

/// <summary>
/// CUDA へ渡すプログラム（PTX）の中の番号を付け直してから、カーネルを読み込む。
/// </summary>
/// <remarks>
/// ILGPU は、関数や引数の名前に、プロセスの中で順に振る番号を付ける。番号は先に何を作ったかで変わるので、
/// 同じカーネルでも文字列が変わり、ドライバが変換の結果を使い回せず、開くシーンによって数十秒の変換をやり直していた。
/// 現れた順の番号に付け直せば、同じカーネルはいつも同じ文字列になる。名前が変わるだけで、計算は変わらない。
/// </remarks>
public static partial class StableKernels
{
    private static readonly ConditionalWeakTable<Accelerator, ConcurrentDictionary<MethodInfo, Kernel>> Loaded = [];

    [GeneratedRegex(@"(?<=[A-Za-z0-9])_\d+(?![0-9A-Za-z])")]
    private static partial Regex Numbers();

    /// <summary>名前の番号（_123）を、現れた順に 1 から付け直す。指示の行（.target sm_75 の GPU の型など）は変えない。</summary>
    public static string Renumber(string code)
    {
        var found = new Dictionary<string, int>();
        string Next(Match m)
        {
            if (!found.TryGetValue(m.Value, out var number))
                found.Add(m.Value, number = found.Count + 1);
            return $"_{number}";
        }
        var lines = code.Split('\n');
        for (var i = 0; i < lines.Length; i++)
            if (!lines[i].StartsWith(".version", StringComparison.Ordinal) && !lines[i].StartsWith(".target", StringComparison.Ordinal) && !lines[i].StartsWith(".address_size", StringComparison.Ordinal))
                lines[i] = Numbers().Replace(lines[i], Next);
        return string.Join('\n', lines);
    }

    /// <summary>
    /// 変換の前に、ILGPU が覚えている中間の形を捨てる。残っていると、前に作ったカーネルと共有する部分の順が変わり、
    /// レジスタの使い方まで変わる。
    /// </summary>
    public static void Forget(Context context) => context.ClearCache(ClearCacheMode.Default);

    private static Kernel Named(Accelerator accelerator, MethodInfo method) =>
        Loaded.GetValue(accelerator, _ => new()).GetOrAdd(method, _ =>
        {
            CompiledKernel compiled;
            // 描画と計算の準備は別のスレッドで進むので、捨ててから作り終えるまでを1つずつにする。
            lock (Loaded)
            {
                Forget(accelerator.Context);
                compiled = accelerator.CompileKernel(EntryPointDescription.FromImplicitlyGroupedKernel(method));
            }
            // 文字列を差し替える公開の方法が無い。見つからなければ、そのまま読み込む（遅くなるだけで、結果は同じ）。
            if (compiled.GetType().GetField("<PTXAssembly>k__BackingField", BindingFlags.NonPublic | BindingFlags.Instance) is { } field)
                field.SetValue(compiled, Renumber((string)field.GetValue(compiled)!));
            return accelerator.LoadAutoGroupedKernel(compiled);
        });

    public static Action<Index1D, T1> LoadStable<T1>(this Accelerator accelerator, Action<Index1D, T1> kernel) where T1 : struct
    {
        if (accelerator.AcceleratorType != AcceleratorType.Cuda)
            return accelerator.LoadAutoGroupedStreamKernel<Index1D, T1>(kernel);
        var launch = Named(accelerator, kernel.Method).CreateLauncherDelegate<Action<AcceleratorStream, Index1D, T1>>();
        return (index, a1) => launch(accelerator.DefaultStream, index, a1);
    }

    public static Action<Index1D, T1, T2> LoadStable<T1, T2>(this Accelerator accelerator, Action<Index1D, T1, T2> kernel) where T1 : struct where T2 : struct
    {
        if (accelerator.AcceleratorType != AcceleratorType.Cuda)
            return accelerator.LoadAutoGroupedStreamKernel<Index1D, T1, T2>(kernel);
        var launch = Named(accelerator, kernel.Method).CreateLauncherDelegate<Action<AcceleratorStream, Index1D, T1, T2>>();
        return (index, a1, a2) => launch(accelerator.DefaultStream, index, a1, a2);
    }

    public static Action<Index1D, T1, T2, T3> LoadStable<T1, T2, T3>(this Accelerator accelerator, Action<Index1D, T1, T2, T3> kernel) where T1 : struct where T2 : struct where T3 : struct
    {
        if (accelerator.AcceleratorType != AcceleratorType.Cuda)
            return accelerator.LoadAutoGroupedStreamKernel<Index1D, T1, T2, T3>(kernel);
        var launch = Named(accelerator, kernel.Method).CreateLauncherDelegate<Action<AcceleratorStream, Index1D, T1, T2, T3>>();
        return (index, a1, a2, a3) => launch(accelerator.DefaultStream, index, a1, a2, a3);
    }

    public static Action<Index1D, T1, T2, T3, T4> LoadStable<T1, T2, T3, T4>(this Accelerator accelerator, Action<Index1D, T1, T2, T3, T4> kernel) where T1 : struct where T2 : struct where T3 : struct where T4 : struct
    {
        if (accelerator.AcceleratorType != AcceleratorType.Cuda)
            return accelerator.LoadAutoGroupedStreamKernel<Index1D, T1, T2, T3, T4>(kernel);
        var launch = Named(accelerator, kernel.Method).CreateLauncherDelegate<Action<AcceleratorStream, Index1D, T1, T2, T3, T4>>();
        return (index, a1, a2, a3, a4) => launch(accelerator.DefaultStream, index, a1, a2, a3, a4);
    }

    public static Action<Index1D, T1, T2, T3, T4, T5> LoadStable<T1, T2, T3, T4, T5>(this Accelerator accelerator, Action<Index1D, T1, T2, T3, T4, T5> kernel) where T1 : struct where T2 : struct where T3 : struct where T4 : struct where T5 : struct
    {
        if (accelerator.AcceleratorType != AcceleratorType.Cuda)
            return accelerator.LoadAutoGroupedStreamKernel<Index1D, T1, T2, T3, T4, T5>(kernel);
        var launch = Named(accelerator, kernel.Method).CreateLauncherDelegate<Action<AcceleratorStream, Index1D, T1, T2, T3, T4, T5>>();
        return (index, a1, a2, a3, a4, a5) => launch(accelerator.DefaultStream, index, a1, a2, a3, a4, a5);
    }

    public static Action<Index1D, T1, T2, T3, T4, T5, T6> LoadStable<T1, T2, T3, T4, T5, T6>(this Accelerator accelerator, Action<Index1D, T1, T2, T3, T4, T5, T6> kernel) where T1 : struct where T2 : struct where T3 : struct where T4 : struct where T5 : struct where T6 : struct
    {
        if (accelerator.AcceleratorType != AcceleratorType.Cuda)
            return accelerator.LoadAutoGroupedStreamKernel<Index1D, T1, T2, T3, T4, T5, T6>(kernel);
        var launch = Named(accelerator, kernel.Method).CreateLauncherDelegate<Action<AcceleratorStream, Index1D, T1, T2, T3, T4, T5, T6>>();
        return (index, a1, a2, a3, a4, a5, a6) => launch(accelerator.DefaultStream, index, a1, a2, a3, a4, a5, a6);
    }

    public static Action<Index1D, T1, T2, T3, T4, T5, T6, T7> LoadStable<T1, T2, T3, T4, T5, T6, T7>(this Accelerator accelerator, Action<Index1D, T1, T2, T3, T4, T5, T6, T7> kernel) where T1 : struct where T2 : struct where T3 : struct where T4 : struct where T5 : struct where T6 : struct where T7 : struct
    {
        if (accelerator.AcceleratorType != AcceleratorType.Cuda)
            return accelerator.LoadAutoGroupedStreamKernel<Index1D, T1, T2, T3, T4, T5, T6, T7>(kernel);
        var launch = Named(accelerator, kernel.Method).CreateLauncherDelegate<Action<AcceleratorStream, Index1D, T1, T2, T3, T4, T5, T6, T7>>();
        return (index, a1, a2, a3, a4, a5, a6, a7) => launch(accelerator.DefaultStream, index, a1, a2, a3, a4, a5, a6, a7);
    }

    public static Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8> LoadStable<T1, T2, T3, T4, T5, T6, T7, T8>(this Accelerator accelerator, Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8> kernel) where T1 : struct where T2 : struct where T3 : struct where T4 : struct where T5 : struct where T6 : struct where T7 : struct where T8 : struct
    {
        if (accelerator.AcceleratorType != AcceleratorType.Cuda)
            return accelerator.LoadAutoGroupedStreamKernel<Index1D, T1, T2, T3, T4, T5, T6, T7, T8>(kernel);
        var launch = Named(accelerator, kernel.Method).CreateLauncherDelegate<Action<AcceleratorStream, Index1D, T1, T2, T3, T4, T5, T6, T7, T8>>();
        return (index, a1, a2, a3, a4, a5, a6, a7, a8) => launch(accelerator.DefaultStream, index, a1, a2, a3, a4, a5, a6, a7, a8);
    }

    public static Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9> LoadStable<T1, T2, T3, T4, T5, T6, T7, T8, T9>(this Accelerator accelerator, Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9> kernel) where T1 : struct where T2 : struct where T3 : struct where T4 : struct where T5 : struct where T6 : struct where T7 : struct where T8 : struct where T9 : struct
    {
        if (accelerator.AcceleratorType != AcceleratorType.Cuda)
            return accelerator.LoadAutoGroupedStreamKernel<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9>(kernel);
        var launch = Named(accelerator, kernel.Method).CreateLauncherDelegate<Action<AcceleratorStream, Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9>>();
        return (index, a1, a2, a3, a4, a5, a6, a7, a8, a9) => launch(accelerator.DefaultStream, index, a1, a2, a3, a4, a5, a6, a7, a8, a9);
    }

    public static Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10> LoadStable<T1, T2, T3, T4, T5, T6, T7, T8, T9, T10>(this Accelerator accelerator, Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10> kernel) where T1 : struct where T2 : struct where T3 : struct where T4 : struct where T5 : struct where T6 : struct where T7 : struct where T8 : struct where T9 : struct where T10 : struct
    {
        if (accelerator.AcceleratorType != AcceleratorType.Cuda)
            return accelerator.LoadAutoGroupedStreamKernel<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10>(kernel);
        var launch = Named(accelerator, kernel.Method).CreateLauncherDelegate<Action<AcceleratorStream, Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10>>();
        return (index, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10) => launch(accelerator.DefaultStream, index, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10);
    }

    public static Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11> LoadStable<T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11>(this Accelerator accelerator, Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11> kernel) where T1 : struct where T2 : struct where T3 : struct where T4 : struct where T5 : struct where T6 : struct where T7 : struct where T8 : struct where T9 : struct where T10 : struct where T11 : struct
    {
        if (accelerator.AcceleratorType != AcceleratorType.Cuda)
            return accelerator.LoadAutoGroupedStreamKernel<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11>(kernel);
        var launch = Named(accelerator, kernel.Method).CreateLauncherDelegate<Action<AcceleratorStream, Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11>>();
        return (index, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11) => launch(accelerator.DefaultStream, index, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11);
    }

    public static Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12> LoadStable<T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12>(this Accelerator accelerator, Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12> kernel) where T1 : struct where T2 : struct where T3 : struct where T4 : struct where T5 : struct where T6 : struct where T7 : struct where T8 : struct where T9 : struct where T10 : struct where T11 : struct where T12 : struct
    {
        if (accelerator.AcceleratorType != AcceleratorType.Cuda)
            return accelerator.LoadAutoGroupedStreamKernel<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12>(kernel);
        var launch = Named(accelerator, kernel.Method).CreateLauncherDelegate<Action<AcceleratorStream, Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12>>();
        return (index, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11, a12) => launch(accelerator.DefaultStream, index, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11, a12);
    }

    public static Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12, T13> LoadStable<T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12, T13>(this Accelerator accelerator, Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12, T13> kernel) where T1 : struct where T2 : struct where T3 : struct where T4 : struct where T5 : struct where T6 : struct where T7 : struct where T8 : struct where T9 : struct where T10 : struct where T11 : struct where T12 : struct where T13 : struct
    {
        if (accelerator.AcceleratorType != AcceleratorType.Cuda)
            return accelerator.LoadAutoGroupedStreamKernel<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12, T13>(kernel);
        var launch = Named(accelerator, kernel.Method).CreateLauncherDelegate<Action<AcceleratorStream, Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12, T13>>();
        return (index, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11, a12, a13) => launch(accelerator.DefaultStream, index, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11, a12, a13);
    }

    public static Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12, T13, T14> LoadStable<T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12, T13, T14>(this Accelerator accelerator, Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12, T13, T14> kernel) where T1 : struct where T2 : struct where T3 : struct where T4 : struct where T5 : struct where T6 : struct where T7 : struct where T8 : struct where T9 : struct where T10 : struct where T11 : struct where T12 : struct where T13 : struct where T14 : struct
    {
        if (accelerator.AcceleratorType != AcceleratorType.Cuda)
            return accelerator.LoadAutoGroupedStreamKernel<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12, T13, T14>(kernel);
        var launch = Named(accelerator, kernel.Method).CreateLauncherDelegate<Action<AcceleratorStream, Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12, T13, T14>>();
        return (index, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11, a12, a13, a14) => launch(accelerator.DefaultStream, index, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11, a12, a13, a14);
    }
}
