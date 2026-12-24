using System.Reflection;
using System.Text.RegularExpressions;
using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Backends.EntryPoints;
using ILGPU.Backends.OpenCL;
using ILGPU.Runtime;
using ILGPU.Runtime.OpenCL;
using UniPhys.Physics;
using UniPhys.Physics.Continuum;

namespace UniPhys.Compute.Tests;

/// <summary>
/// ILGPU 1.5.3 が OpenCL 用に変換したコードの誤りを、GPU の無い環境でも見つける（仕様06「カーネルのループの書き方」）。
/// </summary>
/// <remarks>
/// 変換器は、ループで持ち越す変数の元の値を一時変数に写すことがある。その一時変数を、写していない別の道すじでも読んでしまう誤りがある。
/// CPU は元のコードをそのまま実行するので、CPU で動かすテストでは見つからない。
/// </remarks>
public class KernelCodeTests
{
    [Fact]
    public void Kernels_do_not_read_stale_loop_values_on_OpenCL()
    {
        var kernels = All();
        // 探し方が壊れて、何も調べずに合格するのを防ぐ。
        Assert.True(kernels.Length > 100, $"見つかったカーネルは {kernels.Length} 個だけです");
        using var compiler = new Compiler();
        Assert.Empty(kernels.Where(k => StaleReads(compiler.Source(k)).Count > 0).Select(k => $"{k.DeclaringType!.Name}.{k.Name}"));
    }

    /// <summary>誤りを起こす書き方を、上の検査が見つけられること。ILGPU を更新してこれが失敗したら、誤りが直ったので、書き方の決まりと検査をやめてよい。</summary>
    [Fact]
    public void Check_finds_the_known_defect()
    {
        using var compiler = new Compiler();
        Assert.NotEmpty(StaleReads(compiler.Source(((Delegate)Defective).Method)));
    }

    [Fact]
    public void Kernels_compile_in_any_order()
    {
        // シーンを開く順で、変換の順が変わる。1つの組で変換した型が、後のカーネルに影響しないこと。
        using var compiler = new Compiler();
        foreach (var kernel in All().Reverse())
            Assert.NotEmpty(compiler.Source(kernel));
    }

    private static MethodInfo[] All() => [.. Directory.GetFiles(AppContext.BaseDirectory, "UniPhys.*.dll")
        .Where(f => !Path.GetFileName(f).Contains(".Tests"))
        .SelectMany(f => Assembly.LoadFrom(f).GetTypes()).SelectMany(Kernels)];

    /// <summary>箱の階層をたどるループと同じ形。continue の道すじで best が変わらない。</summary>
    private static void Defective(Index1D index, ArrayView<int> skip, ArrayView<float> values, ArrayView<float> result)
    {
        var best = float.PositiveInfinity;
        var i = 0;
        while (i < skip.IntLength)
        {
            if (values[i] > best)
            {
                i = skip[i];
                continue;
            }
            for (var k = 0; k < 4; k++)
                if (values[i + k] < best)
                    best = values[i + k];
            i++;
        }
        result[index] = best;
    }

    private static IEnumerable<MethodInfo> Kernels(Type type)
    {
        var methods = Find(type);
        if (methods.Length == 0 || !type.ContainsGenericParameters)
            return methods;
        return Find(type.MakeGenericType([.. type.GetGenericArguments().Select(a => a.Name switch { "T" => typeof(float), "TMemory" => typeof(KernelMemory), _ => typeof(Fp32) })]));

        static MethodInfo[] Find(Type t) => [.. t.GetMethods(BindingFlags.Static | BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.DeclaredOnly)
            .Where(m => m.ReturnType == typeof(void) && m.GetParameters() is [{ ParameterType: var first }, ..] && (first == typeof(Index1D) || first == typeof(Index2D) || first == typeof(Index3D)))];
    }

    /// <summary>一時変数のうち、同じブロックの中で値を入れずに読んでいるもの。</summary>
    private static List<string> StaleReads(string source)
    {
        var found = new List<string>();
        foreach (var function in Regex.Split(source, @"(?m)^\}"))
        {
            var blocks = Regex.Split(function, @"(?m)^\s*(?=L_\w+: ;)");
            // 番号は、ループで持ち越す変数、計算の結果の順に付く。単純な写しの先のうち、計算の結果より後の番号のものが一時変数。
            var computed = Regex.Match(string.Concat(blocks.Skip(1)), @"(?m)^\s*var(\d+) = +(?!var\d+;|-?[\d.]+\w*;|INFINITY)");
            if (!computed.Success)
                continue;
            var least = int.Parse(computed.Groups[1].Value);
            var copies = Regex.Matches(function, @"(?m)^\s*(var(\d+)) = var\d+;")
                .Where(m => int.Parse(m.Groups[2].Value) >= least).Select(m => m.Groups[1].Value).ToHashSet();
            foreach (var block in blocks)
            {
                var written = new HashSet<string>();
                foreach (var line in block.Split('\n').Where(l => !Regex.IsMatch(l, @"^\s*\w[\w ]* \**var\d+;")))
                {
                    var target = Regex.Match(line, @"^\s*(var\d+) = ");
                    found.AddRange(Regex.Matches(line[(target.Index + target.Length)..], @"var\d+\b").Select(m => m.Value).Where(v => copies.Contains(v) && !written.Contains(v)));
                    if (target.Success)
                        written.Add(target.Groups[1].Value);
                }
            }
        }
        return found;
    }

    /// <summary>OpenCL のデバイスを使わずに、カーネルを OpenCL C へ変換する。</summary>
    private sealed class Compiler : IDisposable
    {
        private readonly Context context = Context.Create(b => b.EnableAlgorithms().Optimize(OptimizationLevel.O2)).FlattenStructures();
        private readonly CLBackend backend;

        public Compiler() => backend = new(context, new(true, true, true, true, true), CLDeviceVendor.Intel, new(2, 0));

        public string Source(MethodInfo kernel) => ((CLCompiledKernel)backend.Compile(EntryPointDescription.FromImplicitlyGroupedKernel(kernel), default)).Source;

        public void Dispose()
        {
            backend.Dispose();
            context.Dispose();
        }
    }
}
