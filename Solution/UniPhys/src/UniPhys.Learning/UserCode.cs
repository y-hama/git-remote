using UniPhys.Core;
using System.Reflection;
using System.Runtime.Loader;
using Microsoft.CodeAnalysis;
using Microsoft.CodeAnalysis.CSharp;
using Microsoft.CodeAnalysis.CSharp.Syntax;

namespace UniPhys.Learning;

/// <summary>コンパイルや準備の失敗。理由は、書いた行の番号を付けて、そのまま画面に出せる。</summary>
public sealed class UserCodeException(string message) : Exception(message);

/// <summary>ユニットの中の、名前で指せる物。番号は、状態の並びの順。</summary>
public sealed record UnitNames(IReadOnlyList<string> Bodies, IReadOnlyList<string> Joints, IReadOnlyList<string> Cameras);

/// <summary>画面で書いたコードを、カーネルを持つアセンブリにする。</summary>
/// <remarks>書いたコードは、この PC でそのまま実行される。信用できないシーンのコードは動かさないこと。</remarks>
public static partial class UserCode
{
    /// <summary>新しく作る学習設定の、初めのコード。何を学ばせるかは、ユーザが書く。</summary>
    public const string Template = """
        // 物、関節、カメラは、ユニットの中の名前で指します。例: u.Body("Torso")、u.Joint("RightElbow")、u.Camera("LeftEyeCamera", 0)（英名はプロパティで確かめられます）

        // 動かす関節と、やり直しのばらつき
        static void Setup(Setup s)
        {
            // s.Angle("関節の名前", reach: 1.0f, most: 50);   // 角度で動かす
            // s.Torque("関節の名前", most: 20);               // トルクで動かす
            // s.Vary("体の名前", joint: 0.1f);                // 始まりをばらつかせる
        }

        // カメラの画像の処理。画像ごとに呼ばれ、ここで Add した値を u.Camera("名前", 番号) で読めます
        static void Image(Pixels p, ref Features f)
        {
            // var blob = p.Find(1.0f, 0.5f, 0.0f);   // オレンジ色の塊
            // f.Add(blob.X); f.Add(blob.Y); f.Add(blob.Size);
        }

        // 方策（行動を決める側）に見せる値
        static void Observe(Unit u, ref Observation o)
        {
            // o.Add(u.Joint("関節の名前").Angle);
        }

        // 報酬。判断のたびに呼ばれ、大きいほどよい
        static float Reward(Unit u)
        {
            return 0;
        }

        // true を返すと、その回の試しを打ち切ります
        static bool Done(Unit u)
        {
            return false;
        }
        """;

    internal const string head = """
        using System;
        using ILGPU;
        using ILGPU.Algorithms;
        using ILGPU.Runtime;
        using UniPhys.Physics;
        using UniPhys.Learning;

        public sealed class UserTask : IUserKernels
        {
        #line 1 "code"

        """;

    internal const string tail = """

        #line default
            private Action<Index1D, ImageViews> image;
            private Action<Index1D, Unit, ArrayView<float>, ArrayView<int>> observe;
            private Action<Index1D, Unit, JudgeViews> judge;

            public void Load(Launcher launcher)
            {
                image = launcher.Load<ImageViews>(ImageKernel);
                observe = launcher.Load<Unit, ArrayView<float>, ArrayView<int>>(ObserveKernel);
                judge = launcher.Load<Unit, JudgeViews>(JudgeKernel);
            }

            void IUserKernels.Setup(Setup setup) => Setup(setup);
            public void Image(int count, ImageViews v) => image(count, v);
            public void Observe(int worlds, Unit unit, ArrayView<float> to, ArrayView<int> counts) => observe(worlds, unit, to, counts);
            public void Judge(int worlds, Unit unit, JudgeViews v) => judge(worlds, unit, v);

            private static void ImageKernel(Index1D i, ImageViews v)
            {
                var p = new Pixels { Color = v.Color, Depths = v.Depths, Start = i * v.Width * v.Height, Width = v.Width, Height = v.Height, Camera = i % v.Cameras };
                var f = new Features { To = v.To, Start = i * Features.Most };
                Image(p, ref f);
                v.Counts[i] = f.Count;
            }

            private static void ObserveKernel(Index1D i, Unit unit, ArrayView<float> to, ArrayView<int> counts)
            {
                unit.World = i;
                var o = new Observation { To = to, Start = i * Observation.Most };
                Observe(unit, ref o);
                counts[i] = o.Count;
            }

            private static void JudgeKernel(Index1D i, Unit unit, JudgeViews v)
            {
                unit.World = i;
                // 計算が止まった世界や、数でない値は、報酬を渡さずに終える。
                var broken = unit.States[i * unit.Layout.State + unit.Layout.State - 1] != 0;
                // Time は、この判断の終わりの時刻とする。
                var age = unit.Ages[i * 2] + 1;
                unit.Ages[i * 2] = age;
                var reward = broken ? 0 : Reward(unit);
                var done = broken || Done(unit);
                if (!(reward - reward == 0))
                    reward = 0;
                v.Rewards[i] = reward;
                v.Ends[i] = done ? (int)WorldEnd.Ended : age >= v.LastSteps ? (int)WorldEnd.TimedOut : (int)WorldEnd.None;
            }
        }
        """;

    /// <exception cref="UserCodeException">コンパイルできない。</exception>
    /// <param name="acting">学習せずに動かすだけ。Reward と Done は使わないので中身を消し、その中の名前は無くてもよい。</param>
    public static IUserKernels Compile(string code, UnitNames names, bool acting = false)
    {
        var tree = CSharpSyntaxTree.ParseText(head + code + tail);
        var rewriter = new Names(names);
        var parsed = tree.GetRoot();
        if (acting)
            parsed = parsed.ReplaceNodes(parsed.DescendantNodes().OfType<MethodDeclarationSyntax>().Where(m => m.Identifier.Text is "Reward" or "Done"),
                (_, m) => m.WithBody(null).WithExpressionBody(SyntaxFactory.ArrowExpressionClause(SyntaxFactory.ParseExpression(" default")))
                    .WithSemicolonToken(SyntaxFactory.Token(SyntaxKind.SemicolonToken)).WithTrailingTrivia(SyntaxFactory.ElasticLineFeed));
        var root = rewriter.Visit(parsed)!;
        if (rewriter.Errors.Count > 0)
            throw new UserCodeException(string.Join('\n', rewriter.Errors));
        var references = ((string)AppContext.GetData("TRUSTED_PLATFORM_ASSEMBLIES")!).Split(Path.PathSeparator).Select(f => MetadataReference.CreateFromFile(f));
        var compilation = CSharpCompilation.Create($"UserTask{Guid.NewGuid():N}", [CSharpSyntaxTree.Create((CSharpSyntaxNode)root, path: "")], references,
            new(OutputKind.DynamicallyLinkedLibrary, optimizationLevel: OptimizationLevel.Release));
        using var stream = new MemoryStream();
        var result = compilation.Emit(stream);
        if (!result.Success)
            throw new UserCodeException(string.Join('\n', result.Diagnostics.Where(d => d.Severity == DiagnosticSeverity.Error).Take(10).Select(Describe)));
        stream.Position = 0;
        var assembly = AssemblyLoadContext.Default.LoadFromStream(stream);
        return (IUserKernels)Activator.CreateInstance(assembly.GetType("UserTask")!)!;
    }

    private static string Describe(Diagnostic d)
    {
        var at = d.Location.GetMappedLineSpan();
        return at.Path == "code" ? $"{at.StartLinePosition.Line + 1}行: {d.GetMessage()}" : d.GetMessage();
    }

    /// <summary>u.Body("名前") などの名前を、番号に置き換える。カーネルの中では文字列を使えないため。行は変えない。</summary>
    private sealed class Names(UnitNames names) : CSharpSyntaxRewriter
    {
        public List<string> Errors { get; } = [];

        public override SyntaxNode? VisitInvocationExpression(InvocationExpressionSyntax node)
        {
            var visited = (InvocationExpressionSyntax)base.VisitInvocationExpression(node)!;
            if (node.Expression is not MemberAccessExpressionSyntax member || member.Name.Identifier.Text is not ("Body" or "Joint" or "Camera")
                || visited.ArgumentList.Arguments is not [{ Expression: LiteralExpressionSyntax { Token.Value: string name } literal }, ..])
                return visited;
            var (list, kind) = member.Name.Identifier.Text switch { "Body" => (names.Bodies, "物"), "Joint" => (names.Joints, "関節"), _ => (names.Cameras, "カメラ") };
            var found = CodeNames.Find(list, name);
            if (found.Count != 1)
            {
                var line = node.GetLocation().GetMappedLineSpan().StartLinePosition.Line + 1;
                Errors.Add(found.Count == 0 ? $"{line}行: ユニットに「{name}」という{kind}がありません。あるのは: {string.Join("、", list)}" : $"{line}行: 「{name}」という{kind}が2つ以上あります。「Robot2.LeftElbow」のように、Structure の英名を先に付けて指してください");
                return visited;
            }
            var number = SyntaxFactory.LiteralExpression(SyntaxKind.NumericLiteralExpression, SyntaxFactory.Literal(found[0])).WithTriviaFrom(literal);
            return visited.ReplaceNode(visited.ArgumentList.Arguments[0].Expression, number);
        }
    }
}
