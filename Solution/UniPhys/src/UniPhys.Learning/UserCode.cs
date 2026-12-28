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
public sealed record UnitNames(IReadOnlyList<string> Bodies, IReadOnlyList<string> Joints, IReadOnlyList<string> Cameras)
{
    /// <summary>名前と同じ順の、シーンの中の ID。画面で、名前と物を行き来するのに使う。</summary>
    public IReadOnlyList<Guid> BodyIds { get; init; } = [];
    public IReadOnlyList<Guid> JointIds { get; init; } = [];
    public IReadOnlyList<Guid> CameraIds { get; init; } = [];
    /// <summary>コードを動かしている体の中の物。名前が同じ物がほかにあっても、こちらを指す。null ならシーン全体を同じに扱う。</summary>
    public IReadOnlySet<Guid>? Own { get; init; }

    /// <summary>name が指すものの番号。list は Bodies、Joints、Cameras のどれか。</summary>
    public IReadOnlyList<int> Find(IReadOnlyList<string> list, string name)
    {
        if (Own is { } own)
        {
            var ids = ReferenceEquals(list, Bodies) ? BodyIds : ReferenceEquals(list, Joints) ? JointIds : CameraIds;
            if (CodeNames.Find([.. list.Select((n, i) => own.Contains(ids[i]) ? n : "")], name) is { Count: > 0 } mine)
                return mine;
        }
        return CodeNames.Find(list, name);
    }
}

/// <summary>画面で書いたコードを、カーネルを持つアセンブリにする。</summary>
/// <remarks>書いたコードは、この PC でそのまま実行される。信用できないシーンのコードは動かさないこと。</remarks>
public static partial class UserCode
{
    /// <summary>新しく作る学習設定の、初めのコード。何を学ばせるかは、ユーザが書く。</summary>
    public const string Template = """
        // 上の関数から順に、学習の流れに沿って呼ばれます。
        //   最初に1回だけ: Actions、Commands ／ 試行を始めるたび: Reset
        //   行動を決めるたび: See → Observe →（方策が行動を決め、物理計算で状態が変わる）→ Reward → Done
        // 物体、関節、カメラは、ユニット内の英名で指定します。右の画面で物体を選ぶと、左の欄から名前を挿入できます。

        // ① 行動の定義: 方策がどの関節を動かすかを決める
        static void Actions(ActionSpace actions)
        {
            // actions.Angle("関節の名前", range: 0.5f, maxTorque: 50);   // 角度で動かす
            // actions.Torque("関節の名前", maxTorque: 20);               // トルクで動かす
            // actions.Push("体の名前", maxForce: 5);                     // 物を押す力（関節の無い物も動かせる。初めの向きは物の前 X）
            // actions.Spin("体の名前", maxTorque: 1);                    // 物を回す力（初めの軸は上 Z）
        }

        // ② 指示: 動かす時に人が与える目標を決める。学習中は、範囲の中からでたらめに選ばれます（無ければ消してかまいません）
        static void Commands(CommandSpace commands)
        {
            // commands.Value("speed", min: 0, max: 1.5f);            // 数。unit.Command("speed")
            // commands.Direction("heading", range: 3.14159f);        // 水平の向き。unit.Direction("heading")
            // commands.Point("goal", x: 3, y: 3);                    // 目標の場所。unit.Point("goal")
            // commands.ChangeEvery(3);                               // 学習中は 3 秒ごとに選び直す
        }

        // ③ 初期状態: 試行を始めるたびのばらつきを決める
        static void Reset(TrialStart start)
        {
            // start.Randomize("体の名前", jointAngle: 0.1f);
        }

        // ④ 画像処理: カメラの画像を数値に変える。ここで Add した値は unit.Camera("カメラの名前", 番号) で読み出せます
        static void See(Pixels image, ref Features features)
        {
            // var target = image.Find(1.0f, 0.5f, 0.0f);   // オレンジ色の塊
            // features.Add(target.X); features.Add(target.Y); features.Add(target.Size);
        }

        // ⑤ 観測: 方策（行動を決めるAI）に見せる値を決める
        static void Observe(Unit unit, ref Observation observation)
        {
            // observation.Add(unit.Joint("関節の名前").Angle);
            observation.AddLastActions(unit);
        }

        // ⑥ 報酬: 値が大きいほど良い結果とみなす
        static float Reward(Unit unit)
        {
            return 0;
        }

        // ⑦ 打ち切り: true を返すと、その試行を終了します
        static bool Done(Unit unit)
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

    private const string tailFormat = """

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

            void IUserKernels.Setup(Setup setup)
            {
        /*prepare*/
            }
            public void Image(int count, ImageViews v) => image(count, v);
            public void Observe(int worlds, Unit unit, ArrayView<float> to, ArrayView<int> counts) => observe(worlds, unit, to, counts);
            public void Judge(int worlds, Unit unit, JudgeViews v) => judge(worlds, unit, v);

            private static void ImageKernel(Index1D i, ImageViews v)
            {
                var p = new Pixels { Color = v.Color, Depths = v.Depths, Start = i * v.Width * v.Height, Width = v.Width, Height = v.Height, Camera = i % v.Cameras };
                var f = new Features { To = v.To, Start = i * Features.Most };
        /*see*/
                v.Counts[i] = f.Count;
            }

            private static void ObserveKernel(Index1D i, Unit unit, ArrayView<float> to, ArrayView<int> counts)
            {
                unit.World = i;
                var o = new Observation { To = to, Start = i * Observation.Most };
        /*observe*/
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
                var done = broken || /*done*/;
                if (!(reward - reward == 0))
                    reward = 0;
                v.Rewards[i] = reward;
                v.Ends[i] = done ? (int)WorldEnd.Ended : age >= v.LastSteps ? (int)WorldEnd.TimedOut : (int)WorldEnd.None;
            }
        }
        """;

    /// <summary>書いたコードの中の、流れの段階に当たる関数。</summary>
    internal static List<(Stage Stage, MethodDeclarationSyntax Method)> Declared(SyntaxNode root) =>
        [.. from m in root.DescendantNodes().OfType<MethodDeclarationSyntax>() from s in Stage.All where s.Is(m) select (s, m)];

    /// <summary>書いた関数を呼ぶ側。書かれた段階だけを呼ぶ。</summary>
    internal static string Tail(string code)
    {
        // 関数だけを並べたコードなので、クラスの中身として読む。
        var names = Declared(CSharpSyntaxTree.ParseText("class C\n{\n" + code + "\n}").GetRoot()).Select(d => d.Method.Identifier.Text).ToHashSet();
        var prepare = string.Concat(new[] { ("Setup", "Setup(setup);"), ("Actions", "Actions(new ActionSpace(setup));"), ("Reset", "Reset(new TrialStart(setup));"),
            ("Commands", "Commands(new CommandSpace(setup));") }
            .Where(c => names.Contains(c.Item1)).Select(c => c.Item2));
        return tailFormat.Replace("/*prepare*/", prepare)
            .Replace("/*see*/", names.Contains("See") ? "See(p, ref f);" : names.Contains("Image") ? "Image(p, ref f);" : "")
            // Observe と Reward は、無ければ実行できない。コンパイルの理由として出す。
            .Replace("/*observe*/", names.Contains("Observe") ? "Observe(unit, ref o);" : "")
            .Replace("/*done*/", names.Contains("Done") ? "Done(unit)" : "false")
            .Replace("Reward(unit)", names.Contains("Reward") ? "Reward(unit)" : "0f");
    }

    /// <exception cref="UserCodeException">コンパイルできない。</exception>
    /// <param name="acting">学習せずに動かすだけ。Reward と Done は使わないので中身を消し、その中の名前は無くてもよい。</param>
    public static IUserKernels Compile(string code, UnitNames names, bool acting = false)
    {
        var tree = CSharpSyntaxTree.ParseText(head + code + Tail(code));
        var rewriter = new Names(names, Commanded(tree.GetRoot()));
        var parsed = tree.GetRoot();
        if (acting)
            parsed = parsed.ReplaceNodes(parsed.DescendantNodes().OfType<MethodDeclarationSyntax>().Where(m => m.Identifier.Text is "Reward" or "Done"),
                (_, m) => m.WithBody(null).WithExpressionBody(SyntaxFactory.ArrowExpressionClause(SyntaxFactory.ParseExpression(" default")))
                    .WithSemicolonToken(SyntaxFactory.Token(SyntaxKind.SemicolonToken)).WithTrailingTrivia(SyntaxFactory.ElasticLineFeed));
        var root = rewriter.Visit(parsed)!;
        if (!acting && !Declared(tree.GetRoot()).Any(d => d.Stage.Name == "Reward"))
            rewriter.Errors.Add("Reward の関数がありません。static float Reward(Unit unit) を書いてください");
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

    private static bool Declares(MethodDeclarationSyntax? method) => method?.ParameterList.Parameters.FirstOrDefault()?.Type?.ToString() == "CommandSpace";

    /// <summary>コードに書いた指示の名前と種類。</summary>
    private static Dictionary<string, string> Commanded(SyntaxNode root)
    {
        var found = new Dictionary<string, string>();
        foreach (var call in root.DescendantNodes().OfType<MethodDeclarationSyntax>().Where(Declares).SelectMany(m => m.DescendantNodes().OfType<InvocationExpressionSyntax>()))
            if (call.Expression is MemberAccessExpressionSyntax { Name.Identifier.Text: "Value" or "Direction" or "Point" } member
                && call.ArgumentList.Arguments is [{ Expression: LiteralExpressionSyntax { Token.Value: string name } }, ..])
                found[name] = member.Name.Identifier.Text;
        return found;
    }

    /// <summary>まとまりの名前を、いつも同じ正の番号にする（FNV-1a）。float で正確に表せる大きさにする。</summary>
    internal static int GroupKey(string name) => name.Length == 0 ? 0 : (int)(name.Aggregate(2166136261u, (h, c) => (h ^ c) * 16777619u) % 16000000u) + 1;

    private static string Describe(Diagnostic d)
    {
        var at = d.Location.GetMappedLineSpan();
        return at.Path == "code" ? $"{at.StartLinePosition.Line + 1}行: {d.GetMessage()}" : d.GetMessage();
    }

    /// <summary>u.Body("名前") などの名前を、番号に置き換える。カーネルの中では文字列を使えないため。行は変えない。</summary>
    private sealed class Names(UnitNames names, Dictionary<string, string> commands) : CSharpSyntaxRewriter
    {
        public List<string> Errors { get; } = [];

        public override SyntaxNode? VisitInvocationExpression(InvocationExpressionSyntax node)
        {
            var visited = (InvocationExpressionSyntax)base.VisitInvocationExpression(node)!;
            if (node.Expression is MemberAccessExpressionSyntax { Name.Identifier.Text: "Group" }
                && visited.ArgumentList.Arguments is [{ Expression: LiteralExpressionSyntax { Token.Value: string group } text }])
                return visited.ReplaceNode(text, SyntaxFactory.LiteralExpression(SyntaxKind.NumericLiteralExpression, SyntaxFactory.Literal(GroupKey(group))).WithTriviaFrom(text));
            if (node.Expression is MemberAccessExpressionSyntax { Name.Identifier.Text: var read and ("Command" or "Direction" or "Point") }
                && visited.ArgumentList.Arguments is [{ Expression: LiteralExpressionSyntax { Token.Value: string command } written }]
                && !Declares(node.FirstAncestorOrSelf<MethodDeclarationSyntax>()))
            {
                var kind_ = read == "Command" ? "Value" : read;
                if (!commands.TryGetValue(command, out var declared) || declared != kind_)
                    Errors.Add($"{node.GetLocation().GetMappedLineSpan().StartLinePosition.Line + 1}行: unit.{read} で読む「{command}」は、Commands の関数で commands.{kind_}(\"{command}\", …) と決めてください");
                return visited.ReplaceNode(written, SyntaxFactory.LiteralExpression(SyntaxKind.NumericLiteralExpression, SyntaxFactory.Literal(GroupKey(command))).WithTriviaFrom(written));
            }
            if (node.Expression is not MemberAccessExpressionSyntax member || member.Name.Identifier.Text is not ("Body" or "Joint" or "Camera")
                || visited.ArgumentList.Arguments is not [{ Expression: LiteralExpressionSyntax { Token.Value: string name } literal }, ..])
                return visited;
            var (list, kind) = member.Name.Identifier.Text switch { "Body" => (names.Bodies, "物"), "Joint" => (names.Joints, "関節"), _ => (names.Cameras, "カメラ") };
            var found = names.Find(list, name);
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
