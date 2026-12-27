using UniPhys.Core;
using System.Text.Json;
using System.Xml.Linq;
using Microsoft.CodeAnalysis;
using Microsoft.CodeAnalysis.CSharp;
using Microsoft.CodeAnalysis.CSharp.Syntax;
using Microsoft.CodeAnalysis.Formatting;
using Microsoft.CodeAnalysis.Text;

namespace UniPhys.Learning;

/// <summary>
/// コードのエディタの支援。入力候補、引数と説明、間違い、色分け、定義の場所、名前の変更、整形を、Roslyn で求める。
/// 位置は、書いたコードの先頭からの文字数（UTF-16）。
/// </summary>
public static class CodeAssist
{
    private static readonly Lazy<MetadataReference[]> references = new(() =>
        [.. ((string)AppContext.GetData("TRUSTED_PLATFORM_ASSEMBLIES")!).Split(Path.PathSeparator).Select(Reference)]);

    private static MetadataReference Reference(string file)
    {
        var documentation = Path.ChangeExtension(file, ".xml");
        return MetadataReference.CreateFromFile(file, documentation: Path.GetFileName(file).StartsWith("UniPhys.", StringComparison.Ordinal) && File.Exists(documentation)
            ? XmlDocumentationProvider.CreateFromFile(documentation) : null);
    }

    private sealed record Source(string Code, UnitNames Names, SyntaxTree Tree, SemanticModel Model, CSharpCompilation Compilation)
    {
        public const string Name = "UserTask";
        public int Start => UserCode.head.Length;
        public SyntaxNode Root => Tree.GetRoot();
        public TextSpan Own => new(Start, Code.Length);
        public object Range(TextSpan span) => new { start = span.Start - Start, end = span.End - Start };
    }

    private static Source Read(string code, UnitNames names)
    {
        var tree = CSharpSyntaxTree.ParseText(UserCode.head + code + UserCode.Tail(code));
        var compilation = CSharpCompilation.Create(Source.Name, [tree], references.Value, new(OutputKind.DynamicallyLinkedLibrary));
        return new(code, names, tree, compilation.GetSemanticModel(tree), compilation);
    }

    /// <param name="kind">complete、signature、hover、check、tokens、definition、rename、format、flow、at。</param>
    /// <param name="text">rename では、新しい名前。</param>
    /// <returns>JSON。分からない時は null。</returns>
    public static string Answer(string kind, string code, int offset, string text, UnitNames names)
    {
        var source = Read(code, names);
        var at = source.Start + Math.Clamp(offset, 0, code.Length);
        object? answer = kind switch
        {
            "complete" => Complete(source, at),
            "signature" => Signature(source, at),
            "hover" => Hover(source, at),
            "check" => Check(source),
            "tokens" => Tokens(source),
            "definition" => Symbol(source, at) is { } s && s.Locations.FirstOrDefault(l => l.SourceTree == source.Tree && source.Own.Contains(l.SourceSpan)) is { } place ? source.Range(place.SourceSpan) : null,
            "rename" => Rename(source, at, text),
            "format" => Format(source),
            "flow" => Flow(source),
            "at" => At(source, at),
            _ => null,
        };
        return JsonSerializer.Serialize(answer);
    }

    // ---- 名前 ----

    /// <summary>文字列が、物、関節、カメラの名前を書く所なら、その一覧と呼び方。</summary>
    private static (IReadOnlyList<string> List, string Kind)? Named(LiteralExpressionSyntax literal, UnitNames names) =>
        literal.Parent is ArgumentSyntax { Parent: ArgumentListSyntax { Parent: InvocationExpressionSyntax { Expression: MemberAccessExpressionSyntax member } } list } argument
            && (list.Arguments.IndexOf(argument) == 0 || member.Name.Identifier.Text is "Shift" or "Scatter")
            ? member.Name.Identifier.Text switch
            {
                "Body" or "Vary" or "Randomize" or "Shift" or "Scatter" => (names.Bodies, "物"),
                "Joint" or "Angle" or "Torque" => (names.Joints, "関節"),
                "Camera" => (names.Cameras, "カメラ"),
                _ => null,
            }
            : null;

    // ---- 入力候補 ----

    private static object? Complete(Source source, int at)
    {
        var token = source.Root.FindToken(Math.Max(0, at - 1));
        // 説明の中では、候補を出さない。
        var trivia = source.Root.FindTrivia(Math.Max(0, at - 1));
        if (trivia.IsKind(SyntaxKind.SingleLineCommentTrivia) || trivia.IsKind(SyntaxKind.MultiLineCommentTrivia) && at < trivia.Span.End)
            return null;
        if (token.IsKind(SyntaxKind.StringLiteralToken) && token.Parent is LiteralExpressionSyntax literal && at > token.SpanStart)
        {
            if (Named(literal, source.Names) is not { } named)
                return null;
            var inner = TextSpan.FromBounds(token.SpanStart + 1, token.Text.Length > 1 && token.Text.EndsWith('"') ? token.Span.End - 1 : Math.Max(at, token.SpanStart + 1));
            return new { replace = source.Range(inner), items = named.List.Distinct().Select(n => new { label = n, kind = "name", detail = named.Kind, documentation = "" }) };
        }

        var start = at;
        while (start > source.Start && SyntaxFacts.IsIdentifierPartCharacter(source.Code[start - 1 - source.Start]))
            start--;
        var before = source.Root.FindToken(Math.Max(0, start - 1));
        while (before.Span.End > start && before.SpanStart > 0)
            before = before.GetPreviousToken();
        IEnumerable<ISymbol> symbols;
        var member = before.IsKind(SyntaxKind.DotToken);
        if (member)
        {
            var left = before.Parent switch
            {
                MemberAccessExpressionSyntax m => (SyntaxNode)m.Expression,
                QualifiedNameSyntax q => q.Left,
                _ => null,
            };
            if (left is null)
                return null;
            var info = source.Model.GetSymbolInfo(left).Symbol;
            var type = info as INamespaceOrTypeSymbol ?? source.Model.GetTypeInfo(left).Type;
            if (type is null)
                return null;
            var isType = info is INamespaceOrTypeSymbol;
            symbols = source.Model.LookupSymbols(start, type).Where(s => type is INamespaceSymbol || s.IsStatic == isType || s is ITypeSymbol);
        }
        else
            symbols = source.Model.LookupSymbols(start).Where(s => s.ContainingType?.SpecialType != SpecialType.System_Object);

        var items = symbols.Where(s => s.CanBeReferencedByName && !s.IsImplicitlyDeclared && s.ContainingType?.SpecialType != SpecialType.System_Object
                && s.Name is not ("Equals" or "GetHashCode" or "ToString")
                // 中の仕組みで使うものは出さない。
                && !s.GetAttributes().Any(a => a.AttributeClass?.Name == "EditorBrowsableAttribute")
                // コードを包んでいる側の名前は出さない。
                && !(s.ContainingType?.Name == Source.Name && s.Locations.All(l => !source.Own.Contains(l.SourceSpan))) && s.Name != Source.Name)
            .GroupBy(s => s.Name)
            .Select(g => (object)new { label = g.Key, kind = Kind(g.First()), detail = Show(g.First()) + (g.Count() > 1 ? $" （ほか {g.Count() - 1}）" : ""), documentation = Documentation(g.First()) });
        if (!member)
            items = items.Concat(SyntaxFacts.GetKeywordKinds().Where(k => SyntaxFacts.IsReservedKeyword(k)).Select(k => new { label = SyntaxFacts.GetText(k), kind = "keyword", detail = "", documentation = "" }));
        return new { replace = source.Range(TextSpan.FromBounds(start, at)), items };
    }

    private static string Kind(ISymbol s) => s switch
    {
        IMethodSymbol => "method",
        IFieldSymbol => "field",
        IPropertySymbol => "property",
        ILocalSymbol or IParameterSymbol => "variable",
        INamespaceSymbol => "namespace",
        ITypeSymbol { TypeKind: TypeKind.Struct } => "struct",
        ITypeSymbol { TypeKind: TypeKind.Enum } => "enum",
        _ => "class",
    };

    private static string Show(ISymbol s) => s.ToDisplayString(SymbolDisplayFormat.MinimallyQualifiedFormat);

    private static string Documentation(ISymbol s)
    {
        var xml = s.GetDocumentationCommentXml();
        if (string.IsNullOrWhiteSpace(xml))
            return "";
        try
        {
            var summary = XElement.Parse(xml.TrimStart().StartsWith("<member", StringComparison.Ordinal) ? xml : $"<member>{xml}</member>").Element("summary");
            return summary is null ? "" : string.Join(' ', string.Concat(summary.Nodes().Select(n => n is XElement e && e.Attribute("cref") is { } c ? c.Value.Split('.')[^1] : n is XElement x ? x.Value : ((XText)n).Value))
                .Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries));
        }
        catch (System.Xml.XmlException)
        {
            return "";
        }
    }

    // ---- 引数と説明 ----

    private static object? Signature(Source source, int at)
    {
        var list = source.Root.FindToken(Math.Max(0, at - 1)).Parent?.AncestorsAndSelf().OfType<ArgumentListSyntax>()
            .FirstOrDefault(a => a.OpenParenToken.Span.End <= at && (a.CloseParenToken.IsMissing || at <= a.CloseParenToken.SpanStart));
        if (list?.Parent is not InvocationExpressionSyntax call)
            return null;
        var methods = source.Model.GetMemberGroup(call.Expression).OfType<IMethodSymbol>().ToList();
        // 名前で指す形があれば、番号で指す形（内部で使う）は出さない。
        if (methods.Any(m => m.Parameters is [{ Type.SpecialType: SpecialType.System_String }, ..]))
            methods = [.. methods.Where(m => m.Parameters is not [{ Type.SpecialType: SpecialType.System_Int32 }, ..] || m.Name is not ("Body" or "Joint" or "Camera"))];
        if (methods.Count == 0)
            return null;
        var argument = list.Arguments.GetSeparators().Count(s => s.SpanStart < at);
        var active = Math.Max(0, methods.FindIndex(m => m.Parameters.Length > argument));
        return new
        {
            activeSignature = active,
            activeParameter = argument,
            signatures = methods.Select(m => new
            {
                label = Show(m),
                documentation = Documentation(m),
                parameters = m.Parameters.Select(p => p.ToDisplayString(SymbolDisplayFormat.MinimallyQualifiedFormat)),
            }),
        };
    }

    private static ISymbol? Symbol(Source source, int at)
    {
        var token = source.Root.FindToken(at);
        if (!token.IsKind(SyntaxKind.IdentifierToken) && at > 0)
            token = source.Root.FindToken(at - 1);
        if (!token.IsKind(SyntaxKind.IdentifierToken) || token.Parent is not { } node)
            return null;
        return source.Model.GetDeclaredSymbol(node) ?? source.Model.GetSymbolInfo(node).Symbol ?? source.Model.GetSymbolInfo(node).CandidateSymbols.FirstOrDefault();
    }

    private static object? Hover(Source source, int at) => Symbol(source, at) is { } s
        ? new { range = source.Range(source.Root.FindToken(at).Span), code = Show(s), documentation = Documentation(s) } : null;

    // ---- 間違い ----

    private static object Check(Source source)
    {
        var found = new List<object>();
        void Add(TextSpan span, string message, bool error)
        {
            var start = Math.Clamp(span.Start - source.Start, 0, source.Code.Length);
            var end = Math.Clamp(span.End - source.Start, start, source.Code.Length);
            found.Add(new { start, end = end > start ? end : Math.Min(source.Code.Length, start + 1), message, error });
        }
        // 書いた所の間違いと、文の形の間違い（閉じ忘れは、書いたコードの後ろで見つかる）。
        var syntax = source.Tree.GetDiagnostics().Where(d => d.Location.SourceSpan.Start >= source.Start).Take(5);
        var meaning = source.Compilation.GetDiagnostics().Where(d => d.Location.SourceTree == source.Tree && source.Own.Contains(d.Location.SourceSpan.Start));
        foreach (var d in syntax.Concat(meaning).Where(d => d.Severity >= DiagnosticSeverity.Warning).Distinct().Take(50))
            Add(d.Location.SourceSpan, d.GetMessage(), d.Severity == DiagnosticSeverity.Error);
        var declared = source.Root.DescendantNodes().OfType<MethodDeclarationSyntax>().Where(m => source.Own.Contains(m.SpanStart)).Select(m => m.Identifier.Text).ToHashSet();
        foreach (var stage in Stage.All.Where(s => s.Required && !declared.Contains(s.Name) && !(s.Old.Length > 0 && declared.Contains(s.Old))))
            Add(new(source.Start + source.Code.Length, 0), $"{stage.Name} の関数がありません。実行するには必要です", false);
        foreach (var node in source.Root.DescendantNodes(source.Own).Where(n => source.Own.Contains(n.Span)))
        {
            if (node is LiteralExpressionSyntax { Token.Value: string name } literal && Named(literal, source.Names) is { } named)
            {
                var count = CodeNames.Find(named.List, name).Count;
                if (count != 1)
                    Add(literal.Span, count == 0 ? $"ユニットに「{name}」という{named.Kind}がありません。あるのは: {string.Join("、", named.List)}" : $"「{name}」という{named.Kind}が2つ以上あります。Structure の英名を先に付けて指してください", true);
            }
            else if (node is ArrayCreationExpressionSyntax or ImplicitArrayCreationExpressionSyntax || node is BaseObjectCreationExpressionSyntax && source.Model.GetTypeInfo(node).Type is { IsReferenceType: true })
                Add(node.Span, "配列やクラスは、GPU で動くコードでは作れません", true);
        }
        return found;
    }

    // ---- 学習の流れ ----

    /// <summary>段階ごとの、書いた関数の場所。まだ無ければ start は -1。</summary>
    private static object Flow(Source source)
    {
        var declared = UserCode.Declared(source.Root).Where(d => source.Own.Contains(d.Method.SpanStart)).ToList();
        return Stage.All.Select(s =>
        {
            var found = declared.FirstOrDefault(d => d.Stage == s).Method;
            return new
            {
                name = found?.Identifier.Text ?? s.Name, title = s.Title, when = s.When, required = s.Required, skeleton = s.Skeleton,
                start = found is null ? -1 : found.Identifier.SpanStart - source.Start,
            };
        });
    }

    /// <summary>カーソルのある関数の名前と、カーソルが物、関節、カメラの名前の上なら、その名前。</summary>
    private static object At(Source source, int at)
    {
        var token = source.Root.FindToken(Math.Max(0, at - 1));
        if (!token.IsKind(SyntaxKind.StringLiteralToken))
            token = source.Root.FindToken(at);
        var method = token.Parent?.AncestorsAndSelf().OfType<MethodDeclarationSyntax>().FirstOrDefault();
        string? name = null, kind = null;
        if (token.Parent is LiteralExpressionSyntax { Token.Value: string written } literal && Named(literal, source.Names) is { } named
            && CodeNames.Find(named.List, written) is [var one])
            (name, kind) = (named.List[one], named.Kind);
        var first = method?.ParameterList.Parameters.FirstOrDefault();
        return new { method = method?.Identifier.Text, name, kind, parameter = first?.Identifier.Text, type = first?.Type?.ToString() };
    }

    // ---- 色分け、名前の変更、整形 ----

    /// <summary>型、関数、変数などの色を分けるための範囲。種類は types の順の番号。</summary>
    private static object Tokens(Source source)
    {
        var found = new List<int>();
        foreach (var token in source.Root.DescendantTokens(source.Own).Where(t => t.IsKind(SyntaxKind.IdentifierToken) && source.Own.Contains(t.Span)))
        {
            var node = token.Parent!;
            var symbol = source.Model.GetDeclaredSymbol(node) ?? source.Model.GetSymbolInfo(node).Symbol ?? source.Model.GetSymbolInfo(node).CandidateSymbols.FirstOrDefault();
            var type = symbol switch
            {
                ITypeSymbol { TypeKind: TypeKind.Struct } => 0,
                ITypeSymbol => 1,
                IMethodSymbol => 2,
                IParameterSymbol => 3,
                ILocalSymbol => 4,
                IPropertySymbol or IFieldSymbol => 5,
                _ => -1,
            };
            if (type >= 0)
                found.AddRange([token.SpanStart - source.Start, token.Span.Length, type]);
        }
        return found;
    }

    private static object? Rename(Source source, int at, string name)
    {
        if (!SyntaxFacts.IsValidIdentifier(name) || Symbol(source, at) is not { } symbol || !symbol.Locations.Any(l => l.SourceTree == source.Tree && source.Own.Contains(l.SourceSpan)))
            return null;
        return source.Root.DescendantTokens(source.Own)
            .Where(t => t.IsKind(SyntaxKind.IdentifierToken) && source.Own.Contains(t.Span) && t.ValueText == symbol.Name
                && SymbolEqualityComparer.Default.Equals(source.Model.GetDeclaredSymbol(t.Parent!) ?? source.Model.GetSymbolInfo(t.Parent!).Symbol, symbol))
            .Select(t => source.Range(t.Span));
    }

    /// <summary>字下げと空白をそろえたコード。</summary>
    private static string Format(Source source)
    {
        // 書いたコードだけを、クラスの中身として整える。
        using var workspace = new AdhocWorkspace();
        const string head = "class C\n{\n", tail = "\n}";
        var formatted = Formatter.Format(CSharpSyntaxTree.ParseText(head + source.Code + tail).GetRoot(), workspace).ToFullString().ReplaceLineEndings("\n");
        var from = formatted.IndexOf('{') + 2;
        var lines = formatted[from..formatted.LastIndexOf("\n}", StringComparison.Ordinal)].Split('\n');
        return string.Join('\n', lines.Select(l => l.StartsWith("    ", StringComparison.Ordinal) ? l[4..] : l));
    }
}
