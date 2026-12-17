// Env3D.Protocol.TsGen: Env3D.Protocol の record から TypeScript の型を生成する (設計 01 §9.1)。
// 使い方: Env3D.Protocol.TsGen <出力先 .ts> [--check]
//   --check: 書き込まず、既存ファイルと違えば終了コード 1 (テストで生成忘れを検出する)
using System.Reflection;
using System.Text;
using Env3D.Protocol;

if (args.Length < 1)
{
    Console.Error.WriteLine("使い方: Env3D.Protocol.TsGen <出力先 .ts> [--check]");
    return 2;
}
var output = args[0];
bool check = args.Contains("--check");
var text = TsGenerator.Generate();
if (check)
{
    var current = File.Exists(output) ? File.ReadAllText(output).ReplaceLineEndings("\n") : "";
    if (current != text)
    {
        Console.Error.WriteLine($"{output} が古くなっています。scripts/gen-protocol.sh で生成し直してください");
        return 1;
    }
    Console.WriteLine($"{output} は最新です");
    return 0;
}
Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(output))!);
File.WriteAllText(output, text, new UTF8Encoding(false));
Console.WriteLine($"生成: {output}");
return 0;

static class TsGenerator
{
    public static string Generate()
    {
        var sb = new StringBuilder();
        sb.Append("// このファイルは Env3D.Protocol.TsGen が生成します。手で編集しないでください。\n");
        sb.Append("/* eslint-disable */\n\n");
        sb.Append($"export const PROTOCOL_VERSION = {Envelope.CurrentVersion};\n\n");
        sb.Append("export interface Envelope<T = unknown> {\n  v: number;\n  type: string;\n  id: string | null;\n  payload: T;\n}\n\n");

        var messages = ProtocolJson.AllMessages();
        var queue = new Queue<Type>(messages.Select(m => m.PayloadType).Distinct());
        var done = new SortedDictionary<string, string>(StringComparer.Ordinal);
        while (queue.Count > 0)
        {
            var t = queue.Dequeue();
            if (done.ContainsKey(t.Name)) continue;
            done[t.Name] = t.IsEnum ? EmitEnum(t) : EmitRecord(t, queue);
        }
        foreach (var body in done.Values) sb.Append(body).Append('\n');

        foreach (var dir in new[] { Direction.ToServer, Direction.ToClient })
        {
            var name = dir == Direction.ToServer ? "ToServerMessages" : "ToClientMessages";
            sb.Append($"export interface {name} {{\n");
            foreach (var m in messages.Where(m => m.Direction == dir))
                sb.Append($"  \"{m.Type}\": {m.PayloadType.Name};\n");
            sb.Append("}\n\n");
        }
        sb.Append("export type ToServerType = keyof ToServerMessages;\n");
        sb.Append("export type ToClientType = keyof ToClientMessages;\n");
        return sb.ToString();
    }

    private static string Camel(string s) => char.ToLowerInvariant(s[0]) + s[1..];

    private static string EmitEnum(Type t)
        => $"export type {t.Name} = {string.Join(" | ", Enum.GetNames(t).Select(n => $"\"{Camel(n)}\""))};\n";

    private static string EmitRecord(Type t, Queue<Type> queue)
    {
        var sb = new StringBuilder($"export interface {t.Name} {{\n");
        var nullability = new NullabilityInfoContext();
        // 送信用の型は、既定値のある引数を TypeScript で省略可にする
        var optional = t.GetCustomAttribute<ProtocolInputAttribute>() is null ? new HashSet<string>()
            : t.GetConstructors().SelectMany(c => c.GetParameters()).Where(a => a.HasDefaultValue).Select(a => a.Name!).ToHashSet(StringComparer.OrdinalIgnoreCase);
        foreach (var p in t.GetProperties(BindingFlags.Public | BindingFlags.Instance)
                     .Where(p => p.Name != "EqualityContract").OrderBy(p => p.MetadataToken))
        {
            var nullable = nullability.Create(p).ReadState == NullabilityState.Nullable;
            var ts = TsType(p.PropertyType, queue);
            if (nullable && !ts.EndsWith(" | null")) ts += " | null";
            sb.Append($"  {Camel(p.Name)}{(optional.Contains(p.Name) ? "?" : "")}: {ts};\n");
        }
        sb.Append("}\n");
        return sb.ToString();
    }

    private static string TsType(Type t, Queue<Type> queue)
    {
        if (Nullable.GetUnderlyingType(t) is { } u) return TsType(u, queue) + " | null";
        if (t == typeof(string)) return "string";
        if (t == typeof(System.Text.Json.JsonElement)) return "unknown";
        if (t == typeof(bool)) return "boolean";
        if (t == typeof(int) || t == typeof(long) || t == typeof(double) || t == typeof(float) || t == typeof(short) || t == typeof(byte)) return "number";
        if (t.IsArray) return $"{TsType(t.GetElementType()!, queue)}[]";
        if (t.IsGenericType && typeof(System.Collections.IEnumerable).IsAssignableFrom(t))
            return $"{TsType(t.GetGenericArguments()[0], queue)}[]";
        if (t.IsEnum || t.IsClass) { queue.Enqueue(t); return t.Name; }
        throw new NotSupportedException($"TypeScript に変換できない型: {t}");
    }
}
