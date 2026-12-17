using System.Reflection;
using System.Text.Json;

namespace Env3D.UI.Services;

/// <summary>文言の取得 (FR-13)。ja.json (埋め込み) のキーを参照する。</summary>
public static class I18n
{
    private static readonly Dictionary<string, string> Messages = Load();

    private static Dictionary<string, string> Load()
    {
        using var s = typeof(I18n).Assembly.GetManifestResourceStream("Env3D.UI.ja.json")
            ?? throw new InvalidOperationException("ja.json が埋め込まれていません");
        return JsonSerializer.Deserialize<Dictionary<string, string>>(s) ?? [];
    }

    /// <summary>{name} を値で置き換える。未定義のキーはキーそのものを返す。</summary>
    public static string T(string key, params (string Name, object Value)[] args)
    {
        var s = Messages.TryGetValue(key, out var m) ? m : key;
        foreach (var (name, value) in args) s = s.Replace("{" + name + "}", Convert.ToString(value, System.Globalization.CultureInfo.InvariantCulture));
        return s;
    }

    /// <summary>キーがあれば文言、なければ fallback (スキーマ由来の値など、文言が用意されていないことがあるもの)。</summary>
    public static string TOr(string key, string fallback) => Messages.TryGetValue(key, out var m) ? m : fallback;

    public static bool Has(string key) => Messages.ContainsKey(key);
}
