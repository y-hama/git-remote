using System.Text.Json;
using UniPhys.Contracts;

namespace UniPhys.Backend;

/// <summary>
/// フォルダの index.json に書いた、ファイルやフォルダの題名と説明。どのフォルダにも置け、置かなければ名前だけで並ぶ。
/// 1件は { "file": 名前, "ja": 題名, "en": 題名, "noteJa": 説明, "noteEn": 説明 }。シーンには "quick": 順位（1 がいちばん大事）で、測定の代表にできる。
/// </summary>
internal sealed class Catalog
{
    private sealed record Entry(string File, string? Ja, string? En, string? NoteJa, string? NoteEn, int Quick = 0, bool Breakdown = false);

    private readonly List<Entry> entries;

    private Catalog(List<Entry> entries) => this.entries = entries;

    /// <summary>index.json が無い、または読めないフォルダは、空の一覧になる。</summary>
    public static Catalog Read(string folder)
    {
        try
        {
            var path = Path.Combine(folder, "index.json");
            if (System.IO.File.Exists(path))
                return new([.. (JsonSerializer.Deserialize<List<Entry>>(System.IO.File.ReadAllText(path), new JsonSerializerOptions(JsonSerializerDefaults.Web)) ?? [])
                    .Where(e => e is { File.Length: > 0 })]);
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException or JsonException)
        {
        }
        return new([]);
    }

    public int Order(string name) => entries.FindIndex(e => name.Equals(e.File, StringComparison.OrdinalIgnoreCase)) is >= 0 and var i ? i : int.MaxValue;

    /// <summary>測定で、計算ごとの時間の内訳も取るシーンか。</summary>
    public bool HasBreakdown(string name) => entries.FirstOrDefault(e => name.Equals(e.File, StringComparison.OrdinalIgnoreCase))?.Breakdown ?? false;

    /// <summary>測定の代表の順位。代表でなければ 0。</summary>
    public int QuickRank(string name) => entries.FirstOrDefault(e => name.Equals(e.File, StringComparison.OrdinalIgnoreCase))?.Quick ?? 0;

    public FileEntry Describe(FileEntry file)
    {
        if (entries.FirstOrDefault(e => file.Name.Equals(e.File, StringComparison.OrdinalIgnoreCase)) is not { } found)
            return file;
        if (found.Ja is { Length: > 0 } ja)
            file.Title = new() { Ja = ja, En = found.En ?? ja };
        if (found.NoteJa is { Length: > 0 } note)
            file.Note = new() { Ja = note, En = found.NoteEn ?? note };
        return file;
    }
}
