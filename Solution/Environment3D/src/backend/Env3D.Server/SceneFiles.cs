using Env3D.Core.Scene;

namespace Env3D.Server;

/// <summary>ホストの標準ダイアログ (Windows ホストのみ、設計 03 §7)。キャンセルなら null。</summary>
public interface ISceneFileDialogs
{
    Task<string?> OpenSceneAsync(string? initialDirectory);
    Task<string?> SaveSceneAsync(string? initialDirectory, string? suggestedName);
}

/// <summary>
/// シーンファイルの置き場 (scenes/ フォルダ) と読み書き。
/// 開ける・書けるのは scenes/ の中と、ホストの標準ダイアログで利用者が選んだファイルだけ
/// (ブラウザの別のページから WebSocket で任意のファイルを読み書きされないように)。
/// </summary>
public sealed class SceneFiles(string root)
{
    public const string Extension = ".e3scene";
    private readonly HashSet<string> _chosen = new(StringComparer.OrdinalIgnoreCase);

    public string Root { get; } = Path.GetFullPath(root);

    /// <summary>標準ダイアログで選ばれたパスを許可する。</summary>
    public string Allow(string path)
    {
        var full = Path.GetFullPath(path);
        lock (_chosen) _chosen.Add(full);
        return full;
    }

    /// <summary>scenes/ の中の相対パス、または許可済みの絶対パスを実際のパスにする。</summary>
    public string Resolve(string path)
    {
        if (string.IsNullOrWhiteSpace(path)) throw new ArgumentException("パスが空です");
        var full = Path.GetFullPath(Path.IsPathRooted(path) ? path : Path.Combine(Root, path));
        if (!full.EndsWith(Extension, StringComparison.OrdinalIgnoreCase)) full += Extension;
        bool inside = full.StartsWith(Root.TrimEnd(Path.DirectorySeparatorChar) + Path.DirectorySeparatorChar, StringComparison.OrdinalIgnoreCase);
        bool chosen;
        lock (_chosen) chosen = _chosen.Contains(full);
        if (!inside && !chosen) throw new ArgumentException($"scenes フォルダの外のファイルは開けません: {path}");
        return full;
    }

    /// <summary>表示用のパス (scenes/ の中なら相対)。</summary>
    public string Display(string full)
    {
        var rel = Path.GetRelativePath(Root, full);
        return rel.StartsWith("..", StringComparison.Ordinal) || Path.IsPathRooted(rel) ? full : rel.Replace('\\', '/');
    }

    public IReadOnlyList<(string Path, string Name, bool Sample)> List()
    {
        if (!Directory.Exists(Root)) return [];
        return Directory.EnumerateFiles(Root, "*" + Extension, SearchOption.AllDirectories)
            .Select(f => (Display(f), Path.GetFileNameWithoutExtension(f), Display(f).StartsWith("samples/", StringComparison.OrdinalIgnoreCase)))
            .OrderByDescending(x => x.Item3).ThenBy(x => x.Item1, StringComparer.OrdinalIgnoreCase)
            .ToList();
    }

    public SceneDocument Load(string full) => SceneSerializer.Load(full);

    /// <summary>一時ファイルに書いてから置き換える (書き込み途中で落ちても元のファイルが壊れない)。</summary>
    public void Save(SceneDocument scene, string full)
    {
        Directory.CreateDirectory(Path.GetDirectoryName(full)!);
        var tmp = full + ".tmp";
        File.WriteAllText(tmp, SceneSerializer.Serialize(scene));
        File.Move(tmp, full, overwrite: true);
    }

    /// <summary>実行ファイルの隣の scenes、なければ上位フォルダの scenes (samples を含むもの)、なければ文書フォルダに作る。</summary>
    public static string FindRoot()
    {
        for (var dir = new DirectoryInfo(AppContext.BaseDirectory); dir is not null; dir = dir.Parent)
        {
            var p = Path.Combine(dir.FullName, "scenes");
            if (Directory.Exists(Path.Combine(p, "samples"))) return p;
        }
        var docs = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.MyDocuments), "Environment3D", "scenes");
        Directory.CreateDirectory(docs);
        return docs;
    }
}
