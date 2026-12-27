using System.Collections.Concurrent;
using UniPhys.Core;
using UniPhys.Rendering;

namespace UniPhys.Backend;

/// <summary>読み込んだメッシュの控え。ファイルが更新されていれば読み直す。</summary>
public sealed class MeshStore
{
    private readonly ConcurrentDictionary<string, (DateTime Modified, MeshBvh Mesh)> cache = new();

    /// <summary>シーンの中に持つ形。鍵は内容から決まるので、どのシーンのものも一緒に覚える。</summary>
    private readonly ConcurrentDictionary<string, MeshBvh> made = new();

    public void Register(Scene scene)
    {
        foreach (var (key, mesh) in scene.Meshes)
            made.GetOrAdd(key, _ => new MeshBvh(mesh));
    }

    /// <exception cref="MeshFormatException">読み込めない。</exception>
    public MeshBvh Load(string path)
    {
        if (SceneMeshes.IsKey(path))
            return made.GetValueOrDefault(path) ?? throw new MeshFormatException(new("作ったメッシュの形がありません", "The shape of the mesh is missing"));
        try
        {
            var modified = File.GetLastWriteTimeUtc(path);
            if (cache.TryGetValue(path, out var entry) && entry.Modified == modified)
                return entry.Mesh;
            var mesh = new MeshBvh(MeshFile.Load(path));
            cache[path] = (modified, mesh);
            return mesh;
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException)
        {
            throw new MeshFormatException(new($"「{path}」を開けません", $"Cannot open \"{path}\""), e);
        }
    }

    /// <summary>描画用。読み込み済みのものだけを返し、ファイルには触れない。</summary>
    public MeshBvh? Find(string path) => made.GetValueOrDefault(path) ?? (cache.TryGetValue(path, out var entry) ? entry.Mesh : null);

    /// <summary>シーンで使うメッシュをすべて読み込む。</summary>
    /// <exception cref="MeshFormatException">読み込めない。</exception>
    public void LoadAll(Scene scene)
    {
        Register(scene);
        foreach (var node in scene.Nodes.Values.OfType<SceneObject>())
            if (node.Trait(TraitKeys.Shape) is { } shape && shape.Text("kind") == "mesh" && shape.Text("file") is { Length: > 0 } mesh)
                Load(mesh);
    }
}
