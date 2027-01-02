using System.Text.Json;
using System.Collections.Immutable;
using Grpc.Core;
using Grpc.Core.Interceptors;
using UniPhys.Compute;
using UniPhys.Contracts;
using UniPhys.Core;
using UniPhys.Learning;
using UniPhys.Physics;
using UniPhys.Physics.Continuum;
using UniPhys.Rendering;
using P = UniPhys.Contracts;

namespace UniPhys.Backend;

/// <summary>形の正しくない要求を、内部エラーではなく「引数の誤り」として返す。</summary>
public sealed class ArgumentInterceptor : Interceptor
{
    public override async Task<TResponse> UnaryServerHandler<TRequest, TResponse>(TRequest request, ServerCallContext context, UnaryServerMethod<TRequest, TResponse> continuation)
    {
        try
        {
            return await continuation(request, context);
        }
        catch (Exception e) when (e is FormatException or ArgumentException)
        {
            throw new RpcException(new Grpc.Core.Status(StatusCode.InvalidArgument, e.Message));
        }
    }
}

public sealed class SceneApi(Engine engine, IConfiguration configuration) : SceneService.SceneServiceBase
{
    private static readonly Result Applied = new();
    internal static Result Recording => Mapping.Invalid(new("録画中は操作できません。録画を中止してください", "Not available while recording. Stop the recording first"));

    public override Task<Schema> GetSchema(SchemaRequest request, ServerCallContext context) => Task.FromResult(Mapping.ToSchema());

    public override Task<SceneData> GetScene(Empty request, ServerCallContext context) => Task.FromResult(Mapping.ToProto(engine.State, file => engine.Meshes.Find(file)?.Mesh));

    public override Task<Result> NewScene(NewSceneRequest request, ServerCallContext context) => engine.Invoke(e =>
    {
        if (e.Recording)
            return Recording;
        e.Replace(Scene.CreateForViewing(), null);
        return Applied;
    });

    public override Task<Result> LoadScene(PathRequest request, ServerCallContext context) => Load(engine, request.Path);

    public static async Task<Result> Load(Engine engine, string file)
    {
        try
        {
            var path = Path.GetFullPath(file);
            var scene = SceneSerializer.Load(path, out var changed);
            engine.Meshes.LoadAll(scene);
            var replaced = await engine.Invoke(e =>
            {
                if (e.Recording)
                    return false;
                e.Replace(scene, path);
                return true;
            });
            if (!replaced)
                return Recording;
            var message = Changed(changed);
            if (scene.Medium.Kind == MediumKind.Air && SceneSerializer.LacksMedium(await File.ReadAllTextAsync(path)))
                message = Also(message, "このシーンは、空気の力を加える前に保存されています。空気を入れて開いたので、前と動きが変わります。前の動きに戻すには、「シーン」の「周りの媒質」で「真空」を選んでください",
                    "This scene was saved before air forces existed. It was opened with air, so it moves differently. Choose Vacuum under Scene > Surrounding medium to restore the old motion");
            // 体が持つ学んだ動きが、今のシーンと違う媒質で学んでいる時も知らせる。
            if (scene.Nodes.Values.Any(n => n.Skill is { } skill && LearnedPolicy.Parse(skill.Policy).Setup.Unit.Medium.Kind != scene.Medium.Kind))
                message = Also(message, "体が持つ学んだ動きは、今のシーンと違う周りの媒質で学んでいます。動きが悪くなることがあります。同じ媒質にするか、学び直してください",
                    "A learned motion in this scene was trained in a different surrounding medium and may perform worse. Use the same medium or train again");
            return new() { Message = message };
        }
        catch (SceneFormatException e)
        {
            return Mapping.Invalid(e.Text);
        }
        catch (MeshFormatException e)
        {
            return Mapping.Invalid(e.Text);
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException)
        {
            return Mapping.Invalid(new("ファイルを開けません", "Cannot open the file"));
        }
    }

    public override async Task<Result> SaveScene(PathRequest request, ServerCallContext context)
    {
        const string extension = ".uniphys.json";
        if (engine.State.EditingUnit)
            return Mapping.Invalid(new("学習設定の画面を閉じてから保存してください", "Close the learning screen before saving"));
        var path = Path.GetFullPath(request.Path);
        if (!path.EndsWith(extension, StringComparison.OrdinalIgnoreCase) && !path.EndsWith(LearningApi.Extension, StringComparison.OrdinalIgnoreCase))
            path += extension;
        try
        {
            var scene = engine.State.Scene;
            SceneSerializer.Save(scene, path);
            await engine.Invoke(e =>
            {
                e.MarkSaved(scene, path);
                return true;
            });
            return Applied;
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException)
        {
            return Mapping.Invalid(new("ファイルに保存できません", "Cannot save the file"));
        }
    }

    public override Task<Result> Edit(EditRequest request, ServerCallContext context)
    {
        // 時間のかかるメッシュの読込は、シミュレーションを止めないようここで済ませる。
        foreach (var p in request.Edits.Where(e => e.KindCase == EditItem.KindOneofCase.SetProperty).Select(e => e.SetProperty))
            if (p is { Trait: TraitKeys.Shape, Property: "file", Value.Text.Length: > 0 } && !SceneMeshes.IsKey(p.Value.Text))
                try
                {
                    p.Value.Text = Path.GetFullPath(p.Value.Text);
                    engine.Meshes.Load(p.Value.Text);
                }
                catch (MeshFormatException e)
                {
                    return Task.FromResult(Mapping.Invalid(e.Text, "shape.file"));
                }
        return engine.Invoke(e =>
        {
            if (e.Recording)
                return Recording;
            SceneEdit[] edits;
            try
            {
                edits = [.. request.Edits.SelectMany(i => i.KindCase == EditItem.KindOneofCase.Arrange ? Arrange(e.Session.Scene, i.Arrange) : i.KindCase == EditItem.KindOneofCase.Repeat ? Repeat(e.Session.Scene, i.Repeat) : Transformed(e.Session.Scene, i))];
            }
            catch (SceneEditException error)
            {
                return Mapping.Invalid(error.Error.Message);
            }
            edits = [.. edits, .. Placement(e.Session.Scene, edits, request.Edits)];
            var edit = JointPoser.Follow(e.Session.Scene, new SceneEdit.Batch([.. edits]), file => engine.Meshes.Find(file)?.Mesh);
            return e.Session.Edit(edit, request.BaseRevision, request.AllowReset).ToProto();
        });
    }

    public override Task<Result> Undo(UndoRequest request, ServerCallContext context) => engine.Invoke(e =>
    {
        if (e.Recording)
            return Recording;
        e.EndDrag();
        return e.Session.Undo(request.Redo, request.AllowReset).ToProto();
    });

    /// <summary>編集の指定を直す。大きさだけを変える時は、載っている面の上に置いたままにする。</summary>
    private IEnumerable<SceneEdit> Transformed(Scene scene, EditItem item)
    {
        var sized = Sized(scene, item);
        var edits = Mapping.ToCore(sized, scene).ToList();
        if (sized.KindCase == EditItem.KindOneofCase.SetTransform && sized.SetTransform is { Position: null, Euler: null, Scale: not null } t
            && scene.Nodes.ContainsKey(Mapping.ParseId(t.Id)))
        {
            Scene? after = null;
            try
            {
                after = SceneEditor.Apply(scene, new SceneEdit.Batch([.. edits])).Scene;
            }
            catch (SceneEditException)
            {
                // 問題は、この後の編集で知らせる。
            }
            if (after is not null && Arrangement.KeepOnSupport(scene, after, Mapping.ParseId(t.Id), file => engine.Meshes.Find(file)?.Mesh) is { } kept)
                edits.Add(kept);
        }
        return edits;
    }

    /// <summary>寸法で指定した編集を、拡縮の指定に直す。</summary>
    private EditItem Sized(Scene scene, EditItem item)
    {
        if (item.KindCase != EditItem.KindOneofCase.SetTransform || item.SetTransform.Size is not { } wanted)
            return item;
        if (scene.Nodes.GetValueOrDefault(Mapping.ParseId(item.SetTransform.Id)) is not SceneObject node
            || Mapping.SizeOf(node, file => engine.Meshes.Find(file)?.Mesh) is not { } now)
            throw new SceneEditException(new(null, "size", new("形の無い物の寸法は変えられません", "An object without a shape has no size")));
        if (!(wanted.X > 0 && wanted.Y > 0 && wanted.Z > 0 && now.X > 0 && now.Y > 0 && now.Z > 0))
            throw new SceneEditException(new(null, "size", new("寸法は 0 より大きくしてください", "The size must be greater than zero")));
        var next = item.Clone();
        next.SetTransform.Size = null;
        next.SetTransform.Scale = new Vector3D(node.Scale.X * wanted.X / now.X, node.Scale.Y * wanted.Y / now.Y, node.Scale.Z * wanted.Z / now.Z).ToProto();
        return next;
    }

    private IEnumerable<SceneEdit> Arrange(Scene scene, ArrangeEdit a) =>
        Arrangement.Edits(scene, [.. a.Ids.Select(Mapping.ParseId)], (ArrangeKind)a.Kind, Math.Clamp(a.Axis, 0, 2), file => engine.Meshes.Find(file)?.Mesh);

    private IEnumerable<SceneEdit> Repeat(Scene scene, RepeatEdit r) =>
        Arrangement.Repeat(scene, [.. r.Ids.Select(Mapping.ParseId)], r.CountX, r.CountY, r.CountZ, r.Pitch?.ToCore() ?? Vector3D.Zero, file => engine.Meshes.Find(file)?.Mesh);

    /// <summary>「追加」で加えた形を、今の視点に合う大きさにして、ほかの物と重ならない所へ置く編集を足す。</summary>
    private IEnumerable<SceneEdit> Placement(Scene scene, SceneEdit[] edits, IEnumerable<EditItem> items)
    {
        foreach (var edit in DuplicatePlacement(scene, edits, items))
            yield return edit;
        foreach (var add in items.Where(i => i.KindCase == EditItem.KindOneofCase.AddNode && i.AddNode is { Place: true, IsGroup: false }).Select(i => i.AddNode))
        {
            var id = Mapping.ParseId(add.Id);
            Scene added;
            try
            {
                added = SceneEditor.Apply(scene, new SceneEdit.Batch([.. edits])).Scene;
            }
            catch (SceneEditException)
            {
                yield break;   // 問題は、この後の編集で知らせる。
            }
            if (added.Nodes.GetValueOrDefault(id) is not SceneObject { } node || node.Trait(TraitKeys.Shape) is not { } shape)
                continue;
            // メッシュのファイルと地面は、大きさを変えない。
            if (shape.Text("kind") != "mesh")
            {
                var size = new SceneEdit.SetScale(id, Vector3D.One * SizeFor(scene.View.FreeCamera.Distance));
                added = SceneEditor.Apply(added, size).Scene;
                yield return size;
            }
            if (add.At is { } at && BodyShape.Of((SceneObject)added.Nodes[id], added.WorldPose(id), file => engine.Meshes.Find(file)?.Mesh) is { } shaped)
            {
                var onto = at.ToCore() - new Vector3D((shaped.Min.X + shaped.Max.X) / 2, (shaped.Min.Y + shaped.Max.Y) / 2, shaped.Min.Z);
                // 指した所のそばに別の物があって重なる時は、近くの空いた所に置く。
                onto += SelectionBoxes.FreeNear(added, (shaped.Min + onto, shaped.Max + onto), new HashSet<Guid> { id }, file => engine.Meshes.Find(file)?.Mesh);
                var parent = node.Parent is { } p ? added.WorldPose(p) : Pose.Identity;
                yield return new SceneEdit.SetPose(id, node.Pose with { Position = node.Pose.Position + parent.Rotation.Conjugate().Rotate(onto) });
                continue;
            }
            // グループの中に加える物は、中の好きな所に置けるように、ずらさない。
            if (add.Parent.Length > 0)
                continue;
            // 下の面が床(z=0)に乗る高さにしてから、置ける所を調べる。
            var lift = BodyShape.Of((SceneObject)added.Nodes[id], node.Pose, file => engine.Meshes.Find(file)?.Mesh) is { } body ? -body.Min.Z : 0;
            var standing = (SceneObject)added.Nodes[id] with { Pose = node.Pose with { Position = node.Pose.Position + new Vector3D(0, 0, lift) } };
            // 加えた形だけを持つシーンを作って、置ける所を調べる。
            var alone = added with { Nodes = ImmutableDictionary<Guid, SceneNode>.Empty.Add(id, standing), Roots = [id] };
            var place = GroupShape.FreePlace(scene, alone, file => engine.Meshes.Find(file)?.Mesh) + new Vector3D(0, 0, lift);
            if (place != Vector3D.Zero)
                yield return new SceneEdit.SetPose(id, node.Pose with { Position = node.Pose.Position + place });
        }
    }

    /// <summary>グループの下の面の中央が at に来るずれ。</summary>
    private Vector3D Onto(Scene part, Vector3D at)
    {
        var boxes = part.Roots.Select(r => SelectionBoxes.Of(part, r, file => engine.Meshes.Find(file)?.Mesh)).OfType<(Vector3D Min, Vector3D Max)>().ToList();
        return boxes.Count == 0 ? at
            : at - new Vector3D((boxes.Min(b => b.Min.X) + boxes.Max(b => b.Max.X)) / 2, (boxes.Min(b => b.Min.Y) + boxes.Max(b => b.Max.Y)) / 2, boxes.Min(b => b.Min.Z));
    }

    /// <summary>複製した物は、元と重ならないように、X の向きの空いた所へ、まとめてずらす。並びは元のまま保つ。</summary>
    private IEnumerable<SceneEdit> DuplicatePlacement(Scene scene, SceneEdit[] edits, IEnumerable<EditItem> items)
    {
        var copies = items.Where(i => i.KindCase == EditItem.KindOneofCase.Duplicate).SelectMany(i => i.Duplicate.Copies).Select(Mapping.ParseId).ToList();
        if (copies.Count == 0)
            yield break;
        Scene copied;
        try
        {
            copied = SceneEditor.Apply(scene, new SceneEdit.Batch([.. edits])).Scene;
        }
        catch (SceneEditException)
        {
            yield break;
        }
        var tops = copies.Where(copied.Nodes.ContainsKey).ToList();
        if (tops.Count == 0)
            yield break;
        // 写した物だけを、ワールドの姿勢で持つシーンにする。
        var alone = copied with
        {
            Nodes = tops.SelectMany(copied.Subtree).ToImmutableDictionary(n => n.Id, n => tops.Contains(n.Id) ? n with { Parent = null, Pose = copied.WorldPose(n.Id) } : n),
            Roots = [.. tops],
        };
        var shift = GroupShape.FreePlace(scene, alone, file => engine.Meshes.Find(file)?.Mesh);
        // 形の無い物(光源とカメラ)は、重なりを調べられないので、視点の距離の 1/10 だけずらす。
        if (shift == Vector3D.Zero && alone.Nodes.Values.All(n => n is SceneObject o && (o.Trait(TraitKeys.Light) ?? o.Trait(TraitKeys.Camera)) is not null && o.Trait(TraitKeys.Shape) is null))
            shift = new(SizeFor(scene.View.FreeCamera.Distance), 0, 0);
        if (shift == Vector3D.Zero)
            yield break;
        foreach (var id in tops)
        {
            var node = copied.Nodes[id];
            var parent = node.Parent is { } p ? copied.WorldPose(p) : Pose.Identity;
            yield return new SceneEdit.SetPose(id, node.Pose with { Position = node.Pose.Position + parent.Rotation.Conjugate().Rotate(shift) });
        }
    }

    /// <summary>初めの視点の距離（8 m）を 1 として、1、2、5 の刻みに丸めた倍率。</summary>
    private static double SizeFor(double distance)
    {
        var ratio = distance / 8;
        var unit = Math.Pow(10, Math.Floor(Math.Log10(ratio)));
        return new[] { 1.0, 2, 5, 10 }.MinBy(s => Math.Abs(Math.Log(s * unit / ratio))) * unit;
    }

    public override Task<Result> SaveGroup(SaveNodeRequest request, ServerCallContext context) => Task.FromResult(SaveNode(request, [".uniphys-group.json"], (scene, id, path) =>
    {
        SceneSerializer.SaveGroup(SceneEditor.Extract(scene, id), path);
        return Applied;
    }));

    public override Task<Result> SaveHull(SaveNodeRequest request, ServerCallContext context) => Task.FromResult(SaveMesh(request, true));

    public override Task<Result> SaveOutline(SaveNodeRequest request, ServerCallContext context) => Task.FromResult(SaveMesh(request, false));

    public override Task<Result> SaveJoined(SaveJoinedRequest request, ServerCallContext context) => Task.FromResult(SaveNode(new() { Id = request.Id, Path = request.Path }, [".stl", ".obj"], (scene, id, path) =>
    {
        var (mesh, thin) = GroupShape.Joined(SceneEditor.Extract(scene, id), file => engine.Meshes.Load(file).Mesh, request.Width switch { JoinWidth.Thin => 0.5, JoinWidth.Thick => 2, _ => 1 });
        MeshFile.Save(mesh, path);
        return AtStart(thin);
    }));

    private Result SaveMesh(SaveNodeRequest request, bool hull) => SaveNode(request, [".stl", ".obj"], (scene, id, path) =>
    {
        Core.Mesh Load(string file) => engine.Meshes.Load(file).Mesh;
        var part = SceneEditor.Extract(scene, id);
        if (JointedShape.Of(part, hull, Load) is var (parts, build))
            return SaveJointed(parts, build, path);
        var (mesh, thin) = hull ? (GroupShape.Hull(part, Load), []) : GroupShape.Outline(part, Load);
        MeshFile.Save(mesh, path);
        return AtStart(thin);
    });

    /// <summary>部分ごとのメッシュを1つのフォルダに書き、それらを関節でつなぐグループのファイルを隣に書く。</summary>
    /// <remarks>画面で上書きを確かめるのは path だけなので、ここで書くファイルは、まだ無い名前にする。</remarks>
    private Result SaveJointed(JointedPart[] parts, Func<IReadOnlyList<string>, Scene> build, string path)
    {
        var (stem, extension) = (Path.Combine(Path.GetDirectoryName(path)!, Path.GetFileNameWithoutExtension(path)), Path.GetExtension(path));
        string Group(string s) => s + ".uniphys-group.json";
        string Folder(string s) => s + ".parts";
        var free = Enumerable.Range(1, int.MaxValue).Select(i => i == 1 ? stem : $"{stem} {i}").First(s => !File.Exists(Group(s)) && !Path.Exists(Folder(s)));
        Directory.CreateDirectory(Folder(free));
        var used = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
        var files = new List<string>();
        foreach (var p in parts)
        {
            var name = string.Concat(p.Node.Name.Select(c => char.IsControl(c) || "/\\:*?\"<>|".Contains(c) ? '_' : c));
            var file = Enumerable.Range(1, int.MaxValue).Select(i => i == 1 ? name : $"{name} {i}").First(used.Add) + extension;
            files.Add(Path.Combine(Folder(free), file));
            MeshFile.Save(p.Mesh, files[^1]);
        }
        SceneSerializer.SaveGroup(build(files), Group(free));
        var result = AtStart([.. parts.SelectMany(p => p.Thin)]);
        result.GroupFile = Path.GetFileName(free);
        return result;
    }

    /// <param name="thin">薄すぎて欠けているおそれのある物の名前。</param>
    private Result AtStart(IReadOnlyList<string> thin)
    {
        var result = AtStart();
        if (thin.Count > 0)
            result.Message = TooThin(thin, result.Message);
        return result;
    }

    private static Text TooThin(IReadOnlyList<string> thin, Text? then)
    {
        var names = string.Join(", ", thin);
        return new() { Ja = $"全体に比べて薄すぎ、欠けているおそれのある物があります: {names}。{then?.Ja}", En = $"Too thin compared with the whole, so parts may be missing: {names}. {then?.En}" };
    }

    /// <summary>時刻0の形を保存した時の結果。動かした後なら、今の形ではないことを知らせる。</summary>
    private Result AtStart() => engine.State.Step == 0 ? new() : new() { Message = new() { Ja = "形は、時刻0のものです。", En = "The shape is the one at time 0." } };

    /// <param name="extensions">付けられる拡張子。どれも付いていなければ、1つめを付ける。</param>
    private Result SaveNode(SaveNodeRequest request, string[] extensions, Func<Scene, Guid, string, Result> save)
    {
        var path = Path.GetFullPath(request.Path);
        if (!extensions.Any(x => path.EndsWith(x, StringComparison.OrdinalIgnoreCase)))
            path += extensions[0];
        try
        {
            return save(engine.State.Scene, Mapping.ParseId(request.Id), path);
        }
        catch (SceneEditException e)
        {
            return Mapping.Invalid(e.Error.Message);
        }
        catch (MeshFormatException e)
        {
            return Mapping.Invalid(e.Text);
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException)
        {
            return Mapping.Invalid(new("ファイルに保存できません", "Cannot save the file"));
        }
    }

    public override async Task<Result> InsertGroup(InsertGroupRequest request, ServerCallContext context)
    {
        try
        {
            var id = Mapping.ParseId(request.Id);
            var part = SceneSerializer.LoadGroup(Path.GetFullPath(request.Path), out var changed);
            engine.Meshes.LoadAll(part);
            var result = await engine.Invoke(e => e.Session.Edit(new SceneEdit.InsertGroup(id, part, request.At is { } at ? Onto(part, at.ToCore()) : GroupShape.FreePlace(e.Session.Scene, part, file => engine.Meshes.Find(file)?.Mesh)), request.BaseRevision, request.AllowReset).ToProto());
            if (result.Status == P.Status.Applied)
                result.Message = Changed(changed);
            return result;
        }
        catch (SceneFormatException e)
        {
            return Mapping.Invalid(e.Text);
        }
        catch (MeshFormatException e)
        {
            return Mapping.Invalid(e.Text);
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException)
        {
            return Mapping.Invalid(new("ファイルを開けません", "Cannot open the file"));
        }
    }

    public override async Task<ConnectResult> Connect(ConnectRequest request, ServerCallContext context)
    {
        var (scene, ids) = (engine.State.Scene, request.Ids.Select(Mapping.ParseId).ToArray());
        SceneEdit edit;
        System.Collections.Immutable.ImmutableArray<Guid> joints;
        try
        {
            // 形を調べるのに時間がかかるので、シミュレーションの外で決める。その間にシーンが変わったら、版番号で分かる。
            (edit, joints) = JointPlanner.Connect(scene, ids, request.Kind, request.Name, file => engine.Meshes.Find(file)?.Mesh);
        }
        catch (SceneEditException e)
        {
            return new() { Result = Mapping.Invalid(e.Error.Message) };
        }
        var result = await engine.Invoke(e => e.Recording ? Recording : e.Session.Edit(edit, request.BaseRevision, request.AllowReset).ToProto());
        return new() { Result = result, Joints = { joints.Select(j => j.ToString()) } };
    }

    public override Task<Result> MakeMesh(MakeMeshRequest request, ServerCallContext context)
    {
        try
        {
            // 形を作るのに時間がかかるので、シミュレーションの外で作る。
            var part = SceneEditor.Extract(engine.State.Scene, Mapping.ParseId(request.Id));
            var (asset, thin) = GroupShape.Asset(part, (MeshMethod)request.Kind, request.Name, file => engine.Meshes.Load(file).Mesh,
                request.Width switch { JoinWidth.Thin => 0.5, JoinWidth.Thick => 2, _ => 1 });
            engine.Meshes.Register(asset);
            return engine.Invoke(e =>
            {
                if (e.Recording)
                    return Recording;
                var result = e.Session.Edit(new SceneEdit.AddMesh(asset), request.BaseRevision, false).ToProto();
                if (result.Status == P.Status.Applied && thin.Count > 0)
                    result.Message = TooThin(thin, null);
                return result;
            });
        }
        catch (SceneEditException e)
        {
            return Task.FromResult(Mapping.Invalid(e.Error.Message));
        }
        catch (MeshFormatException e)
        {
            return Task.FromResult(Mapping.Invalid(e.Text));
        }
    }

    public override Task<Result> PlaceMesh(PlaceMeshRequest request, ServerCallContext context)
    {
        var (mesh, id) = (Mapping.ParseId(request.Mesh), Mapping.ParseId(request.Id));
        return engine.Invoke(e =>
        {
            if (e.Recording)
                return Recording;
            var scene = e.Session.Scene;
            if (scene.Library.FirstOrDefault(p => p.Roots[0] == mesh) is not { } asset)
                return Mapping.Invalid(new("作ったメッシュが見つかりません", "The mesh does not exist"));
            var part = asset with { Meshes = SceneMeshes.Used(asset).ToImmutableDictionary(k => k, k => scene.Meshes[k]) };
            var place = GroupShape.FreePlace(scene, part, file => engine.Meshes.Find(file)?.Mesh);
            return e.Session.Edit(new SceneEdit.InsertGroup(id, part, place), request.BaseRevision, request.AllowReset).ToProto();
        });
    }

    /// <summary>
    /// シーンのフォルダの中の groups に置いた、初めから用意したストラクチャーと物と、
    /// 共通のフォルダに利用者が保存したストラクチャー（名前の順）。
    /// 用意した物は、置いてあるファイルをすべて並べる。順と表示名は、同じフォルダの index.json が決める（無い物は後ろに、物の名前で並ぶ）。
    /// </summary>
    public override Task<SampleList> ListSamples(Empty request, ServerCallContext context)
    {
        var list = new SampleList();
        if (configuration["folder"] is { Length: > 0 } folder)
            list.Samples.Add(Shipped(Path.GetFullPath(Path.Combine(folder, "groups"))));
        try
        {
            list.Samples.Add(Directory.EnumerateFiles(PartsFolder(), "*" + groupExtension).Order(StringComparer.CurrentCultureIgnoreCase)
                .Select(Sample).OfType<Sample>().Where(s => s.Structure));
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException)
        {
            // フォルダを開けなくても、初めから用意したものは並べる。
        }
        return Task.FromResult(list);
    }

    private const string groupExtension = ".uniphys-group.json";

    private sealed record Listed(string File, string Ja, string En);

    private static IEnumerable<Sample> Shipped(string folder)
    {
        List<Listed> index = [];
        string[] files = [];
        try
        {
            files = [.. Directory.EnumerateFiles(folder, "*" + groupExtension).Order(StringComparer.Ordinal)];
            var path = Path.Combine(folder, "index.json");
            if (File.Exists(path))
                index = JsonSerializer.Deserialize<List<Listed>>(File.ReadAllText(path), new JsonSerializerOptions(JsonSerializerDefaults.Web)) ?? [];
        }
        // 一覧の順と表示名が読めなくても、置いてある物は並べる。
        catch (Exception e) when (e is IOException or UnauthorizedAccessException or JsonException)
        {
        }
        int At(string file) => index.FindIndex(l => file.Equals(l.File + groupExtension, StringComparison.OrdinalIgnoreCase));
        foreach (var file in files.OrderBy(f => At(Path.GetFileName(f)) is >= 0 and var i ? i : int.MaxValue))
            if (Sample(file) is { } sample)
            {
                if (At(Path.GetFileName(file)) is >= 0 and var i)
                    sample.Name = new() { Ja = index[i].Ja, En = index[i].En };
                yield return sample;
            }
    }

    /// <summary>一覧の1つ。読めないファイルは null。</summary>
    private static Sample? Sample(string path)
    {
        try
        {
            var part = SceneSerializer.DeserializeGroup(File.ReadAllText(path));
            var root = part.Nodes[part.Roots[0]];
            return new() { Name = new() { Ja = root.Name, En = root.Name }, Path = path, Structure = root is SceneGroup { Structure: not null } };
        }
        catch (Exception e) when (e is SceneFormatException or IOException or UnauthorizedAccessException)
        {
            return null;
        }
    }

    private static Text Also(Text? first, string ja, string en) => first is null ? new() { Ja = ja, En = en } : new() { Ja = $"{first.Ja}。{ja}", En = $"{first.En}. {en}" };

    private static Text? Changed(IReadOnlyList<string> meshes) => meshes.Count == 0 ? null
        : new() { Ja = $"保存した後に変更されたメッシュがあります: {string.Join(", ", meshes)}", En = $"Meshes changed since the file was saved: {string.Join(", ", meshes)}" };

    /// <summary>どのシーンからも使うグループやメッシュを置くフォルダ。無ければ作る。</summary>
    private string PartsFolder()
    {
        var documents = Environment.GetFolderPath(Environment.SpecialFolder.MyDocuments);
        var folder = configuration["parts"] is { Length: > 0 } chosen ? Path.GetFullPath(chosen)
            : Path.Combine(documents.Length > 0 ? documents : Environment.GetFolderPath(Environment.SpecialFolder.UserProfile), "UniPhys", "parts");
        try
        {
            Directory.CreateDirectory(folder);
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException)
        {
            // 作れない時は、一覧を出す所で「開けません」と伝える。
        }
        return folder;
    }

    public override Task<FileList> ListFiles(ListFilesRequest request, ServerCallContext context)
    {
        var directory = request.Parts ? PartsFolder() : request.Samples && configuration["folder"] is { Length: > 0 } shipped ? Path.GetFullPath(shipped)
            : request.Directory.Length > 0 ? Path.TrimEndingDirectorySeparator(Path.GetFullPath(request.Directory))
            : engine.State.Path is { } current && Path.GetDirectoryName(current) is { } own && Directory.Exists(own) ? own
            : configuration["folder"] is { Length: > 0 } folder && Directory.Exists(folder) ? Path.GetFullPath(folder)
            : Environment.GetFolderPath(Environment.SpecialFolder.UserProfile);
        var list = new FileList { Directory = directory, Parent = Path.GetDirectoryName(directory) ?? "" };
        try
        {
            var info = new DirectoryInfo(directory);
            var catalog = Catalog.Read(directory);
            // 見本の一覧には、開ける物が無いフォルダ（部品や画像の置き場）を出さない。
            list.Entries.Add(info.EnumerateDirectories().Where(d => !d.Name.StartsWith('.') && !d.Attributes.HasFlag(FileAttributes.Hidden))
                .Where(d => !request.Samples || d.EnumerateFiles("*", SearchOption.AllDirectories).Any(f => request.Extensions.Any(x => f.Name.EndsWith(x, StringComparison.OrdinalIgnoreCase))))
                .OrderBy(d => d.Name, StringComparer.CurrentCultureIgnoreCase)
                .Select(d => catalog.Describe(new FileEntry { Name = d.Name, Path = d.FullName, IsDirectory = true })));
            // index.json に書いた順に並べ、書いていない物は後ろに名前の順で並べる。
            list.Entries.Add(info.EnumerateFiles().Where(f => request.Extensions.Any(x => f.Name.EndsWith(x, StringComparison.OrdinalIgnoreCase)))
                .OrderBy(f => catalog.Order(f.Name)).ThenBy(f => f.Name, StringComparer.CurrentCultureIgnoreCase)
                .Select(f => catalog.Describe(new FileEntry { Name = f.Name, Path = f.FullName })));
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException)
        {
            list.Error = new() { Ja = "フォルダを開けません", En = "Cannot open the folder" };
        }
        return Task.FromResult(list);
    }
}

public sealed class SimulationApi(Engine engine) : SimulationService.SimulationServiceBase
{
    public override Task MeasureDetail(DetailRequest request, IServerStreamWriter<DetailReport> responseStream, ServerCallContext context) =>
        DetailMeasurement.Run(engine, request, responseStream, context.CancellationToken);

    public override async Task<Result> Control(ControlRequest request, ServerCallContext context)
    {
        // 学んだ動きを持つ体があるシーンは、再生すると、体が自分で動く。一時停止やリセットで終わる。
        if (request.Action == ControlRequest.Types.Action.Play
            && await engine.Invoke(e => e.View.EditingUnit || e.Recording || e.Session.Scene.Nodes.Values.All(n => n.Skill is null) ? null : e.Session.Scene) is { } skilled)
            return await Move(skilled);
        if (request.Action is ControlRequest.Types.Action.Pause or ControlRequest.Types.Action.Reset or ControlRequest.Types.Action.Step
            && await engine.Invoke(e => e.Recording ? null : e.TakeAutonomy()) is { } moving)
        {
            moving.Dispose();
            engine.Redraw();
        }
        return await engine.Invoke(e => Simulate(e, request));
    }

    private async Task<Result> Move(Scene scene)
    {
        if (engine.Autonomy is { Error.Length: 0 })
            return new();
        try
        {
            engine.Meshes.LoadAll(scene);
            var run = await Task.Run(() => new PolicyRun(engine.Devices, scene, engine.Meshes.Find, engine.Redraw));
            var before = await engine.Invoke(e =>
            {
                e.Session.Reset();
                if (engine.Learning is { } watched)
                    watched.Watching = false;
                return e.SetAutonomy(run);
            });
            before?.Dispose();
            return new();
        }
        // 書いたコードは CPU でも動くので、どんな失敗も、理由を画面に返す。
        catch (Exception e) when (e is not OperationCanceledException)
        {
            return Mapping.Invalid(new($"学んだ動きで動かせません: {e.Message}", $"Cannot move with the learned behavior: {e.Message}"));
        }
    }

    private static Result Simulate(Engine.EngineEditor e, ControlRequest request)
    {
        if (e.Recording)
            return SceneApi.Recording;
        e.EndDrag();
        ValidationError? error = null;
        switch (request.Action)
        {
            case ControlRequest.Types.Action.Play: error = e.Session.Play(); break;
            case ControlRequest.Types.Action.Pause: e.Session.Pause(); break;
            case ControlRequest.Types.Action.Step: error = e.Session.StepOnce(); break;
            case ControlRequest.Types.Action.Reset: e.Session.Reset(); break;
            case ControlRequest.Types.Action.TimeScale: e.Session.SetTimeScale(request.TimeScale); break;
        }
        return error is null ? new Result() : new EditOutcome(EditStatus.Invalid, error).ToProto();
    }

    /// <summary>車の運転などの操作。物の配置を変えないので、録画中でも受け付ける。</summary>
    public override Task<Result> Operate(OperateRequest request, ServerCallContext context)
    {
        if (!double.IsFinite(request.Drive) || !double.IsFinite(request.Steer) || !double.IsFinite(request.Brake) || !double.IsFinite(request.Lift))
            throw new ArgumentException("操作の値が正しくありません");
        return engine.Invoke(e =>
        {
            // 操作は、選んでいる物のあるグループだけに効く。何も選んでいなければ、どのグループにも効かない。
            var chosen = e.View.Selection is { } id && e.Session.Scene.Nodes.ContainsKey(id) ? e.Session.Scene.TopGroup(id) : null;
            var controls = new UniPhys.Core.Controls(request.Drive, request.Steer, request.Brake, chosen ?? Guid.Empty) { Lift = request.Lift };
            e.Session.Operate(controls);
            OperationPad.Steer(engine, e.Session.Scene, e.View.Selection, controls.Clamped(), UniPhys.Rendering.Camera.Of(engine.Autonomy?.Placed is { } moving ? moving with { View = e.Session.Scene.View } : e.Session.Scene));
            return new Result();
        });
    }
}

public sealed class ViewApi(Engine engine) : ViewService.ViewServiceBase
{
    private static Result Ignored => new() { Status = P.Status.Ignored };

    /// <summary>追っている時は、表示でずらす分を、覚える注視点から引いておく。</summary>
    private static FreeCamera Unfollowed(FreeCamera camera, Vector3D by) => camera with { Target = camera.Target - by };

    public override Task<Result> SetView(ViewRequest r, ServerCallContext context)
    {
        if (r.HasFps || r.HasOccupancyLimit)
            engine.ConfigureRendering(r.HasFps ? r.Fps : null, r.HasOccupancyLimit ? r.OccupancyLimit : null);
        return engine.Invoke(e =>
        {
            var view = e.Session.Scene.View;
            if (r.HasActiveCamera) view = view with { ActiveCamera = Mapping.ParseOptionalId(r.ActiveCamera) };
            if (r.HasShowGrid) view = view with { ShowGrid = r.ShowGrid };
            if (r.HasFollow) view = view with { Follow = r.Follow, FollowTarget = r.Follow ? e.View.Selection : null };
            if (r.HasShowAxes) view = view with { ShowAxes = r.ShowAxes };
            if (r.HasAmbientLight) view = view with { AmbientLight = r.AmbientLight };
            if (r.HasIndirectLight) view = view with { IndirectLight = r.IndirectLight };
            if (r.HeatRange is { } range)
            {
                if (!(range.Low >= 0 && range.High >= range.Low && double.IsFinite(range.High)))
                    return new EditOutcome(EditStatus.Invalid, new(null, null, new("上の端は、下の端より高い温度にしてください", "The upper end must be hotter than the lower end"))).ToProto();
                view = view with { HeatRange = range.High > range.Low ? (range.Low, range.High) : null };
            }
            if (r.HasGlow)
            {
                if (r.Glow != 0 && !ViewSettings.CanGlow(r.Glow))
                    return new EditOutcome(EditStatus.Invalid, new(null, null, new("最も明るく写す温度は、300 K から 100000 K までにしてください", "The temperature shown brightest must be from 300 K to 100000 K"))).ToProto();
                view = view with { Glow = r.Glow > 0 ? r.Glow : null };
            }
            if (r.HasShowHeat) view = view with { ShowHeat = r.ShowHeat };
            if (r.HasDenoise) view = view with { Denoise = r.Denoise };
            if (r.HasAutoExposure) view = view with { AutoExposure = r.AutoExposure };
            if (r.HasExposureStops)
            {
                if (!ViewSettings.CanExpose(r.ExposureStops))
                    return new EditOutcome(EditStatus.Invalid, new(null, null, new("露出の補正は、−16 段から 16 段までにしてください", "The exposure compensation must be from −16 to 16 stops"))).ToProto();
                view = view with { ExposureStops = r.ExposureStops };
            }
            if (r.HasSurroundings)
            {
                var around = (Core.Surroundings)r.Surroundings;
                if (!Enum.IsDefined(around))
                    return new EditOutcome(EditStatus.Invalid, new(null, null, new("周りの光の種類が正しくありません", "Unknown surroundings"))).ToProto();
                if (around != view.Surroundings)
                    view = view with
                    {
                        Surroundings = around, SurroundingsLux = around == Core.Surroundings.Sky ? ViewSettings.ChosenSkyLux : ViewSettings.RoomLux,
                        ClearLux = around == Core.Surroundings.Clear ? ViewSettings.ChosenSkyLux : view.ClearLux,
                    };
            }
            if (r.HasSunElevation)
            {
                if (!ViewSettings.CanRaise(r.SunElevation))
                    return new EditOutcome(EditStatus.Invalid, new(null, null, new("太陽の高さは、0° から 90° までにしてください", "The height of the sun must be from 0° to 90°"))).ToProto();
                view = view with { SunElevation = r.SunElevation };
            }
            if (r.HasSunAzimuth)
            {
                if (!ViewSettings.CanTurn(r.SunAzimuth))
                    return new EditOutcome(EditStatus.Invalid, new(null, null, new("太陽の向きは、−720° から 720° までにしてください", "The direction of the sun must be from −720° to 720°"))).ToProto();
                view = view with { SunAzimuth = r.SunAzimuth };
            }
            if (r.HasTurbidity)
            {
                if (!ViewSettings.CanCloud(r.Turbidity))
                    return new EditOutcome(EditStatus.Invalid, new(null, null, new("空気の濁りは、2 から 8 までにしてください", "The turbidity must be from 2 to 8"))).ToProto();
                view = view with { Turbidity = r.Turbidity };
            }
            if (r.HasSurroundingsImage)
            {
                if (!Rendering.Skies.Images().Contains(r.SurroundingsImage))
                    return new EditOutcome(EditStatus.Invalid, new(null, null, new("その画像はありません", "There is no such image"))).ToProto();
                view = view with { SurroundingsImage = r.SurroundingsImage };
            }
            if (r.HasSurroundingsTurn)
            {
                if (!ViewSettings.CanTurn(r.SurroundingsTurn))
                    return new EditOutcome(EditStatus.Invalid, new(null, null, new("画像の向きは、−720° から 720° までにしてください", "The turn of the image must be from −720° to 720°"))).ToProto();
                view = view with { SurroundingsTurn = r.SurroundingsTurn };
            }
            if (r.HasSurroundingsLux)
            {
                if (!ViewSettings.CanSurround(r.SurroundingsLux))
                    return new EditOutcome(EditStatus.Invalid, new(null, null, new("周りの光の明るさは、0 lx から 200000 lx までにしてください", "The brightness of the surroundings must be from 0 lx to 200000 lx"))).ToProto();
                view = view.Surroundings == Core.Surroundings.Clear ? view with { ClearLux = r.SurroundingsLux } : view with { SurroundingsLux = r.SurroundingsLux };
            }
            if (r.HasShowTrail) view = view with { ShowTrail = r.ShowTrail };
            if (r.HasLightSpeed)
            {
                if (r.LightSpeed != 0 && !(r.LightSpeed >= 1 && r.LightSpeed < Spacetime.LightSpeed))
                    return new EditOutcome(EditStatus.Invalid, new(null, null, new("光の速さは、1 m/s 以上で、実際の値より小さくしてください", "The speed of light must be at least 1 m/s and below the real value"))).ToProto();
                view = view with { LightSpeed = r.LightSpeed > 0 ? r.LightSpeed : null };
            }
            if (r.HasViewTime)
            {
                // 過去を見る間は、再生を止める。
                if (r.ViewTime >= 0 && e.Session.State == RunState.Running)
                    e.Session.Pause();
                // 時刻を指定したら、見返すのはやめる。
                e.Replay(false);
                e.ViewTime(r.ViewTime >= 0 ? r.ViewTime : null);
            }
            if (r.HasReplay)
                e.Replay(r.Replay);
            e.Session.SetView(view);
            if (r.HasSelection)
                e.View = e.View with { Selection = Mapping.ParseOptionalId(r.Selection), AlsoSelected = [.. r.AlsoSelected.Select(Mapping.ParseId)] };
            if (r.HasEditingStructure)
                e.View = e.View with { EditingStructure = Mapping.ParseOptionalId(r.EditingStructure) };
            if (r.HasGizmo)
                e.View = e.View with { GizmoMode = (GizmoMode)r.Gizmo };
            if (r.HasSnap)
                e.View = e.View with { Snap = double.IsFinite(r.Snap) ? Math.Clamp(r.Snap, 0, 1000) : 0 };
            if (r.HasWidth && r.HasHeight)
                e.View = e.View with { Width = Math.Clamp(r.Width, 16, 7680), Height = Math.Clamp(r.Height, 16, 7680) };
            return new Result();
        });
    }

    public override Task<Result> MoveCamera(CameraInput input, ServerCallContext context) => engine.Invoke(e =>
    {
        if (input.Kind == CameraInput.Types.Kind.Home)
        {
            e.RestoreView();
            return new Result();
        }
        var view = e.Session.Scene.View;
        if (view.ActiveCamera is not null || !double.IsFinite(input.Dx) || !double.IsFinite(input.Dy))
            return Ignored;
        var side = Math.Min(e.View.Width, e.View.Height);
        var camera = input.Kind switch
        {
            CameraInput.Types.Kind.Orbit => FreeCameraControl.Orbit(view.FreeCamera, input.Dx, input.Dy, side),
            CameraInput.Types.Kind.Pan => FreeCameraControl.Pan(view.FreeCamera, input.Dx, input.Dy, side),
            CameraInput.Types.Kind.Fit => e.View.Selection is { } chosen && e.View.Shown.Nodes.ContainsKey(chosen) ? Unfollowed(FreeCameraControl.Fit(view.FreeCamera, e.View.Shown, chosen), CameraFollow.Offset(e.Session.Scene, e.View.Shown, chosen)) : view.FreeCamera,
                CameraInput.Types.Kind.Walk => FreeCameraControl.Walk(view.FreeCamera, input.Dx, input.Dy, side),
            _ => FreeCameraControl.Zoom(view.FreeCamera, input.Dx),
        };
        e.Session.SetView(view with { FreeCamera = camera });
        return new Result();
    });

    public override async Task<Result> Pick(PickRequest request, ServerCallContext context)
    {
        var (id, expired) = await engine.PickAsync(request.Frame, request.X, request.Y);
        if (expired)
            return Ignored;
        // Structure の中の物を押すと、Structure が選ばれる。編集画面では、開いている Structure の中を選ぶ。
        await engine.Invoke(e =>
        {
            if (id is { } picked && e.Session.Scene.Nodes.ContainsKey(picked))
                id = Structures.SelectionFor(e.Session.Scene, picked, e.View.EditingStructure);
            return e.View = e.View with { Selection = id, AlsoSelected = [] };
        });
        return new() { Node = id.ToProto(), Point = engine.PointAt(request.Frame, request.X, request.Y, id)?.ToProto() };
    }

    public override async Task<Result> PickArea(PickAreaRequest request, ServerCallContext context)
    {
        if (engine.PickArea(request.Frame, request.X, request.Y, request.X2, request.Y2) is not { } picked)
            return Ignored;
        // クリックと同じく、Structure の中の物は、Structure として選ぶ。
        var ids = await engine.Invoke(e => picked.Where(e.Session.Scene.Nodes.ContainsKey).Select(id => Structures.SelectionFor(e.Session.Scene, id, e.View.EditingStructure)).Distinct().ToList());
        return new() { Nodes = { ids.Select(i => i.ToString()) } };
    }

    public override Task<Result> DragGizmo(GizmoInput input, ServerCallContext context) => engine.Invoke(e =>
    {
        switch (input.Phase)
        {
            case GizmoInput.Types.Phase.Begin:
                return e.BeginDrag(input.Frame, input.X, input.Y)?.ToProto() ?? Ignored;
            case GizmoInput.Types.Phase.Move:
                return e.ContinueDrag(input.X, input.Y)?.ToProto() ?? Ignored;
            case GizmoInput.Types.Phase.Cancel:
                e.CancelDrag();
                return new();
            default:
                e.EndDrag();
                return new();
        }
    });
}

public sealed class StreamApi(Engine engine, ComputeDevices devices, MediumNeeds needs, IHostApplicationLifetime lifetime) : StreamService.StreamServiceBase
{
    public override async Task Frames(Empty request, IServerStreamWriter<Frame> stream, ServerCallContext context)
    {
        using var stop = CancellationTokenSource.CreateLinkedTokenSource(context.CancellationToken, lifetime.ApplicationStopping);
        long number = 0;
        try
        {
            while (true)
            {
                // 送信が遅れた間のフレームは飛ばす。
                var f = await engine.WaitFrameAsync(number, stop.Token);
                number = f.Number;
                await stream.WriteAsync(new()
                {
                    Number = f.Number, Width = f.Width, Height = f.Height, Revision = f.Revision, Time = f.Time, Estimated = f.Estimated,
                    Image = Google.Protobuf.UnsafeByteOperations.UnsafeWrap(f.Jpeg),
                    Cameras = { f.Cameras.Select(c => new CameraPicture { Id = c.Camera.ToString(), Name = c.Name, Width = c.Image.Width, Height = c.Image.Height, Image = Google.Protobuf.UnsafeByteOperations.UnsafeWrap(c.Jpeg) }) },
                }, stop.Token);
            }
        }
        catch (OperationCanceledException) when (stop.IsCancellationRequested)
        {
        }
    }

    public override async Task Status(Empty request, IServerStreamWriter<StatusData> stream, ServerCallContext context)
    {
        using var stop = CancellationTokenSource.CreateLinkedTokenSource(context.CancellationToken, lifetime.ApplicationStopping);
        StatusData? last = null;
        try
        {
            while (true)
            {
                var status = Create();
                if (!status.Equals(last))
                    await stream.WriteAsync(last = status, stop.Token);
                await Task.Delay(100, stop.Token);
            }
        }
        catch (OperationCanceledException) when (stop.IsCancellationRequested)
        {
        }
    }

    private static CheckValue ToProto(CheckPoint p)
    {
        var value = new CheckValue();
        if (p.Computed is { } computed)
            value.Computed = computed;
        if (p.Expected is { } expected)
            value.Expected = expected;
        return value;
    }

    private StatusData Create()
    {
        var s = engine.State;
        var r = engine.Stats;
        var status = new StatusData
        {
            State = (RunStateData)s.Run, Revision = s.Revision, Time = s.Time, Step = s.Step, TimeStep = s.TimeStep, TimeScale = s.TimeScale, Dirty = s.Dirty,
            HistoryStart = s.History.Start, HistoryEnd = s.History.End, EditingStructure = s.EditingStructure.ToProto(), Selection = s.Selection.ToProto(), Gizmo = (GizmoKind)s.GizmoMode, Snap = s.Snap, StepsPerSecond = s.StepsPerSecond, CanUndo = s.CanUndo, CanRedo = s.CanRedo,
            Fps = r.Fps, ComputeTime = r.Compute, TransferTime = r.Transfer, EncodeTime = r.Encode, ActualFps = r.ActualFps, Occupancy = r.Occupancy, OccupancyLimit = r.Limit, Overloaded = r.Overloaded,
            PhysicsDevice = devices.DeviceFor(DeviceRole.Physics).Name, RenderingDevice = devices.DeviceFor(DeviceRole.Rendering).Name,
            Controls = new() { Drive = s.Controls.Drive, Steer = s.Controls.Steer, Brake = s.Controls.Brake },
            ObjectCount = s.Scene.Nodes.Values.Count(n => n is SceneObject),
        };
        if (needs.Of(s.Scene) is { } need)
            status.MediumNeed = need.ToProto();
        status.PadKeys.AddRange(OperationPad.Keys(engine, s.Scene, s.Selection, s.Controls));
        status.Pad = status.PadKeys.Count > 0;
        if (s.Trail is { } trail)
            status.Trail = new() { Tick = trail.Tick, Spacing = trail.Spacing, Error = trail.Error };
        if (engine.RenderNotice is { } notice)
            (status.RenderNotice, status.RenderFailed) = (new() { Ja = notice.Ja, En = notice.En }, notice.Failed);
        status.Replaying = s.Replaying;
        if (s.ViewTime is { } viewed)
            status.ViewTime = viewed;
        var run = engine.Learning;
        var progress = run?.Progress ?? new();
        var autonomy = engine.Autonomy;
        // 学んだ動きで動かしている間の確かめは、その計算の値と時刻を出す。
        if (autonomy?.Checks is { Points.Count: > 0 } measured)
        {
            status.Physics ??= new() { EnergyUnit = Units.Display(Dimension.Energy).ToProto() };
            status.Physics.Checks.Clear();
            status.Physics.Checks.Add(measured.Points.Select(ToProto));
            status.Time = measured.Time;
        }
        status.Learning = new()
        {
            Recorded = engine.Learning?.Recorded ?? false, Autonomous = autonomy is not null, AutonomyError = autonomy?.Error ?? "",
            Editing = s.EditingUnit, Running = run is not null && progress.Error.Length == 0, Watching = run?.Watching == true,
            Rounds = progress.Rounds, Reward = progress.Reward, Ratio = progress.Ratio, Units = run?.Units ?? 0,
            Error = progress.Error.Length > 0 ? progress.Error : engine.Plan?.Error ?? "", Plan = engine.Plan?.Status ?? "", Inherited = run?.Inherited ?? "",
        };
        foreach (var c in (autonomy?.Commands ?? (run?.Watching == true ? run.Commands : null))?.States ?? [])
            status.Learning.Commands.Add(new CommandData
            {
                Owner = c.Owner, Name = c.Spec.Name, Kind = (int)c.Spec.Kind, Low = { c.Spec.Low.X, c.Spec.Low.Y, c.Spec.Low.Z },
                High = { c.Spec.High.X, c.Spec.High.Y, c.Spec.High.Z }, Value = { c.Value.X, c.Value.Y, c.Value.Z },
            });
        if (autonomy?.Check is { } check)
            status.Learning.Check = new() { Time = check.Time, Fluid = check.Fluid, Formula = check.Formula, Apart = check.Apart, Turn = check.Turn };
        if (s.Selection is { } id && s.Scene.Nodes.ContainsKey(id))
        {
            var pose = s.Shown.WorldPose(id);
            // 値がまだ無い時も項目は送り、再生の前後で行の数が変わらないようにする。
            void Item(string ja, string en, Dimension dimension, params double[] values) => status.SelectionState.Add(
                new StateItem { Name = new() { Ja = ja, En = en }, Values = { values }, Unit = Units.Display(dimension).ToProto() });
            void Vector(string ja, string en, Dimension dimension, Vector3D? v) => Item(ja, en, dimension, v is { } a ? [a.X, a.Y, a.Z] : []);
            void Number(string ja, string en, Dimension dimension, double? v) => Item(ja, en, dimension, v is { } a ? [a] : []);
            Vector("位置（ワールド）", "Position (world)", Dimension.Length, pose.Position);
            Vector("回転（ワールド）", "Rotation (world)", Dimension.Angle, pose.Rotation.ToEuler());
            var body = s.World?.Bodies.GetValueOrDefault(id);
            var moves = s.Scene.Nodes[id] is SceneGroup { Unified: true } || (s.Scene.Nodes[id] as SceneObject) is { } o && o.Trait(TraitKeys.Shape) is not null && o.Trait(TraitKeys.Dynamics) is not null && o.Trait(TraitKeys.Electromagnetism)?.Text("role") is not ("particle" or "antenna");
            if (moves)
            {
                Vector("重心（ワールド）", "Center of mass (world)", Dimension.Length, s.World is { } now ? Trail.CenterOf(s.Scene, now, id) : null);
                Vector("速度", "Velocity", Dimension.Velocity, body?.Velocity);
                Vector("角速度", "Angular velocity", Dimension.AngularVelocity, body?.AngularVelocity);
                Number("質量", "Mass", Dimension.Mass, body?.Mass);
                Number("運動エネルギー", "Kinetic energy", Dimension.Energy, body?.KineticEnergy);
                Number("弾性エネルギー", "Elastic energy", Dimension.Energy, body?.ElasticEnergy);
                if ((s.Scene.Nodes[id] as SceneObject)?.Trait(TraitKeys.Heat) is not null)
                {
                    Number("平均の温度", "Mean temperature", Dimension.Temperature, body?.Temperature?.Mean);
                    Number("最高の温度", "Highest temperature", Dimension.Temperature, body?.Temperature?.Highest);
                    var warm = ((SceneObject)s.Scene.Nodes[id]).Trait(TraitKeys.Heat)!;
                    if (warm.Real("linearExpansion") > 0)
                    {
                        Number("熱による変形（最大）", "Thermal deformation (largest)", Dimension.Length, body?.Strain?.Move);
                        Number("熱による応力（最大）", "Thermal stress (largest)", Dimension.Stress, body?.Strain?.Stress);
                    }
                    if (warm.Real("latent") > 0)
                        Number("融けた割合", "Melted share", Dimension.None, body?.Melted);
                }
                if ((s.Scene.Nodes[id] as SceneObject)?.Trait(TraitKeys.Electromagnetism)?.Text("role") == "coil")
                {
                    Number("電流", "Current", Dimension.Current, body?.Circuit?.Current);
                    Number("磁場の変化で生まれた電圧", "Induced voltage", Dimension.Voltage, body?.Circuit?.Voltage);
                }
            }
            if ((s.Scene.Nodes[id] as SceneObject)?.Trait(TraitKeys.Joint) is { } joint)
            {
                var slides = joint.Text("kind") == "slide";
                Number(slides ? "動いた距離" : joint.Text("kind") == "ball" ? "軸の傾き" : "回った角度", slides ? "Distance moved" : joint.Text("kind") == "ball" ? "Tilt of the axis" : "Angle turned", slides ? Dimension.Length : Dimension.Angle, body?.Joint?.Value);
                if (joint.Text("kind") != "ball")
                {
                    Number(slides ? "動く速さ" : "回る速さ", slides ? "Speed" : "Turning speed", slides ? Dimension.Velocity : Dimension.AngularVelocity, body?.Joint?.Speed);
                    Number(slides ? "モーターの力" : "モーターのトルク", slides ? "Motor force" : "Motor torque", slides ? Dimension.Force : Dimension.Torque, body?.Joint?.Effort);
                }
                Number("関節にかかる力", "Force on the joint", Dimension.Force, body?.Joint?.Force);
                Number("関節をひねる力", "Twist on the joint", Dimension.Torque, body?.Joint?.Torque);
            }
            if ((s.Scene.Nodes[id] as SceneObject)?.Trait(TraitKeys.Gas) is not null)
            {
                Number("圧力", "Pressure", Dimension.Pressure, body?.Gas?.Pressure);
                Number("温度", "Temperature", Dimension.Temperature, body?.Temperature?.Mean);
                Number("体積", "Volume", Dimension.Volume, body?.Gas?.Volume);
            }
            if ((s.Scene.Nodes[id] as SceneObject)?.Trait(TraitKeys.Electromagnetism)?.Text("role") == "particle")
            {
                Vector("速度", "Velocity", Dimension.Velocity, body?.Velocity);
                Number("速さ", "Speed", Dimension.Velocity, body?.Velocity.Length);
                Number("運動エネルギー", "Kinetic energy", Dimension.Energy, body?.KineticEnergy);
                Number("その場所の磁場", "Magnetic field there", Dimension.MagneticField, body?.Magnetic);
            }
            if ((s.Scene.Nodes[id] as SceneObject)?.Trait(TraitKeys.Electromagnetism)?.Text("role") == "antenna")
                Number("送り出す電力（全アンテナの合計）", "Radiated power (all antennas)", Dimension.Power, body?.Radiated);
            if ((s.Scene.Nodes[id] as SceneObject)?.Trait(TraitKeys.FieldSlice) is { } section)
                Number("最も濃い色の強さ", "Strength of the full color", section.Text("quantity") == "electric" ? Dimension.ElectricField : Dimension.MagneticField, s.World?.Surfaces.GetValueOrDefault(id)?.Slice?.Full);
        }
        if (s.World is { Total: var t } world)
        {
            status.Physics = new()
            {
                KineticEnergy = t.KineticEnergy, ElasticEnergy = t.ElasticEnergy, EnergyUnit = Units.Display(Dimension.Energy).ToProto(),
                MassError = t.MassError, MomentumError = t.MomentumError, AngularMomentumError = t.AngularMomentumError, EnergyError = t.EnergyError, PotentialEnergy = t.PotentialEnergy, Heat = t.Heat, TotalEnergy = t.TotalEnergy, Cells = t.Cells, Particles = t.Particles,
                EnteredMass = t.Exchange.Mass, EnteredMomentum = t.Exchange.Momentum.ToProto(), EnteredEnergy = t.Exchange.Energy,
                ReceivedMomentum = t.Exchange.ReceivedMomentum.ToProto(), ReceivedAngular = t.Exchange.ReceivedAngular.ToProto(), ReceivedEnergy = t.Exchange.ReceivedEnergy,
            };
            status.Physics.Checks.Add(s.Checks.Select(ToProto));
            if (t.Temperature is { } kelvin)
                status.Physics.Temperature = kelvin;
            if (t.HighestTemperature is { } hottest)
                status.Physics.HighestTemperature = hottest;
            if (s.Scene.View.ShowHeat && world.Heat is { } heat)
            {
                var scale = new HeatScale { Low = heat.Range(s.Scene.View).Low, High = heat.Range(s.Scene.View).High };
                for (var k = 0; k <= 16; k++)
                    scale.Colors.Add(HeatColors.Of(k / 16f) is var c ? $"rgb({c.X * 255:0} {c.Y * 255:0} {c.Z * 255:0})" : "");
                status.Physics.HeatScale = scale;
            }
            if (t.Pressure is { } pressure)
                (status.Physics.Pressure, status.Physics.PressureUnit) = (pressure, Units.Display(Dimension.Pressure).ToProto());
            foreach (var a in world.Approximations)
            {
                var item = new ApproximationData { Target = a.Target.ToProto(), Limit = a.Limit.ToProto(), Basis = a.Basis.ToProto() };
                if (a is { Value: { } value, Bound: { } bound })
                    (item.Value, item.Bound) = (value, bound);
                status.Physics.Approximations.Add(item);
                if (a.Value >= a.Bound && a.Advice is { } advice)
                    status.Physics.Advice ??= advice.ToProto();
            }
        }
        // 式の水を使っている間は、「近似」タブに示す。
        if (run?.FormulaWater == true || autonomy?.Check is not null)
        {
            status.Physics ??= new();
            status.Physics.Approximations.Add(new ApproximationData
            {
                Target = new LocalizedText("学習の水（多数の世界）", "Water while learning (many worlds)").ToProto(),
                Limit = new LocalizedText("流れ、乱れ、水面の波が無い。付加質量は楕円体の式で、薄い板は3〜4割大きく出る。力は1刻み遅れる", "No flow, wake or surface waves; added mass uses the ellipsoid formula (thin plates 30-40% high) and lags one step").ToProto(),
                Basis = new LocalizedText("浮力、速さの2乗の抵抗（係数 1）、こすれ（0.01）、向きによる付加質量（楕円体の理論値）の式", "Formulas for buoyancy, quadratic drag (coefficient 1), skin friction (0.01) and direction-dependent added mass (ellipsoid theory)").ToProto(),
            });
        }
        // 学んだ動きを実際の流体で確かめている間は、流体の計算の側の誤差も示す。
        if (autonomy?.Check is not null)
        {
            status.Physics!.Approximations.Add(new ApproximationData
            {
                Target = new LocalizedText("水と同じ重さの体の姿勢（流体の計算）", "Attitude of neutrally buoyant bodies (fluid solver)").ToProto(),
                Limit = new LocalizedText("動かさなくても、少しずつ傾くことがある（泳ぐロボットの見本で約10秒に13度）", "They may slowly tilt even without actuation (about 13° in 10 s for the swimmer sample)").ToProto(),
                Basis = new LocalizedText("格子約2万での測定（2026-12-29）。浮力の中心と重心が重なる体は、わずかな誤差で回る", "Measured with about 20k cells (2026-12-29); with coincident centres of mass and buoyancy, small errors rotate the body").ToProto(),
            });
        }
        if (s.Output is { } output)
            status.Output = new() { Id = output.Id, Kind = (OutputKindData)output.Kind, Phase = (OutputPhaseData)output.Phase, Progress = output.Progress, Path = output.Path, Message = output.Message?.ToProto() };
        if (s.Halt is { } halt)
            status.Halt = halt.ToProto();
        return status;
    }
}

public sealed class DeviceApi(Engine engine, ComputeDevices devices, DeviceSettings settings) : DeviceService.DeviceServiceBase
{
    public override Task<DeviceList> GetDevices(Empty request, ServerCallContext context)
    {
        var list = new DeviceList();
        list.Devices.Add(devices.Devices.Select(d => new DeviceData { Id = d.Id, Name = d.Name, Kind = d.Kind.ToString(), MemoryBytes = d.MemoryBytes, Failure = d.Failure ?? "" }));
        list.Roles.Add(Enum.GetValues<DeviceRole>().Select(r => devices.DeviceFor(r).Id));
        return Task.FromResult(list);
    }

    public override Task<Result> AssignDevice(AssignRequest request, ServerCallContext context)
    {
        if (!Enum.IsDefined((DeviceRole)request.Role))
            throw new ArgumentOutOfRangeException(nameof(request));
        return engine.Invoke(e =>
        {
            if (e.Session.State != RunState.Stopped)
                return new Result { Status = P.Status.ResetRequired };
            if (!devices.Assign((DeviceRole)request.Role, request.Device))
                return Mapping.Invalid(new("このデバイスは使えません", "This device is not available"));
            settings.Save(devices);
            engine.SetRenderDevice(devices.DeviceFor(DeviceRole.Rendering).Id);
            return new();
        });
    }
}
