using UniPhys.Contracts;
using UniPhys.Core;
using UniPhys.Physics;
using P = UniPhys.Contracts;

namespace UniPhys.Backend;

/// <summary>API の型と内部の型の変換。</summary>
public static class Mapping
{
    public static Text ToProto(this LocalizedText t) => new() { Ja = t.Ja, En = t.En };
    public static Vec3 ToProto(this Vector3D v) => new() { X = v.X, Y = v.Y, Z = v.Z };
    public static Vector3D ToCore(this Vec3 v) => new(v.X, v.Y, v.Z);
    public static UnitData ToProto(this DisplayUnit u) => new() { Symbol = u.Symbol, SiPerUnit = u.SiPerUnit };
    public static string ToProto(this Guid? id) => id?.ToString() ?? "";

    /// <exception cref="FormatException">GUID でない。</exception>
    public static Guid ParseId(string id) => Guid.Parse(id);
    public static Guid? ParseOptionalId(string id) => id.Length == 0 ? null : Guid.Parse(id);

    public static Schema ToSchema()
    {
        var schema = new Schema { Length = Units.Display(Dimension.Length).ToProto(), Angle = Units.Display(Dimension.Angle).ToProto() };
        foreach (var t in SchemaCatalog.Traits)
        {
            var trait = new TraitSchema { Key = t.Key, Name = t.Name.ToProto(), IsPhysical = t.IsPhysical, EditableWhileRunning = t.EditableWhileRunning };
            foreach (var p in t.Properties)
            {
                var property = new PropertySchema
                {
                    Key = p.Key, Name = p.Name.ToProto(), Description = p.Description.ToProto(), RequiresReset = p.RequiresReset, EditableWhileRunning = p.EditableWhileRunning,
                    Unit = p.Shown.ToProto(),
                    Kind = p.Type switch
                    {
                        PropertyType.Real => PropertyKind.KindReal, PropertyType.Choice => PropertyKind.KindChoice,
                        PropertyType.Vector => PropertyKind.KindVector, PropertyType.Color => PropertyKind.KindColor,
                        PropertyType.Reference => PropertyKind.KindReference, PropertyType.Material => PropertyKind.KindMaterial,
                        _ => PropertyKind.KindFile,
                    },
                };
                if (p.Empty is { } empty) property.Empty = empty.ToProto();
                if (double.IsFinite(p.Min)) property.Min = p.Min;
                if (double.IsFinite(p.Max)) property.Max = p.Max;
                property.Options.Add(p.Options.Select(o => new Option { Key = o.Key, Name = o.Name.ToProto(), Needs = o.Needs ?? "", Excludes = { o.Excludes } }));
                if (p.VisibleWhen is { } condition)
                {
                    property.VisibleWhenKey = condition.Key;
                    property.VisibleWhenValues.Add(condition.Values);
                }
                trait.Properties.Add(property);
            }
            schema.Traits.Add(trait);
        }
        schema.Materials.Add(MaterialTables());
        return schema;
    }

    private static IEnumerable<MaterialInfo> MaterialTables()
    {
        var empty = Scene.Create();
        return Materials.BuiltIn.Select(m => new MaterialInfo
        {
            Key = m.Key,
            Values = { MaterialProperties.All.Select(p =>
            {
                var data = new MaterialValueData { Property = p.Key, Name = p.Name.ToProto(), Domain = (int)p.Domain, Unit = (p.Trait is { } t ? SchemaCatalog.Find(t)!.Find(p.Property!)!.Shown : Units.Display(p.Dimension)).ToProto() };
                if (Materials.Read(empty, m.Key, p.Key) is not { } reading)
                    return data;
                var entry = reading.Entry;
                (data.Value, data.Source, data.Url) = (ToProto(reading.Value), entry.Source.Title, entry.Source.Url);
                if (entry.Note is { } note) data.Note = note.ToProto();
                if (!entry.Table.IsEmpty) (data.LowTemperature, data.HighTemperature) = (entry.Table[0].Temperature, entry.Table[^1].Temperature);
                if (entry.Low is { } low) data.Low = low;
                if (entry.High is { } high) data.High = high;
                return data;
            }) },
        });
    }

    private static void AddMaterialStates(Scene scene, SceneObject node, Trait trait, TraitData data)
    {
        var material = Materials.Of(node);
        if (material.Length == 0)
            return;
        var temperature = Materials.TemperatureOf(node);
        foreach (var bound in MaterialProperties.All.Where(p => p.Trait == trait.Key))
        {
            var state = new MaterialState { State = 2 };
            if (Materials.Read(scene, material, bound.Key, temperature) is { } reading)
            {
                (state.State, state.Value, state.Source, state.Url) = (trait.Follows(bound.Property!) ? 0 : 1, ToProto(reading.Value), reading.Entry.Source.Title, reading.Entry.Source.Url);
                (state.OutOfRange, state.TemperatureDependent) = (reading.OutOfRange, !reading.Entry.Table.IsEmpty);
                if (reading.Entry.Note is { } note) state.Note = note.ToProto();
            }
            data.Material.Add(bound.Property!, state);
        }
    }

    public static SceneData ToProto(EngineState state, Func<string, Mesh?> meshes)
    {
        var scene = state.Scene;
        var data = new SceneData
        {
            Revision = state.Revision, ActiveCamera = scene.View.ActiveCamera.ToProto(),
            Operable = Controls.Fits(scene), ShowGrid = scene.View.ShowGrid, Follow = scene.View.Follow, ShowAxes = scene.View.ShowAxes, AmbientLight = scene.View.AmbientLight, IndirectLight = scene.View.IndirectLight, ShowHeat = scene.View.ShowHeat, ShowTrail = scene.View.ShowTrail, Denoise = scene.View.Denoise, AutoExposure = scene.View.AutoExposure, ExposureStops = scene.View.ExposureStops, Surroundings = (Contracts.Surroundings)scene.View.Surroundings, SurroundingsLux = scene.View.Surroundings == Core.Surroundings.Clear ? scene.View.ClearLux ?? Math.Round(scene.View.DaylightLux) : scene.View.SurroundingsLux, SunElevation = scene.View.SunElevation, SunAzimuth = scene.View.SunAzimuth, Turbidity = scene.View.Turbidity, SurroundingsImage = scene.View.SurroundingsImage, SurroundingsTurn = scene.View.SurroundingsTurn, SurroundingsImages = { Rendering.Skies.Images() }, LightSpeed = scene.View.LightSpeed ?? 0, Glow = scene.View.Glow ?? 0, HeatRange = scene.View.HeatRange is { } range ? new() { Low = range.Low, High = range.High } : null, Path = state.Path ?? "", Method = (Method)scene.Method, Detail = scene.Detail, Gravity = scene.Gravity.ToProto(),
            Medium = new()
            {
                Kind = (int)scene.Medium.Kind, Temperature = scene.Medium.Temperature, Pressure = scene.Medium.Pressure, Density = scene.Medium.Density,
                Viscosity = scene.Medium.Viscosity, Flow = scene.Medium.Flow.ToProto(), Roughness = scene.Medium.Roughness,
            },
        };
        data.Checks.Add(scene.Checks.Select(c => new CheckData { Name = c.Name, Target = c.Target.ToString(), Quantity = c.Quantity, Formula = c.Formula, Value = c.Value, Basis = (int)c.Basis, Source = c.Source, Window = c.Window, From = c.From, Until = c.Until }));
        data.CheckQuantities.Add(Checks.Quantities.Select(q => new CheckOption { Key = q.Key, Name = new LocalizedText(q.Ja, q.En).ToProto(), Unit = q.Unit }));
        data.CheckFormulas.Add(Checks.Formulas.Select(f => new CheckOption { Key = f.Key, Name = new LocalizedText(f.Ja, f.En).ToProto() }));
        foreach (var m in Materials.All(scene))
        {
            var material = new MaterialData { Key = m.Key, Name = m.Name.ToProto(), Density = m.Density, Young = m.Young, Poisson = m.Poisson, Custom = m.Custom };
            if (m.Friction is { } own) material.Friction = own;
            if (m.Static is { } still) material.StaticFriction = still;
            data.Materials.Add(material);
        }
        foreach (var (a, b) in Materials.Pairs(scene))
        {
            var (value, rest, origin) = Materials.Friction(scene, a, b);
            var pair = new FrictionData { A = a, B = b, Origin = (int)origin };
            if (value is { } coefficient) pair.Value = coefficient;
            if (rest is { } held) pair.Static = held;
            data.Frictions.Add(pair);
        }
        data.Meshes.Add(scene.Library.Select(p => p.Nodes[p.Roots[0]]).Select(n => new MeshData { Id = n.Id.ToString(), Name = n.Name, Code = n.Code }));
        foreach (var n in scene.InTreeOrder())
        {
            var node = new NodeData
            {
                Id = n.Id.ToString(), Name = n.Name, Code = n.Code, Parent = n.Parent.ToProto(),
                Position = n.Pose.Position.ToProto(), Euler = n.Pose.Rotation.ToEuler().ToProto(),
            };
            if (n is SceneObject eye && eye.Trait(TraitKeys.Camera) is not null)
                node.CameraLabel = scene.CameraLabel(n.Id);
            node.Skill = n.Skill?.Title ?? "";
            if (n is SceneObject shaped && SizeOf(shaped, meshes) is { } size)
                node.Size = size.ToProto();
            if (n is SceneGroup g)
            {
                (node.IsGroup, node.Unified) = (true, g.Unified);
                if (g.Structure is { } info)
                    node.Structure = ToProto(scene, g.Id, info);
            }
            if (n is SceneObject o)
            {
                node.Scale = o.Scale.ToProto();
                foreach (var t in o.Traits)
                {
                    var trait = new TraitData { Key = t.Key };
                    foreach (var (key, value) in t.Values)
                        trait.Values.Add(key, ToProto(value));
                    AddMaterialStates(scene, o, t, trait);
                    node.Traits.Add(trait);
                }
            }
            data.Nodes.Add(node);
        }
        return data;
    }

    private static StructureData ToProto(Scene scene, Guid structure, StructureInfo info)
    {
        var data = new StructureData();
        foreach (var p in info.Properties)
        {
            var values = Structures.Targets(scene, structure, p).Select(t => t.Trait(p.Trait)!.Values[p.Property]).ToList();
            data.Properties.Add(new StructurePropertyData
            {
                Id = p.Id.ToString(), Name = p.Name, Trait = p.Trait, Property = p.Property, All = p.All, Targets = { p.Targets.Select(t => t.ToString()) },
                Scaled = p.Scaled, Mixed = !p.Scaled && values.Distinct().Count() > 1,
                Value = p.Scaled ? new() { Real = p.Factor } : values.Count > 0 ? ToProto(values[0]) : null,
            });
        }
        data.Candidates.Add(Structures.Candidates(scene, structure).Select(c => new StructureCandidate { Trait = c.Trait, Property = c.Property, Count = c.Count }));
        return data;
    }

    private static Value ToProto(PropertyValue value) => value switch
    {
        PropertyValue.Real r => new() { Real = r.Value },
        PropertyValue.Text t => new() { Text = t.Value },
        PropertyValue.Vector v => new() { Vector = v.Value.ToProto() },
        PropertyValue.Reference r => new() { Reference = r.Value.ToProto() },
        _ => throw new ArgumentOutOfRangeException(nameof(value)),
    };

    private static PropertyValue ToCore(Value? value) => value?.KindCase switch
    {
        Value.KindOneofCase.Real => new PropertyValue.Real(value.Real),
        Value.KindOneofCase.Text => new PropertyValue.Text(value.Text),
        Value.KindOneofCase.Vector => new PropertyValue.Vector(value.Vector.ToCore()),
        Value.KindOneofCase.Reference => new PropertyValue.Reference(ParseOptionalId(value.Reference)),
        _ => throw new FormatException("値がありません"),
    };

    /// <summary>1つの指示を編集に直す。変換の一部だけの指定は、現在の値で補う。</summary>
    /// <summary>形の、自身の軸に沿った寸法。形が無ければ null。</summary>
    public static Vector3D? SizeOf(SceneObject node, Func<string, Mesh?> meshes) =>
        node.Trait(TraitKeys.Shape) is { } shape && (shape.Text("kind") != "mesh" || shape.Text("file").Length > 0) && BodyShape.Of(node, Pose.Identity, meshes) is { } body
            ? body.Max - body.Min : null;

    public static IEnumerable<SceneEdit> ToCore(EditItem item, Scene scene)
    {
        System.Collections.Immutable.ImmutableArray<Guid> Ids(IEnumerable<string> ids) => [.. ids.Select(ParseId)];
        switch (item.KindCase)
        {
            case EditItem.KindOneofCase.AddNode when item.AddNode is var a:
                yield return a.IsGroup
                    ? new SceneEdit.AddGroup(ParseId(a.Id), a.Name, ParseOptionalId(a.Parent))
                    : new SceneEdit.AddObject(ParseId(a.Id), a.Name, ParseOptionalId(a.Parent), [.. a.Traits]);
                break;
            case EditItem.KindOneofCase.Delete:
                yield return new SceneEdit.Delete(Ids(item.Delete.Ids));
                break;
            case EditItem.KindOneofCase.Duplicate:
                yield return new SceneEdit.Duplicate(Ids(item.Duplicate.Ids), Ids(item.Duplicate.Copies));
                break;
            case EditItem.KindOneofCase.Rename:
                yield return new SceneEdit.Rename(ParseId(item.Rename.Id), item.Rename.Name);
                break;
            case EditItem.KindOneofCase.SetCode:
                yield return new SceneEdit.SetCode(ParseId(item.SetCode.Id), item.SetCode.Name);
                break;
            case EditItem.KindOneofCase.RemoveMesh:
                foreach (var id in Ids(item.RemoveMesh.Ids))
                    yield return new SceneEdit.RemoveMesh(id);
                break;
            case EditItem.KindOneofCase.Move:
                yield return new SceneEdit.Move(Ids(item.Move.Ids), ParseOptionalId(item.Move.Parent), item.Move.Index);
                break;
            case EditItem.KindOneofCase.Group:
                yield return new SceneEdit.Group(ParseId(item.Group.Id), item.Group.Name, Ids(item.Group.Ids));
                break;
            case EditItem.KindOneofCase.SetMethod when Enum.IsDefined((ElasticMethod)item.SetMethod):
                yield return new SceneEdit.SetMethod((ElasticMethod)item.SetMethod);
                break;
            case EditItem.KindOneofCase.AddCheck when item.AddCheck is var c && Enum.IsDefined((CheckBasis)c.Basis):
                yield return new SceneEdit.AddCheck(new(c.Name, ParseId(c.Target), c.Quantity, c.Formula, c.Value, (CheckBasis)c.Basis, c.Source, c.Window, c.From, c.Until));
                break;
            case EditItem.KindOneofCase.RemoveCheck:
                yield return new SceneEdit.RemoveCheck(item.RemoveCheck);
                break;
            case EditItem.KindOneofCase.SetDetail:
                yield return new SceneEdit.SetDetail(item.SetDetail);
                break;
            case EditItem.KindOneofCase.SetMedium when item.SetMedium is var around:
                yield return new SceneEdit.SetMedium(new(Enum.IsDefined((MediumKind)around.Kind) ? (MediumKind)around.Kind : MediumKind.Vacuum)
                {
                    Temperature = around.Temperature, Pressure = around.Pressure, Density = around.Density, Viscosity = around.Viscosity,
                    Flow = around.Flow?.ToCore() ?? default, Roughness = around.Roughness,
                });
                break;
            case EditItem.KindOneofCase.SetGravity:
                yield return new SceneEdit.SetGravity(item.SetGravity.ToCore());
                break;
            case EditItem.KindOneofCase.SetMaterial when item.SetMaterial is var m:
                yield return new SceneEdit.SetMaterial(new(m.Key, new(m.Name?.Ja ?? "", m.Name?.Ja ?? ""), m.Density, m.Young, m.Poisson, m.HasFriction ? m.Friction : null) { Static = m.HasStaticFriction ? m.StaticFriction : null });
                break;
            case EditItem.KindOneofCase.RemoveMaterial:
                yield return new SceneEdit.RemoveMaterial(item.RemoveMaterial);
                break;
            case EditItem.KindOneofCase.SetFriction when item.SetFriction is var f:
                yield return new SceneEdit.SetFriction(f.A, f.B, f.HasValue ? f.Value : null, f.HasStatic ? f.Static : null);
                break;
            case EditItem.KindOneofCase.RemoveSkill:
                yield return new SceneEdit.SetSkill(ParseId(item.RemoveSkill), null);
                break;
            case EditItem.KindOneofCase.SetUnified:
                yield return new SceneEdit.SetUnified(ParseId(item.SetUnified.Id), item.SetUnified.Value);
                break;
            case EditItem.KindOneofCase.SetTransform when item.SetTransform is var t:
            {
                var id = ParseId(t.Id);
                if (t.Position is not null || t.Euler is not null)
                {
                    var pose = scene.Nodes.GetValueOrDefault(id)?.Pose ?? Pose.Identity;
                    yield return new SceneEdit.SetPose(id, new(t.Position?.ToCore() ?? pose.Position,
                        t.Euler is { } e ? QuaternionD.FromEuler(e.ToCore()) : pose.Rotation));
                }
                if (t.Scale is not null)
                    yield return new SceneEdit.SetScale(id, t.Scale.ToCore());
                break;
            }
            case EditItem.KindOneofCase.AddTrait:
                yield return new SceneEdit.AddTrait(ParseId(item.AddTrait.Id), item.AddTrait.Trait);
                break;
            case EditItem.KindOneofCase.RemoveTrait:
                yield return new SceneEdit.RemoveTrait(ParseId(item.RemoveTrait.Id), item.RemoveTrait.Trait);
                break;
            case EditItem.KindOneofCase.FollowMaterial when item.FollowMaterial is var p:
                yield return new SceneEdit.FollowMaterial(ParseId(p.Id), p.Trait, p.Property);
                break;
            case EditItem.KindOneofCase.SetProperty when item.SetProperty is var p:
                yield return new SceneEdit.SetProperty(ParseId(p.Id), p.Trait, p.Property, ToCore(p.Value));
                break;
            case EditItem.KindOneofCase.FixJoints when item.FixJoints is var f:
            {
                var joints = JointPoser.Touching(scene, Ids(f.Ids));
                if (joints.Count == 0)
                    throw new SceneEditException(new(null, null, new("選択オブジェクトに、関節がありません。先に関節でつないでください", "The selection has no joints. Join the objects first")));
                foreach (var joint in joints)
                    yield return new SceneEdit.SetProperty(joint, TraitKeys.Joint, "fix", new PropertyValue.Text(f.Value ? "on" : "off"));
                break;
            }
            case EditItem.KindOneofCase.SetStructure:
                yield return new SceneEdit.SetStructure(ParseId(item.SetStructure.Id), item.SetStructure.Value);
                break;
            case EditItem.KindOneofCase.AddStructureProperty when item.AddStructureProperty is var p:
                yield return new SceneEdit.AddStructureProperty(ParseId(p.Structure), ParseId(p.Id), p.Name, p.Trait, p.Property, Ids(p.Targets));
                break;
            case EditItem.KindOneofCase.RemoveStructureProperty when item.RemoveStructureProperty is var p:
                yield return new SceneEdit.RemoveStructureProperty(ParseId(p.Structure), ParseId(p.Id));
                break;
            case EditItem.KindOneofCase.RenameStructureProperty when item.RenameStructureProperty is var p:
                yield return new SceneEdit.RenameStructureProperty(ParseId(p.Structure), ParseId(p.Id), p.Name);
                break;
            case EditItem.KindOneofCase.SetStructureValue when item.SetStructureValue is var p:
                yield return new SceneEdit.SetStructureValue(ParseId(p.Structure), ParseId(p.Id), ToCore(p.Value));
                break;
            default:
                throw new FormatException("編集の内容がありません");
        }
    }

    public static Result ToProto(this EditOutcome outcome) => new()
    {
        Status = outcome.Status switch
        {
            EditStatus.Applied => P.Status.Applied, EditStatus.ResetRequired => P.Status.ResetRequired,
            EditStatus.Invalid => P.Status.Invalid, EditStatus.NotEditable => P.Status.NotEditable, _ => P.Status.Stale,
        },
        Message = outcome.Error?.Message.ToProto(), Node = outcome.Error?.Node.ToProto() ?? "", Property = outcome.Error?.Property ?? "",
    };

    public static Result Invalid(LocalizedText text, string property = "") => new() { Status = P.Status.Invalid, Message = text.ToProto(), Property = property };
}
