using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>シーンの「関節」の特性を、剛体のソルバの関節に直す。</summary>
public static class SceneJoints
{
    private static IEnumerable<SceneObject> Nodes(Scene scene) => scene.InTreeOrder().OfType<SceneObject>().Where(n => n.Trait(TraitKeys.Joint) is not null);

    /// <summary>関節を扱わない解き方をするシーンに関節があれば、黙って省かずに理由を伝える。</summary>
    /// <exception cref="WorldException">関節がある。</exception>
    public static void Refuse(Scene scene)
    {
        if (Nodes(scene).FirstOrDefault() is { } node)
            throw Fail(node, "を計算できません。関節は、光速に近い物体、軌道を回る天体、荷電粒子、アンテナのあるシーンではまだ使えません", "cannot be computed; joints cannot be combined with bodies near the speed of light, orbiting bodies, charged particles or antennas yet");
    }

    /// <summary>関節が指している物の ID。</summary>
    public static HashSet<Guid> Joined(Scene scene) => [.. Nodes(scene).SelectMany(n => new[] { n.Trait(TraitKeys.Joint)!.Reference("first"), n.Trait(TraitKeys.Joint)!.Reference("second") }).OfType<Guid>()];

    /// <param name="rigid">剛体の、物体の ID と、属する「一体」グループの ID。並びはソルバの番号と同じ。</param>
    /// <exception cref="WorldException">つなげない物を指している。</exception>
    public static (SceneObject Node, RigidJoint Joint)[] Read(Scene scene, IReadOnlyList<(Guid Id, Guid? Group)> rigid) => [.. Nodes(scene).Select(node =>
    {
        var trait = node.Trait(TraitKeys.Joint)!;
        var (first, second) = (Find("first"), Find("second"));
        if (first == RigidJoint.Space && second == RigidJoint.Space)
            throw Fail(node, "がつなぐ物を選んでください", "has no objects to join; select them in its Joint trait");
        if (first != RigidJoint.Space && second != RigidJoint.Space && (first == second || rigid[first].Group is { } same && same == rigid[second].Group))
            throw Fail(node, "は、同じ物、または同じ「一体」グループの中の物どうしをつないでいます。別の物を選んでください", "joins an object to itself or to a member of the same unified group; select another object");
        var pose = scene.WorldPose(node.Id);
        var kind = trait.Text("kind") switch { "hinge" => JointKind.Hinge, "ball" => JointKind.Ball, _ => JointKind.Slide };
        return (node, new RigidJoint(kind, first, second, pose.Position, pose.Rotation.Rotate(Vector3D.UnitZ))
        {
            Range = kind switch
            {
                JointKind.Hinge when trait.Text("turnRange") == "limited" => (trait.Real("low"), trait.Real("high")),
                JointKind.Ball when trait.Text("coneRange") == "limited" => (0, trait.Real("cone")),
                JointKind.Slide when trait.Text("shiftRange") == "limited" => (trait.Real("near"), trait.Real("far")),
                _ => null,
            },
            Motor = kind switch
            {
                JointKind.Hinge when trait.Text("turnMotor") == "on" => (trait.Real("speed"), trait.Real("torque")),
                JointKind.Slide when trait.Text("shiftMotor") == "on" => (trait.Real("shiftSpeed"), trait.Real("force")),
                _ => null,
            },
            Damping = trait.Real(kind == JointKind.Slide ? "shiftDamping" : "damping"),
            Collides = trait.Text("contact") == "collide",
        });

        int Find(string side)
        {
            if (trait.Reference(side) is not { } id)
                return RigidJoint.Space;
            var at = rigid.Index().Where(r => r.Item.Id == id || r.Item.Group == id).Select(r => r.Index).DefaultIfEmpty(-1).First();
            if (at >= 0)
                return at;
            var name = scene.Nodes[id].Name;
            throw scene.Nodes[id] switch
            {
                SceneGroup { Unified: false } => Fail(node, $"がつなぐグループ「{name}」は、「一体として扱う」にするか、中の物体を1つ選んでください", $"joins the group \"{name}\"; treat it as one body, or select an object in it"),
                SceneObject o when o.Trait(TraitKeys.Dynamics)?.Text("model") is "elastic" or "fluid" => Fail(node, $"がつなぐ「{name}」は、「変形」を「剛体」にしてください。関節は、まだ剛体だけをつなげます", $"joins \"{name}\"; set its deformation to Rigid, because joints connect rigid bodies only"),
                _ => Fail(node, $"がつなぐ「{name}」には、「形状」と「力学」の特性が必要です", $"joins \"{name}\", which needs the Shape and Dynamics traits"),
            };
        }
    })];

    internal static WorldException Fail(SceneObject node, string ja, string en) => new(new(node.Id, null, new($"「{node.Name}」{ja}", $"\"{node.Name}\" {en}")));
}
