using UniPhys.Core;
using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Continuum;

/// <summary>シーンの「電磁気」の特性から、アンテナを作る。</summary>
internal static class SceneAntennas
{
    public static string? Role(SceneObject node) => node.Trait(TraitKeys.Electromagnetism)?.Text("role");

    /// <exception cref="WorldException">一緒に解けない物があるか、形や周波数がそろっていない。</exception>
    public static (SceneObject[] Nodes, WireAntenna[] Wires) Of(Scene scene)
    {
        var objects = scene.InTreeOrder().OfType<SceneObject>().ToArray();
        var nodes = objects.Where(n => Role(n) == "antenna").ToArray();
        foreach (var n in objects.Where(n => Role(n) is "magnet" or "coil" or "particle"))
            throw new WorldException(new(n.Id, "electromagnetism.role", new($"アンテナのあるシーンでは、磁石、コイル、荷電粒子を一緒に計算できません。「{n.Name}」を別のシーンに移してください", $"Magnets, coils and charged particles cannot share a scene with an antenna; move \"{n.Name}\" to another scene")));
        var frequency = Setting(nodes[0], "frequency");
        foreach (var n in nodes)
        {
            if (n.Trait(TraitKeys.Shape)?.Text("kind") != "cylinder")
                throw new WorldException(new(n.Id, null, new($"「{n.Name}」をアンテナにするには、形状を「円柱」にしてください", $"\"{n.Name}\" must be a cylinder to be an antenna")));
            if (Math.Abs(Setting(n, "frequency") / frequency - 1) > 1e-9)
                throw new WorldException(new(n.Id, "electromagnetism.frequency", new($"「{n.Name}」の周波数を、「{nodes[0].Name}」と同じにしてください", $"\"{n.Name}\" must have the same frequency as \"{nodes[0].Name}\"")));
        }
        return (nodes, [.. nodes.Select(n =>
        {
            var (pose, half) = (scene.WorldPose(n.Id), n.Trait(TraitKeys.Shape)!.Real("height") * n.Scale.Z / 2);
            return WireAntenna.Of(pose.Transform(new(0, 0, -half)), pose.Transform(new(0, 0, half)), Setting(n, "current"), Setting(n, "phase"), Electromagnetism.LightSpeed / frequency);
        })]);
    }

    private static double Setting(SceneObject node, string key) => node.Trait(TraitKeys.Electromagnetism)!.Real(key);

    /// <summary>どちらの解き方でも同じ近似。</summary>
    public static IEnumerable<Approximation> Approximations(Scene scene, WireAntenna[] wires)
    {
        yield return new(new("アンテナの電流", "Antenna currents"), new("細い導線を流れる定在波とみなす。跳ね返った電波や、隣のアンテナでは変わらない", "A standing wave on a thin wire, unchanged by reflections and neighbours"), new("アンテナの長さ ÷ 波長", "Antenna length ÷ wavelength"), wires.Max(w => 2 * w.Half / w.Wavelength), 1)
        {
            Advice = new("アンテナが波長より長いため、実際の電流は、ここで仮定した分布からずれます", "The antennas are longer than the wavelength, so real currents differ from the assumed ones"),
        };
        yield return new(new("物体の動き", "Motion of the bodies"), new("止まっているとみなす。電波が押す力も省く", "Held still; the push of the waves is neglected"), new("電波が横切る時間は、物体が動くよりはるかに短い", "Waves cross the scene far faster than bodies move"));
        if (scene.Nodes.Values.OfType<SceneObject>().Count(n => Role(n) is null && n.Trait(TraitKeys.Shape) is not null) is > 0 and var others)
            yield return new(new($"「電磁気」の特性が無い物体（{others}個）", $"Bodies without the Electromagnetism trait ({others})"), new("電波は素通りする", "Waves pass through them"), new("材質が分からない", "Their material is unknown"));
    }
}
