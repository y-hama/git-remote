using System.Runtime.CompilerServices;
using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Learning;

namespace UniPhys.Backend;

/// <summary>
/// 周りの媒質が要る物が、何も無いシーンに置かれていないかを調べる。黙って落ちるだけにせず、画面で理由を知らせるため。
/// 調べるにはコードを組み立てる必要があるので、裏で行い、終わるまでは知らせない。
/// </summary>
public sealed class MediumNeeds(Engine engine, ComputeDevices devices)
{
    private readonly ConditionalWeakTable<string, Task<LocalizedText?>> found = [];

    public LocalizedText? Of(Scene scene)
    {
        if (scene.Medium.Kind != MediumKind.Vacuum)
            return null;
        foreach (var node in scene.InTreeOrder())
            if (node.Skill is { } skill && found.GetValue(skill.Policy, Find) is { IsCompletedSuccessfully: true, Result: { } why })
                return new($"{node.Name}: {why.Ja}", $"{node.Name}: {why.En}");
        return null;
    }

    // 使えないコードは、動かす時に理由が出るので、ここでは知らせない（失敗した Task は読まない）。
    private Task<LocalizedText?> Find(string policy) =>
        Task.Run(() => Skills.NeedsMedium(devices.AcceleratorFor(DeviceRole.Physics), policy, f => engine.Meshes.Find(f)?.Mesh));
}
