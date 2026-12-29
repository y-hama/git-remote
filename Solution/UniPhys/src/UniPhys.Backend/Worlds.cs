using ILGPU.Runtime;
using UniPhys.Core;
using UniPhys.Physics.Continuum;
using UniPhys.Physics.Validation;

namespace UniPhys.Backend;

/// <summary>シーンから、物理の計算を作る。</summary>
public static class Worlds
{
    /// <summary>シーンに合う解き方を選ぶ。</summary>
    /// <param name="detail">格子の細かさ。省くと、デバイスの能力に合わせた標準。違うデバイスの結果を比べる時は、同じ値を渡す。</param>
    public static IWorld Create(Scene scene, Accelerator physics, MeshStore meshes, WorldDetail? detail = null)
    {
        Mesh? Find(string path) => meshes.Find(path)?.Mesh;
        if (AntennaWorld.Fits(scene) || RadioWorld.Fits(scene) || ChargeWorld.Fits(scene))
        {
            SceneJoints.Refuse(scene);
            if (scene.Nodes.Values.OfType<SceneObject>().FirstOrDefault(n => Lifetime.Of(n) != Lifetime.Always) is { } timed)
                throw new WorldException(new(timed.Id, null, new($"「{timed.Name}」を計算できません。電磁気の計算では、現れたり消えたりする物はまだ扱えません", $"\"{timed.Name}\" cannot be computed; things that appear or disappear are not supported with electromagnetism yet")));
            return AntennaWorld.Fits(scene) ? new AntennaWorld(scene)
                : RadioWorld.Fits(scene) ? new RadioWorld(scene, physics, Find)
                : new ChargeWorld(scene, Find);
        }
        return new SceneWorld(scene, physics, Find, detail,
            createField: scene.Method == ElasticMethod.Mpm ? (accelerator, bodies, spins, size, outlines, gravity, solids) => new MpmField(accelerator, bodies, spins, size, outlines, gravity, solids) : null);
    }
}
