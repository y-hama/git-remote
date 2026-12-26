using ILGPU.Runtime;
using UniPhys.Core;
using UniPhys.Physics.Continuum;
using UniPhys.Physics.Validation;

namespace UniPhys.Backend;

/// <summary>シーンから、物理の計算を作る。</summary>
public static class Worlds
{
    /// <summary>シーンに合う解き方を選ぶ。</summary>
    public static IWorld Create(Scene scene, Accelerator physics, MeshStore meshes)
    {
        Mesh? Find(string path) => meshes.Find(path)?.Mesh;
        if (AntennaWorld.Fits(scene) || RadioWorld.Fits(scene) || ChargeWorld.Fits(scene))
        {
            SceneJoints.Refuse(scene);
            return AntennaWorld.Fits(scene) ? new AntennaWorld(scene)
                : RadioWorld.Fits(scene) ? new RadioWorld(scene, physics, Find)
                : new ChargeWorld(scene, Find);
        }
        return new SceneWorld(scene, physics, Find,
            createField: scene.Method == ElasticMethod.Mpm ? (accelerator, bodies, spins, size, outlines, gravity, solids) => new MpmField(accelerator, bodies, spins, size, outlines, gravity, solids) : null);
    }
}
