using ILGPU.Runtime;
using UniPhys.Core;
using UniPhys.Physics.Continuum;
using UniPhys.Physics.Micro;
using UniPhys.Physics.Validation;

namespace UniPhys.Backend;

/// <summary>シーンから、物理の計算を作る。</summary>
public static class Worlds
{
    /// <summary>シーンに合う解き方を選ぶ。</summary>
    public static IWorld Create(Scene scene, Accelerator physics, MeshStore meshes)
    {
        Mesh? Find(string path) => meshes.Find(path)?.Mesh;
        if (scene.Scale == SceneScale.Micro)
            return MicroWorld.Create(scene, physics, Find);
        if (JetWorld.Fits(scene))
            return new JetWorld(scene, physics);
        if (PlasmaWorld.Fits(scene))
            return new PlasmaWorld(scene, physics);
        if (MergerWorld.Fits(scene))
            return new MergerWorld(scene, physics);
        if (StarPairWorld.Fits(scene))
            return new StarPairWorld(scene, physics);
        if (NeutronStarWorld.Fits(scene))
            return new NeutronStarWorld(scene, physics);
        if (GasStarWorld.Fits(scene))
            return new GasStarWorld(scene);
        if (UniverseWorld.Fits(scene))
            return new UniverseWorld(scene, physics);
        if (StarWorld.Fits(scene))
            return new StarWorld(scene, physics);
        if (KerrWorld.Fits(scene))
            return new KerrWorld(scene, Find, () => physics);
        if (AntennaWorld.Fits(scene) || RadioWorld.Fits(scene) || ChargeWorld.Fits(scene) || OrbitWorld.Fits(scene) || RelativityWorld.Fits(scene))
        {
            SceneJoints.Refuse(scene);
            return AntennaWorld.Fits(scene) ? new AntennaWorld(scene)
                : RadioWorld.Fits(scene) ? new RadioWorld(scene, physics, Find)
                : ChargeWorld.Fits(scene) ? new ChargeWorld(scene, Find)
                : OrbitWorld.Fits(scene) ? new OrbitWorld(scene) : new RelativityWorld(scene, Find);
        }
        return new SceneWorld(scene, physics, Find,
            createField: scene.Method == ElasticMethod.Mpm ? (accelerator, bodies, spins, size, outlines, gravity, solids) => new MpmField(accelerator, bodies, spins, size, outlines, gravity, solids) : null);
    }
}
