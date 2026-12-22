using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics.Micro;

/// <summary>ミクロのシーンから、動かし方に合った世界を作る。</summary>
public static class MicroWorld
{
    /// <param name="meshes">メッシュのファイル名から、読み込み済みのメッシュを返す。</param>
    /// <exception cref="WorldException">動かすものが無いか、計算できない置き方。</exception>
    public static IWorld Create(Scene scene, Accelerator accelerator, Func<string, Mesh?> meshes)
    {
        var objects = scene.Nodes.Values.OfType<SceneObject>().ToArray();
        var (particles, wave) = (objects.Any(n => n.Trait(TraitKeys.Particles) is not null), objects.FirstOrDefault(n => n.Trait(TraitKeys.Wave) is not null));
        if (!particles && wave is null)
            throw new WorldException(new(null, null, new("動かすものがありません。オブジェクトに「形状」と「粒子集団」、または「物質の波」を付けてください", "Nothing to simulate; add the traits Shape and Particles, or Matter wave, to an object")));
        if (particles && wave is not null)
            throw ParticleWorld.Fail(wave, "は、「粒子集団」と同じシーンでは動かせません", "cannot be simulated in the same scene as particles");
        if (wave is not null)
            return new WaveWorld(scene, accelerator, meshes);
        return new ParticleWorld(scene, accelerator, meshes);
    }
}
