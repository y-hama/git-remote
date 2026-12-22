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
        if (!scene.Nodes.Values.OfType<SceneObject>().Any(n => n.Trait(TraitKeys.Particles) is not null))
            throw new WorldException(new(null, null, new("動かすものがありません。オブジェクトに「形状」と「粒子集団」を付けてください", "Nothing to simulate; add the traits Shape and Particles to an object")));
        return new ParticleWorld(scene, accelerator, meshes);
    }
}
