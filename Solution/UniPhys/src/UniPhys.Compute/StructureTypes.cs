using System.Reflection;
using ILGPU;
using ILGPU.IR.Types;

namespace UniPhys.Compute;

/// <summary>ILGPU 1.5.3 が、構造体の型を取り違える誤りを直す。</summary>
/// <remarks>
/// ILGPU は、中の値の並びが同じ構造体を、入れ子の形が違っても1つの型にまとめる。例えば (実数, 3つの実数の組) と (3つの実数の組, 実数) は、どちらも4つの実数なので同じ型になる。
/// まとめた型は、先に現れた方の入れ子の形を持つ。もう一方から中の組を取り出すと、値の一部が抜けた型になり、カーネルの変換に失敗する。前に変換したカーネルで決まるので、シーンを開く順によって起きる。
/// 入れ子の形は、一部を取り出した型を作る時にしか使われない。そこで、数だけの型は、入れ子をほどいた形で持たせ、並びだけで決まるようにする。
/// 配列を指す値を含む型はほどかない。GPU に渡す引数では、入れ子の形から値の位置を決めるので、ほどくと位置がずれる。
/// 公開されていない所を書き換えるので、ILGPU の版を上げる時は、直っているかを確かめる（KernelCodeTests）。
/// </remarks>
public static class StructureTypes
{
    /// <summary>作ったばかりの、まだカーネルを変換していない Context に使う。</summary>
    public static Context FlattenStructures(this Context context)
    {
        const BindingFlags hidden = BindingFlags.Instance | BindingFlags.NonPublic | BindingFlags.Public;
        var types = typeof(Context).GetProperty("TypeContext", hidden)?.GetValue(context) ?? throw Changed();
        var field = typeof(IRTypeContext).GetField("unifiedTypes", hidden) ?? throw Changed();
        if (field.GetValue(types) is not Dictionary<TypeNode, TypeNode> known)
            throw Changed();
        field.SetValue(types, new Dictionary<TypeNode, TypeNode>(known, new Flattening()));
        return context;
    }

    private static InvalidOperationException Changed() => new("ILGPU の内部の形が変わったため、構造体の型の取り違えを直せません。");

    /// <summary>型をまとめる表は、新しい型を必ず初めにここへ渡す。その時に、入れ子をほどく。</summary>
    private sealed class Flattening : IEqualityComparer<TypeNode>
    {
        private static readonly FieldInfo Nested = typeof(StructureType).GetField("<DirectFields>k__BackingField", BindingFlags.Instance | BindingFlags.NonPublic) ?? throw Changed();

        public bool Equals(TypeNode? a, TypeNode? b) => Equals((object?)a, b);

        public int GetHashCode(TypeNode type)
        {
            if (type is StructureType structure && structure.DirectFields != structure.Fields && !structure.HasFlags(TypeFlags.PointerDependent | TypeFlags.ViewDependent))
                Nested.SetValue(structure, structure.Fields);
            return type.GetHashCode();
        }
    }
}
