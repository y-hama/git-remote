namespace MulDimen.Core;

/// <summary>軸の名前。4番目からは W、V、U、T、S と、アルファベットを逆にたどる。</summary>
public static class Axes
{
    private const string Names = "XYZWVUTS";

    public static string Name(int axis) => Names[axis].ToString();

    public static int Parse(string name)
    {
        var axis = name.Length == 1 ? Names.IndexOf(name[0]) : -1;
        return axis >= 0 ? axis : throw new ArgumentException($"軸「{name}」は無い");
    }

    public static IEnumerable<(int A, int B)> Planes(int dimension) =>
        from b in Enumerable.Range(0, dimension) from a in Enumerable.Range(0, b) select (a, b);
}
