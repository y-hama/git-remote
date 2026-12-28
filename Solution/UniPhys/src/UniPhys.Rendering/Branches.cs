namespace UniPhys.Rendering;

/// <summary>後で追う光線。透明な面で分かれた、割合の小さい方。</summary>
/// <param name="Left">この光線の届ける光の割合。</param>
internal readonly record struct Branch(Float3 Start, Float3 D, Float3 Left, int Inside, float Length, int Hide, int Sharp)
{
    public float Weight => MathF.Max(Left.X, MathF.Max(Left.Y, Left.Z));
}

/// <summary>後で追う光線の置き場。GPU のカーネルは配列を持てないので、4本分の欄を持つ。いっぱいの時は、割合の最も小さい光線を捨てる。</summary>
internal struct Branches
{
    private Branch a, b, c, d;

    public void Add(Branch branch)
    {
        // 空いた欄の割合は 0 なので、最も小さい欄に入れればよい。
        var (least, at) = (a.Weight, 0);
        if (b.Weight < least)
            (least, at) = (b.Weight, 1);
        if (c.Weight < least)
            (least, at) = (c.Weight, 2);
        if (d.Weight < least)
            (least, at) = (d.Weight, 3);
        if (branch.Weight > least)
            Set(at, branch);
    }

    /// <summary>割合の最も大きい光線を取り出す。無ければ false。</summary>
    public bool Take(out Branch branch)
    {
        var at = 0;
        branch = a;
        if (b.Weight > branch.Weight)
            (branch, at) = (b, 1);
        if (c.Weight > branch.Weight)
            (branch, at) = (c, 2);
        if (d.Weight > branch.Weight)
            (branch, at) = (d, 3);
        Set(at, default);
        return branch.Weight > 0f;
    }

    private void Set(int at, Branch branch)
    {
        if (at == 0)
            a = branch;
        else if (at == 1)
            b = branch;
        else if (at == 2)
            c = branch;
        else
            d = branch;
    }
}

/// <summary>何本もの映り込みの光線を順に追う、粗い面の1点。</summary>
internal struct Fan
{
    public Float3 P, N, Shade, V, Left;
    public float Length;
    public int Id, Inside, Count, Next, First;
    public uint Seed;
}
