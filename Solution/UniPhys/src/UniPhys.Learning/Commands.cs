using UniPhys.Core;

namespace UniPhys.Learning;

// 指示: 体の外から与える目標の値。学習では試しごとに（指定すれば試しの途中でも）でたらめに選び、動かす時は人が画面で与える。
// どんな値を指示にするかは書いたコードが決め、アプリは題材を知らない（D-281）。

/// <summary>指示の種類。</summary>
public enum CommandKind
{
    /// <summary>1つの数（速さ、高さ、角度など）。</summary>
    Value,
    /// <summary>水平の向き。+X からの角度 [rad]。</summary>
    Direction,
    /// <summary>目標の場所（ワールド座標 [m]）。</summary>
    Point,
}

/// <summary>コードが決めた指示1つ。値は3つの数で持ち、使わない分は 0。</summary>
/// <param name="Low">選ぶ範囲の下の端。</param>
/// <param name="High">選ぶ範囲の上の端。</param>
public sealed record CommandSpec(string Name, CommandKind Kind, (float X, float Y, float Z) Low, (float X, float Y, float Z) High)
{
    /// <summary>1つのコードで決められる指示の数。</summary>
    public const int Most = 16;

    /// <summary>人が与える前の値。範囲の中央。場所は、体と重ならないように前（+X）へ寄せる。</summary>
    public (float X, float Y, float Z) Default => Kind == CommandKind.Point
        ? (High.X / 2, (Low.Y + High.Y) / 2, Low.Z)
        : ((Low.X + High.X) / 2, (Low.Y + High.Y) / 2, (Low.Z + High.Z) / 2);

    public (float X, float Y, float Z) Clamp((float X, float Y, float Z) v) =>
        (Math.Clamp(v.X, Low.X, High.X), Math.Clamp(v.Y, Low.Y, High.Y), Math.Clamp(v.Z, Low.Z, High.Z));
}

/// <summary>指示を決める。Commands の関数で使う。</summary>
public sealed class CommandSpace
{
    private readonly Setup setup;
    [System.ComponentModel.EditorBrowsable(System.ComponentModel.EditorBrowsableState.Never)]
    public CommandSpace(Setup setup) => this.setup = setup;
    /// <summary>1つの数の指示。min から max の間。unit.Command(name) で読む。</summary>
    public void Value(string name, float min, float max) => setup.Commands.Add(new(name, CommandKind.Value, (min, 0, 0), (max, 0, 0)));
    /// <summary>水平の向きの指示。+X から ±range [rad]。unit.Direction(name) で、長さ 1 の向きとして読む。</summary>
    public void Direction(string name, float range = MathF.PI) => setup.Commands.Add(new(name, CommandKind.Direction, (-range, 0, 0), (range, 0, 0)));
    /// <summary>目標の場所の指示。原点の前後 ±x、左右 ±y [m]、高さ height [m]。unit.Point(name) で読む。</summary>
    public void Point(string name, float x, float y, float height = 0) => setup.Commands.Add(new(name, CommandKind.Point, (-x, -y, height), (x, y, height)));
    /// <summary>学習中は、試しの途中でも seconds 秒ごとに指示を選び直す。指定しなければ、試しを始める時だけ。</summary>
    public void ChangeEvery(float seconds) => setup.ChangeSeconds = seconds;
}

/// <summary>画面に出す、今出している力1つ。</summary>
/// <param name="Body">力を出している物。</param>
/// <param name="Strength">世界の向き。長さは行動の大きさ（0〜1）。回す力では軸の向き。</param>
/// <param name="At">力を加える点の、重心からのずれ（世界の向き）[m]。</param>
public readonly record struct PushMark(Guid Body, Vector3D Strength, Vector3D At, bool Spin);

/// <summary>画面に出す指示の今の値。</summary>
/// <param name="Owner">指示を受ける体の呼び名。学習中の表示や、1つの学習結果を動かす時は空。</param>
public sealed record CommandState(string Owner, CommandSpec Spec, (float X, float Y, float Z) Value);

/// <summary>人が画面で与える指示。動かす側のスレッドが読み、画面の側が書く。作り直しても、同じ指示の値は残る。</summary>
public sealed class CommandBoard
{
    private readonly object gate = new();
    private readonly Dictionary<(string Owner, string Name), (float, float, float)> given = [];
    private CommandState[] shown = [];

    public IReadOnlyList<CommandState> States
    {
        get
        {
            lock (gate)
                return shown;
        }
    }

    /// <summary>今ある指示を入れ替える。</summary>
    public void Offer(IEnumerable<(string Owner, CommandSpec Spec)> specs)
    {
        lock (gate)
            shown = [.. specs.Select(s => new CommandState(s.Owner, s.Spec, s.Spec.Clamp(given.GetValueOrDefault((s.Owner, s.Spec.Name), s.Spec.Default))))];
    }

    /// <summary>指示を与える。範囲の外は端にそろえる。無い指示なら false。</summary>
    public bool Give(string owner, string name, float x, float y = 0, float z = 0)
    {
        if (!float.IsFinite(x) || !float.IsFinite(y) || !float.IsFinite(z))
            return false;
        lock (gate)
        {
            var at = Array.FindIndex(shown, s => s.Owner == owner && s.Spec.Name == name);
            if (at < 0)
                return false;
            var value = shown[at].Spec.Clamp((x, y, z));
            given[(owner, name)] = value;
            shown = [.. shown];
            shown[at] = shown[at] with { Value = value };
            return true;
        }
    }

    public void Apply(UserWorld world, string owner)
    {
        foreach (var state in States)
            if (state.Owner == owner)
                world.Give(state.Spec.Name, state.Value);
    }
}
