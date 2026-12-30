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
        ? (High.X / 2, (Low.Y + High.Y) / 2, (Low.Z + High.Z) / 2)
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
    /// <summary>目標の場所の指示。原点の前後 ±x、左右 ±y [m]、高さ height [m]。top を指定すると、高さは height から top の間で選ぶ。unit.Point(name) で読む。</summary>
    public void Point(string name, float x, float y, float height = 0, float? top = null) => setup.Commands.Add(new(name, CommandKind.Point, (-x, -y, height), (x, y, top ?? height)));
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
public sealed record CommandState(string Owner, CommandSpec Spec, (float X, float Y, float Z) Value)
{
    /// <summary>指示を受ける体。分からなければ null。</summary>
    public Guid? Body { get; init; }
    /// <summary>場所の指示の、学んだ時の場所からのずれ（水平）。体を置いた場所を基準にする。</summary>
    public (float X, float Y) Origin { get; init; }

    /// <summary>基準のずれを除いた値。覚えておく時に使い、体を置き直しても指示が付いていくようにする。</summary>
    public (float X, float Y, float Z) Relative((float X, float Y, float Z) v) => (v.X - Origin.X, v.Y - Origin.Y, v.Z);
}

/// <summary>体が受ける指示1つ。</summary>
/// <param name="Spec">学んだ時の場所を基準にした範囲。</param>
/// <param name="Origin">学んだ時の場所から、体を置いた場所までの水平のずれ [m]。場所の指示だけに効く。</param>
/// <param name="Home">場所の指示の初めの値を、体を置いた場所にする時の、学んだ時の体の水平の位置。null なら、ほかの指示と同じ初めの値。</param>
public readonly record struct OfferedCommand(string Owner, CommandSpec Spec, Guid? Body = null, (float X, float Y) Origin = default, (float X, float Y)? Home = null)
{
    internal CommandState State((float X, float Y, float Z)? kept)
    {
        var point = Spec.Kind == CommandKind.Point;
        var origin = point ? Origin : default;
        var spec = Spec with { Low = (Spec.Low.X + origin.X, Spec.Low.Y + origin.Y, Spec.Low.Z), High = (Spec.High.X + origin.X, Spec.High.Y + origin.Y, Spec.High.Z) };
        var first = point && Home is { } home ? (home.X, home.Y, Spec.Default.Z) : Spec.Default;
        var (x, y, z) = kept ?? first;
        return new CommandState(Owner, spec, (x + origin.X, y + origin.Y, z)) { Body = Body, Origin = origin };
    }
}

/// <summary>方向キーなどで指示を動かす量。押している間だけ働く。</summary>
/// <param name="Forward">前（画面の奥）を正とする、−1 から 1。</param>
/// <param name="Left">左を正とする、−1 から 1。</param>
/// <param name="Up">上を正とする、−1 から 1。</param>
/// <param name="Stop">その場で止まる。</param>
public readonly record struct Steering(float Forward, float Left, float Up, bool Stop);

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
    public void Offer(IEnumerable<(string Owner, CommandSpec Spec)> specs) => Offer(specs.Select(s => new OfferedCommand(s.Owner, s.Spec)));

    public void Offer(IEnumerable<OfferedCommand> specs)
    {
        lock (gate)
            shown = [.. specs.Select(s => s.State(given.TryGetValue((s.Owner, s.Spec.Name), out var v) ? v : null))];
    }

    // 方向キーの操作。指示の種類だけで扱いを決め、題材は知らない。
    //   場所の指示があれば、矢印は場所を水平に、上下のキーは高さを動かす。離すと、その場所に残る。
    //   向きの指示があれば、左右で向きを回し、数の指示を速さとして、前後を押している間だけ与える。
    //   数の指示だけなら、矢印で増減する。
    private readonly Dictionary<string, (Steering Now, float Yaw, bool Stop)> held = [];
    private readonly HashSet<string> speeding = [];

    /// <summary>owner の指示への操作を決める。ほかの体の操作は終える。</summary>
    /// <param name="yaw">画面の奥を向く、水平の向き [rad]。場所の指示を画面の向きで動かすのに使う。</param>
    public void Hold(string? owner, Steering steering, float yaw)
    {
        lock (gate)
        {
            foreach (var other in held.Keys.ToArray())
                held[other] = held[other] with { Now = default };
            if (owner is not null)
                // 短く押しただけの「止まる」も、次の判断まで覚えておく。
                held[owner] = (steering, yaw, steering.Stop || held.GetValueOrDefault(owner).Stop);
        }
    }

    /// <summary>owner が操作を受けたことがあるか。無ければ、体の位置を調べて進める必要が無い。</summary>
    public bool Steered(string owner)
    {
        lock (gate)
            return held.ContainsKey(owner);
    }

    /// <summary>今、owner に与えている操作。</summary>
    public Steering Held(string owner)
    {
        lock (gate)
            return held.GetValueOrDefault(owner).Now;
    }

    /// <summary>押している操作の分だけ、owner の指示を進める。</summary>
    /// <param name="body">体の今の位置。場所の指示は、ここから離れすぎないようにする。</param>
    /// <param name="time">進める時間 [s]。</param>
    public void Steer(string owner, (float X, float Y, float Z) body, float time)
    {
        lock (gate)
        {
            if (!held.TryGetValue(owner, out var h))
                return;
            var (now, yaw, stop) = (h.Now, h.Yaw, h.Stop);
            held[owner] = (now, yaw, false);
            var mine = Enumerable.Range(0, shown.Length).Where(i => shown[i].Owner == owner).ToArray();
            int First(CommandKind kind) => mine.Where(i => shown[i].Spec.Kind == kind).Select(i => (int?)i).FirstOrDefault() ?? -1;
            var (point, direction, value) = (First(CommandKind.Point), First(CommandKind.Direction), First(CommandKind.Value));
            var next = shown.ToArray();
            void Set(int i, (float X, float Y, float Z) v)
            {
                next[i] = next[i] with { Value = v };
                given[(owner, next[i].Spec.Name)] = next[i].Relative(v);
            }
            if (point >= 0)
            {
                var spec = next[point].Spec;
                var at = next[point].Value;
                // 体から目標を離せる距離は、学習で選んだ範囲の半分。1秒でその距離を動かす。
                var reach = Math.Max(Math.Max(spec.High.X - spec.Low.X, spec.High.Y - spec.Low.Y) / 2, 0.1f);
                if (stop)
                    at = spec.High.Z > spec.Low.Z ? (body.X, body.Y, Math.Clamp(body.Z, spec.Low.Z, spec.High.Z)) : body;
                var (sin, cos) = MathF.SinCos(yaw);
                if (now.Forward != 0 || now.Left != 0)
                {
                    var (x, y) = (at.X + (cos * now.Forward - sin * now.Left) * reach * time, at.Y + (sin * now.Forward + cos * now.Left) * reach * time);
                    var (dx, dy) = (x - body.X, y - body.Y);
                    var far = MathF.Sqrt(dx * dx + dy * dy);
                    var shrink = far > reach ? reach / far : 1;
                    at = (body.X + dx * shrink, body.Y + dy * shrink, at.Z);
                }
                // 高さは、学習で選んだ範囲の中だけで動かす（範囲の外の高さは学んでいない）。高さが1つだけの指示は、体のまわりで動かす。
                if (now.Up != 0)
                {
                    // 体から離れる向きには、体との差が距離の半分になる所まで。今の目標がそれより遠くても、引き戻さない。
                    var moved = at.Z + now.Up * reach / 2 * time;
                    var z = now.Up > 0 ? Math.Min(moved, Math.Max(at.Z, body.Z + reach / 2)) : Math.Max(moved, Math.Min(at.Z, body.Z - reach / 2));
                    at.Z = spec.High.Z > spec.Low.Z ? Math.Clamp(z, spec.Low.Z, spec.High.Z) : Math.Max(z, 0);
                }
                if (stop || now.Forward != 0 || now.Left != 0 || now.Up != 0)
                    Set(point, at);
            }
            else if (direction >= 0)
            {
                var spec = next[direction].Spec;
                if (now.Left != 0)
                {
                    var angle = next[direction].Value.X + now.Left * MathF.PI / 2 * time;
                    // 一周できる向きは、端でつなぐ。
                    if (spec.High.X >= MathF.PI - 1e-3f)
                        angle = MathF.IEEERemainder(angle, MathF.Tau);
                    Set(direction, spec.Clamp((angle, 0, 0)));
                }
                if (value >= 0)
                {
                    var speed = next[value].Spec;
                    if (now.Forward != 0)
                    {
                        speeding.Add(owner);
                        Set(value, (now.Forward > 0 ? speed.High.X : Math.Min(speed.Low.X, 0) is var back && back < 0 ? back : speed.Clamp((0, 0, 0)).X, 0, 0));
                    }
                    else if (speeding.Remove(owner) || stop)
                        Set(value, speed.Clamp((0, 0, 0)));
                }
            }
            else if (value >= 0 && now.Forward + now.Left != 0)
            {
                var spec = next[value].Spec;
                Set(value, spec.Clamp((next[value].Value.X + Math.Clamp(now.Forward + now.Left, -1, 1) * (spec.High.X - spec.Low.X) / 2 * time, 0, 0)));
            }
            shown = next;
        }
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
            given[(owner, name)] = shown[at].Relative(value);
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
