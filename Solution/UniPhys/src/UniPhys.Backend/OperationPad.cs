using UniPhys.Core;
using UniPhys.Learning;
using UniPhys.Rendering;
using P = UniPhys.Contracts;

namespace UniPhys.Backend;

/// <summary>選んでいる物の操作のボタン。同じボタンとキーで、関節のモーター（車やロボット）と、学んだ体への指示（ドローン、歩くロボット）を動かす。</summary>
public static class OperationPad
{
    /// <summary>選んでいる物を含む体への指示。体が指示を受けなければ空。</summary>
    public static CommandState[] Commands(Engine engine, Scene scene, Guid? selection)
    {
        if (engine.Autonomy is not { } autonomy || selection is not { } id || !scene.Nodes.ContainsKey(id))
            return [];
        var top = scene.TopGroup(id) ?? id;
        var mine = autonomy.Commands.States.Where(c => c.Body is { } body && scene.Nodes.ContainsKey(body) && (scene.TopGroup(body) ?? body) == top).ToArray();
        return mine.Length == 0 ? [] : [.. mine.Where(c => c.Owner == mine[0].Owner)];
    }

    /// <summary>出すボタン。指示を受ける体では指示の種類で決め、ほかは関節の操作に従うグループに出す。</summary>
    public static IEnumerable<P.PadKey> Keys(Engine engine, Scene scene, Guid? selection, Controls controls)
    {
        var commands = Commands(engine, scene, selection);
        if (commands.Length == 0)
        {
            if (!Controls.Shown(scene, selection))
                return [];
            return
            [
                Key("ArrowUp", "↑", "前", "Forward", controls.Drive > 0), Key("ArrowLeft", "←", "左", "Left", controls.Steer > 0),
                Key("ArrowDown", "↓", "後ろ", "Back", controls.Drive < 0), Key("ArrowRight", "→", "右", "Right", controls.Steer < 0),
                Key("Space", "ブレーキ|Brake", "ブレーキ", "Brake", controls.Brake > 0),
            ];
        }
        var held = engine.Autonomy!.Commands.Held(commands[0].Owner);
        bool Has(CommandKind kind) => commands.Any(c => c.Spec.Kind == kind);
        var (point, direction, value) = (Has(CommandKind.Point), Has(CommandKind.Direction), Has(CommandKind.Value));
        var keys = new List<P.PadKey>();
        if (point)
            keys.AddRange([
                Key("ArrowUp", "↑", "目標を奥へ", "Move the target away", held.Forward > 0), Key("ArrowLeft", "←", "目標を左へ", "Move the target left", held.Left > 0),
                Key("ArrowDown", "↓", "目標を手前へ", "Move the target closer", held.Forward < 0), Key("ArrowRight", "→", "目標を右へ", "Move the target right", held.Left < 0),
                Key("KeyQ", "Q 下|Q down", "目標を下げる", "Lower the target", held.Up < 0), Key("KeyE", "E 上|E up", "目標を上げる", "Raise the target", held.Up > 0),
                Key("Space", "止まる|Stop", "今の位置に止まる", "Stay here", held.Stop),
            ]);
        else if (direction)
        {
            if (value)
                keys.AddRange([Key("ArrowUp", "↑", "進む（押している間）", "Go (while held)", held.Forward > 0), Key("ArrowDown", "↓", "戻るか止まる", "Back or stop", held.Forward < 0)]);
            keys.AddRange([Key("ArrowLeft", "←", "左へ向きを回す", "Turn left", held.Left > 0), Key("ArrowRight", "→", "右へ向きを回す", "Turn right", held.Left < 0)]);
            if (value)
                keys.Add(Key("Space", "止まる|Stop", "止まる", "Stop", held.Stop));
        }
        else if (value)
            keys.AddRange([Key("ArrowLeft", "← ＋", "指示の値を増やす", "Increase the command", held.Left > 0), Key("ArrowRight", "→ −", "指示の値を減らす", "Decrease the command", held.Left < 0)]);
        return keys;
    }

    /// <summary>ボタンの操作を、指示を受ける体に伝える。</summary>
    public static void Steer(Engine engine, Scene scene, Guid? selection, Controls controls, Camera camera)
    {
        if (engine.Autonomy is not { } autonomy)
            return;
        var commands = Commands(engine, scene, selection);
        // 画面の奥を向く水平の向き。真上や真下から見ている時は、画面の上の向き。
        var away = Math.Abs(camera.Forward.Z) < 0.99 ? camera.Forward : camera.Up;
        autonomy.Commands.Hold(commands.Length > 0 ? commands[0].Owner : null,
            new((float)controls.Drive, (float)controls.Steer, (float)controls.Lift, controls.Brake > 0), (float)Math.Atan2(away.Y, away.X));
    }

    /// <param name="label">ボタンに出す字。言葉の時は「日本語|英語」。</param>
    private static P.PadKey Key(string code, string label, string ja, string en, bool pressed) =>
        new() { Code = code, Label = label, Name = new() { Ja = ja, En = en }, Pressed = pressed };
}
