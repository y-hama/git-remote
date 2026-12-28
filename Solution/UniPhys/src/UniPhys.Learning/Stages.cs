using Microsoft.CodeAnalysis.CSharp.Syntax;

namespace UniPhys.Learning;

/// <summary>学習の流れの1段階と、そこで書く関数。</summary>
/// <param name="Name">関数の名前。</param>
/// <param name="Old">以前の書き方の名前。無ければ空。</param>
/// <param name="Title">段階の呼び名。</param>
/// <param name="When">呼ばれる時。</param>
/// <param name="Required">書かないと実行できない。</param>
/// <param name="Skeleton">まだ書いていない時に入れる形。</param>
public sealed record Stage(string Name, string Old, string Title, string When, bool Required, string Skeleton)
{
    public static readonly IReadOnlyList<Stage> All =
    [
        new("Actions", "Setup", "行動の定義: 何を動かすかを決める", "最初に1回だけ", true,
            "static void Actions(ActionSpace actions)\n{\n    // actions.Angle(\"関節の名前\", range: 0.5f, maxTorque: 50);\n}\n"),
        new("Commands", "", "指示: 外から与える目標を決める", "最初に1回だけ", false,
            "static void Commands(CommandSpace commands)\n{\n    commands.Value(\"指示の名前\", min: 0, max: 1);\n}\n"),
        new("Reset", "Setup", "初期状態: どの状態から試すかを決める", "試行を始めるたび", false,
            "static void Reset(TrialStart start)\n{\n    // start.Randomize(\"体の名前\", jointAngle: 0.1f);\n}\n"),
        new("See", "Image", "画像処理: カメラの画像を数値に変える", "行動を決めるたび（カメラごと）", false,
            "static void See(Pixels image, ref Features features)\n{\n    var target = image.Find(1.0f, 0.5f, 0.0f);\n    features.Add(target.X);\n}\n"),
        new("Observe", "", "観測: 方策に何を見せるかを決める", "行動を決めるたび", true,
            "static void Observe(Unit unit, ref Observation observation)\n{\n    observation.AddLastActions(unit);\n}\n"),
        new("Reward", "", "報酬: どれだけ良かったかを採点する", "状態が変わった後", true,
            "static float Reward(Unit unit)\n{\n    return 0;\n}\n"),
        new("Done", "", "打ち切り: 試行を終えるかを判定する", "状態が変わった後", false,
            "static bool Done(Unit unit)\n{\n    return false;\n}\n"),
    ];

    /// <summary>method が、この段階の関数か。同じ名前の別の補助の関数は除く。</summary>
    public bool Is(MethodDeclarationSyntax method)
    {
        var name = method.Identifier.Text;
        var type = method.ParameterList.Parameters.FirstOrDefault()?.Type?.ToString();
        return name == Name && type == Name switch { "Actions" => "ActionSpace", "Reset" => "TrialStart", "Commands" => "CommandSpace", "See" => "Pixels", _ => "Unit" }
            || Old.Length > 0 && name == Old && type == (Old == "Setup" ? "Setup" : "Pixels");
    }
}
