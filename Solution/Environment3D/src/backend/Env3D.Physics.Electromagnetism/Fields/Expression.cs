using System.Globalization;

namespace Env3D.Physics.Electromagnetism.Fields;

/// <summary>
/// 場を指定する小さな式言語 (設計 07 §3.1)。四則演算・べき乗 (^)・単項の −・初等関数・定数 pi, e・変数 x, y, z, t。
/// 構文木を逆ポーランド記法の命令列にし、スタックで評価する (動的なコード生成をしないので安全・決定的。GPU でも同じ命令列を解釈する)。
/// </summary>
public sealed class Expression
{
    public enum Op : byte { Const, X, Y, Z, T, Add, Sub, Mul, Div, Pow, Neg, Sin, Cos, Tan, Exp, Log, Sqrt, Abs, Atan, Sinh, Cosh, Tanh, Atan2, Min, Max }

    private static readonly Dictionary<string, (Op Op, int Args)> Functions = new()
    {
        ["sin"] = (Op.Sin, 1), ["cos"] = (Op.Cos, 1), ["tan"] = (Op.Tan, 1), ["exp"] = (Op.Exp, 1), ["log"] = (Op.Log, 1),
        ["sqrt"] = (Op.Sqrt, 1), ["abs"] = (Op.Abs, 1), ["atan"] = (Op.Atan, 1), ["sinh"] = (Op.Sinh, 1), ["cosh"] = (Op.Cosh, 1),
        ["tanh"] = (Op.Tanh, 1), ["atan2"] = (Op.Atan2, 2), ["min"] = (Op.Min, 2), ["max"] = (Op.Max, 2),
    };

    /// <summary>命令列 (逆ポーランド記法)。Const の値は Constants に順に入る。</summary>
    public Op[] Code { get; }
    public double[] Constants { get; }
    public string Source { get; }
    private readonly int _depth;

    private Expression(string source, List<Op> code, List<double> consts)
    {
        Source = source; Code = [.. code]; Constants = [.. consts];
        int d = 0, max = 0;
        foreach (var op in Code)
        {
            d += op switch
            {
                Op.Const or Op.X or Op.Y or Op.Z or Op.T => 1,
                Op.Add or Op.Sub or Op.Mul or Op.Div or Op.Pow or Op.Atan2 or Op.Min or Op.Max => -1,
                _ => 0,
            };
            max = Math.Max(max, d);
        }
        _depth = max;
    }

    public bool UsesTime => Code.Contains(Op.T);

    /// <summary>式を読む。誤りは ArgumentException (位置と内容)。空の式は 0。</summary>
    public static Expression Parse(string? source)
    {
        var s = source ?? "";
        var p = new Parser(s);
        var code = new List<Op>(); var consts = new List<double>();
        if (string.IsNullOrWhiteSpace(s)) { code.Add(Op.Const); consts.Add(0); }
        else
        {
            p.ParseSum(code, consts);
            p.SkipSpace();
            if (!p.End) throw p.Error("余分な文字があります");
        }
        if (code.Count > 4096) throw new ArgumentException("式が長すぎます");
        return new Expression(s, code, consts);
    }

    public double Evaluate(double x, double y, double z, double t)
    {
        Span<double> st = _depth <= 64 ? stackalloc double[64] : new double[_depth];
        int sp = 0, ci = 0;
        foreach (var op in Code)
        {
            switch (op)
            {
                case Op.Const: st[sp++] = Constants[ci++]; break;
                case Op.X: st[sp++] = x; break;
                case Op.Y: st[sp++] = y; break;
                case Op.Z: st[sp++] = z; break;
                case Op.T: st[sp++] = t; break;
                case Op.Add: sp--; st[sp - 1] += st[sp]; break;
                case Op.Sub: sp--; st[sp - 1] -= st[sp]; break;
                case Op.Mul: sp--; st[sp - 1] *= st[sp]; break;
                case Op.Div: sp--; st[sp - 1] /= st[sp]; break;
                case Op.Pow: sp--; st[sp - 1] = Math.Pow(st[sp - 1], st[sp]); break;
                case Op.Atan2: sp--; st[sp - 1] = Math.Atan2(st[sp - 1], st[sp]); break;
                case Op.Min: sp--; st[sp - 1] = Math.Min(st[sp - 1], st[sp]); break;
                case Op.Max: sp--; st[sp - 1] = Math.Max(st[sp - 1], st[sp]); break;
                case Op.Neg: st[sp - 1] = -st[sp - 1]; break;
                case Op.Sin: st[sp - 1] = Math.Sin(st[sp - 1]); break;
                case Op.Cos: st[sp - 1] = Math.Cos(st[sp - 1]); break;
                case Op.Tan: st[sp - 1] = Math.Tan(st[sp - 1]); break;
                case Op.Exp: st[sp - 1] = Math.Exp(st[sp - 1]); break;
                case Op.Log: st[sp - 1] = Math.Log(st[sp - 1]); break;
                case Op.Sqrt: st[sp - 1] = Math.Sqrt(st[sp - 1]); break;
                case Op.Abs: st[sp - 1] = Math.Abs(st[sp - 1]); break;
                case Op.Atan: st[sp - 1] = Math.Atan(st[sp - 1]); break;
                case Op.Sinh: st[sp - 1] = Math.Sinh(st[sp - 1]); break;
                case Op.Cosh: st[sp - 1] = Math.Cosh(st[sp - 1]); break;
                case Op.Tanh: st[sp - 1] = Math.Tanh(st[sp - 1]); break;
            }
        }
        return st[0];
    }

    /// <summary>再帰下降の構文解析 (優先順位: 加減 &lt; 乗除 &lt; 単項 − &lt; べき乗 (右結合) &lt; 関数・括弧)。</summary>
    private sealed class Parser(string s)
    {
        private int _i;
        public bool End => _i >= s.Length;
        public ArgumentException Error(string msg) => new($"式の {_i + 1} 文字目: {msg}");
        public void SkipSpace() { while (_i < s.Length && char.IsWhiteSpace(s[_i])) _i++; }
        private bool Eat(char c) { SkipSpace(); if (_i < s.Length && s[_i] == c) { _i++; return true; } return false; }

        public void ParseSum(List<Op> code, List<double> k)
        {
            ParseProduct(code, k);
            while (true)
            {
                if (Eat('+')) { ParseProduct(code, k); code.Add(Op.Add); }
                else if (Eat('-')) { ParseProduct(code, k); code.Add(Op.Sub); }
                else return;
            }
        }

        private void ParseProduct(List<Op> code, List<double> k)
        {
            ParseUnary(code, k);
            while (true)
            {
                if (Eat('*')) { ParseUnary(code, k); code.Add(Op.Mul); }
                else if (Eat('/')) { ParseUnary(code, k); code.Add(Op.Div); }
                else return;
            }
        }

        private void ParseUnary(List<Op> code, List<double> k)
        {
            if (Eat('-')) { ParseUnary(code, k); code.Add(Op.Neg); return; }
            if (Eat('+')) { ParseUnary(code, k); return; }
            ParsePower(code, k);
        }

        private void ParsePower(List<Op> code, List<double> k)
        {
            ParseAtom(code, k);
            if (Eat('^')) { ParseUnary(code, k); code.Add(Op.Pow); }   // 右結合 (2^3^2 = 2^9)、指数に単項の − を許す
        }

        private void ParseAtom(List<Op> code, List<double> k)
        {
            SkipSpace();
            if (End) throw Error("式が途中で終わっています");
            char c = s[_i];
            if (Eat('('))
            {
                ParseSum(code, k);
                if (!Eat(')')) throw Error(") がありません");
                return;
            }
            if (char.IsDigit(c) || c == '.')
            {
                int st = _i;
                while (_i < s.Length && (char.IsDigit(s[_i]) || s[_i] == '.')) _i++;
                if (_i < s.Length && (s[_i] == 'e' || s[_i] == 'E'))
                {
                    int save = _i++;
                    if (_i < s.Length && (s[_i] == '+' || s[_i] == '-')) _i++;
                    if (_i < s.Length && char.IsDigit(s[_i])) { while (_i < s.Length && char.IsDigit(s[_i])) _i++; }
                    else _i = save;
                }
                if (!double.TryParse(s.AsSpan(st, _i - st), NumberStyles.Float, CultureInfo.InvariantCulture, out var v)) { _i = st; throw Error("数が読めません"); }
                code.Add(Op.Const); k.Add(v);
                return;
            }
            if (char.IsLetter(c))
            {
                int st = _i;
                while (_i < s.Length && (char.IsLetterOrDigit(s[_i]) || s[_i] == '_')) _i++;
                var name = s[st.._i];
                switch (name)
                {
                    case "x": code.Add(Op.X); return;
                    case "y": code.Add(Op.Y); return;
                    case "z": code.Add(Op.Z); return;
                    case "t": code.Add(Op.T); return;
                    case "pi": code.Add(Op.Const); k.Add(Math.PI); return;
                    case "e": code.Add(Op.Const); k.Add(Math.E); return;
                }
                if (!Functions.TryGetValue(name, out var f)) { _i = st; throw Error($"知らない名前 {name} (使えるのは x, y, z, t, pi, e と関数 {string.Join(", ", Functions.Keys)})"); }
                if (!Eat('(')) throw Error($"{name} の後に ( がありません");
                ParseSum(code, k);
                for (int a = 1; a < f.Args; a++)
                {
                    if (!Eat(',')) throw Error($"{name} は引数が {f.Args} 個です");
                    ParseSum(code, k);
                }
                if (!Eat(')')) throw Error(") がありません");
                code.Add(f.Op);
                return;
            }
            throw Error($"読めない文字 '{c}'");
        }
    }
}
