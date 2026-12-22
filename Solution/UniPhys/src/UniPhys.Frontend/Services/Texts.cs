using System.Globalization;
using System.Resources;
using UniPhys.Contracts;

namespace UniPhys.Frontend.Services;

/// <summary>画面の文言。言語は実行中に切り替えられる。</summary>
public sealed class Texts
{
    public static readonly ResourceManager Resources = new("UniPhys.Frontend.Resources.Texts", typeof(Texts).Assembly);
    private static readonly CultureInfo Ja = CultureInfo.InvariantCulture, En = CultureInfo.GetCultureInfo("en");

    public bool English { get; set; }

    public string this[string key] => Resources.GetString(key, English ? En : Ja) ?? key;
    public string this[Text? text] => text is null ? "" : English ? text.En : text.Ja;
}
