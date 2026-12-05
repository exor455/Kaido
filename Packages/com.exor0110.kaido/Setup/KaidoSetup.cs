using System.Linq;
using UnityEditor;
using UnityEngine;

namespace KaidoTool.Setup
{
    /// <summary>
    /// Kaido は Unity 公式の Splines パッケージ（com.unity.splines）を使う。.unitypackage では一緒に入らないので、
    /// 無ければ案内を出す（自動では入れない）。Kaido 本体は Splines があるときだけコンパイルされる（asmdef の defineConstraints）ので、
    /// 入れる前でもコンパイルエラーにならない。このスクリプトは Splines を使わない別の asmdef にある。
    /// </summary>
    [InitializeOnLoad]
    static class KaidoSetup
    {
        static KaidoSetup()
        {
            if (System.Type.GetType("UnityEngine.Splines.SplineContainer, Unity.Splines") != null) return;   // 入っている
            Debug.LogWarning("Kaido: Unity の Splines パッケージ（com.unity.splines）が入っていません。Window > Package Manager > Unity Registry > Splines > Install で入れると Kaido が使えるようになります（詳しくは Kaido/導入手順.md）。");
            if (Application.isBatchMode || SessionState.GetBool("exor0110.SplinesGuideShown", false)) return;   // 案内のウィンドウはこのエディタで 1 回だけ（Kaido と Mizu の両方が入っていても 1 回）
            SessionState.SetBool("exor0110.SplinesGuideShown", true);
            EditorApplication.delayCall += Show;
        }

        static void Show()
        {
            int r = EditorUtility.DisplayDialogComplex("Kaido: Splines が入っていません",
                "Kaido は Unity 公式の Splines パッケージを使います。\n\nWindow > Package Manager を開き、「Unity Registry」から Splines を選んで Install を押してください。入ると Kaido が使えるようになります。",
                "Package Manager で Splines を開く", "あとで", "導入手順書を開く");
            if (r == 0) UnityEditor.PackageManager.UI.Window.Open("com.unity.splines");
            else if (r == 2)
            {
                // このスクリプトの asmdef の 2 つ上がツールのフォルダ（Assets/Kaido でも Packages/… でも同じ）
                var asm = AssetDatabase.FindAssets("Kaido.Setup t:AssemblyDefinitionAsset").Select(AssetDatabase.GUIDToAssetPath).FirstOrDefault(p => p.EndsWith("/Kaido.Setup.asmdef"));
                var path = asm == null ? null : asm.Substring(0, asm.Length - "/Setup/Kaido.Setup.asmdef".Length) + "/導入手順.md";
                if (path != null && AssetDatabase.LoadMainAssetAtPath(path) != null) AssetDatabase.OpenAsset(AssetDatabase.LoadMainAssetAtPath(path));
            }
        }
    }
}
