using System.IO;
using UnityEditor;

namespace KaidoTool.Editor
{
    /// <summary>
    /// ツールの置き場所。Assets に置いても、VCC のパッケージ（Packages/…、読み取り専用）として入れても動くように、
    /// 同梱の物（マテリアル・標識の絵など）はツールのフォルダから読み、作る物はすべて Assets/KaidoData に書く。
    /// </summary>
    public static class KaidoPaths
    {
        static string root;

        /// <summary>ツールのフォルダ（Editor フォルダの 1 つ上。例: Assets/Kaido、Packages/jp.kaido.roads）。</summary>
        public static string Root
        {
            get
            {
                if (!string.IsNullOrEmpty(root)) return root;
                foreach (var guid in AssetDatabase.FindAssets("Kaido.Editor t:AssemblyDefinitionAsset"))
                {
                    string p = AssetDatabase.GUIDToAssetPath(guid);
                    if (Path.GetFileNameWithoutExtension(p) != "Kaido.Editor") continue;
                    root = Path.GetDirectoryName(Path.GetDirectoryName(p)).Replace('\\', '/');
                    return root;
                }
                return root = "Assets/Kaido";
            }
        }

        /// <summary>作る物の置き場所（利用者のプロジェクトの Assets の下）。</summary>
        public const string Data = "Assets/KaidoData";
    }
}
