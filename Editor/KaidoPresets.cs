using System.Collections.Generic;
using System.IO;
using UnityEditor;
using UnityEngine;

namespace KaidoTool.Editor
{
    /// <summary>
    /// プリセットのマテリアル（同梱のアセット）を探して選ぶだけ。テクスチャやマテリアルを生成する機能は持たない。
    /// - 路面: （ツールのフォルダ）/Materials、歩道面: （ツールのフォルダ）/SidewalkMaterials。自分のマテリアルは Assets/KaidoData/Materials・SidewalkMaterials に置く
    /// - 同じ名前で「_Toon」付きがトゥーン調、無しがリアル調。自分のマテリアルを置けばドロップダウンに出る
    /// </summary>
    public static class KaidoPresets
    {
        // 同梱のプリセット（ツールのフォルダ、パッケージなら読み取り専用）と、利用者が自分のマテリアルを置く所（Assets/KaidoData の下）
        public static string MaterialFolder => KaidoPaths.Root + "/Materials";
        public static string SidewalkMaterialFolder => KaidoPaths.Root + "/SidewalkMaterials";
        public static string LineMaterialFolder => KaidoPaths.Root + "/LineMaterials";
        public const string UserMaterialFolder = KaidoPaths.Data + "/Materials";
        public const string UserSidewalkMaterialFolder = KaidoPaths.Data + "/SidewalkMaterials";

        public const string RealisticShader = "Kaido/World (Realistic)";
        public const string ToonShader = "Kaido/World (Toon)";

        public static Shader StyleShader(KaidoNetwork.Style style)
            => Shader.Find(style == KaidoNetwork.Style.Toon ? ToonShader : RealisticShader) ?? Shader.Find("Standard");

        const string ToonSuffix = "_Toon";
        public static bool IsToon(Material m) => m != null && m.name.EndsWith(ToonSuffix);

        /// <summary>プリセットの基本名（_Toon を除いた名前）。</summary>
        public static string BaseName(Material m) => m == null ? null : IsToon(m) ? m.name.Substring(0, m.name.Length - ToonSuffix.Length) : m.name;

        static List<Material> InFolder(string folder)
        {
            var list = new List<Material>();
            if (!AssetDatabase.IsValidFolder(folder)) return list;
            foreach (var guid in AssetDatabase.FindAssets("t:Material", new[] { folder }))
                list.Add(AssetDatabase.LoadAssetAtPath<Material>(AssetDatabase.GUIDToAssetPath(guid)));
            list.Sort((a, b) => string.CompareOrdinal(a.name, b.name));
            return list;
        }

        public static List<Material> FindMaterials() { var l = InFolder(MaterialFolder); l.AddRange(InFolder(UserMaterialFolder)); return l; }
        public static List<Material> FindSidewalkMaterials() { var l = InFolder(SidewalkMaterialFolder); l.AddRange(InFolder(UserSidewalkMaterialFolder)); return l; }

        /// <summary>見た目の版だけのプリセット（ドロップダウン用）。</summary>
        public static List<Material> FindMaterials(KaidoNetwork.Style style)
            => FindMaterials().FindAll(m => IsToon(m) == (style == KaidoNetwork.Style.Toon));

        public static List<Material> FindSidewalkMaterials(KaidoNetwork.Style style)
            => FindSidewalkMaterials().FindAll(m => IsToon(m) == (style == KaidoNetwork.Style.Toon));

        /// <summary>名前と見た目からプリセットを探す（例: "Asphalt" + Toon → Asphalt_Toon）。無ければ null。</summary>
        public static Material FindPreset(string name, KaidoNetwork.Style style, bool sidewalk = false)
        {
            string file = "/" + name + (style == KaidoNetwork.Style.Toon ? ToonSuffix : "") + ".mat";
            return AssetDatabase.LoadAssetAtPath<Material>((sidewalk ? SidewalkMaterialFolder : MaterialFolder) + file)
                ?? AssetDatabase.LoadAssetAtPath<Material>((sidewalk ? UserSidewalkMaterialFolder : UserMaterialFolder) + file);
        }

        public static Material FindSidewalkMaterial(string name, KaidoNetwork.Style style = KaidoNetwork.Style.Realistic) => FindPreset(name, style, true);

        /// <summary>見た目を切り替えたとき、プリセットのマテリアルを対応する版に入れ替える。プリセット以外はそのまま。</summary>
        public static Material Counterpart(Material m, KaidoNetwork.Style style)
        {
            if (m == null) return null;
            string path = AssetDatabase.GetAssetPath(m);
            bool sidewalk = path.StartsWith(SidewalkMaterialFolder + "/") || path.StartsWith(UserSidewalkMaterialFolder + "/");
            if (!sidewalk && !path.StartsWith(MaterialFolder + "/") && !path.StartsWith(UserMaterialFolder + "/")) return m;
            return FindPreset(BaseName(m), style, sidewalk) ?? m;
        }

        /// <summary>ネットワークの見た目を切り替え、使っているプリセットのマテリアルを対応する版に入れ替える。</summary>
        public static void ApplyStyle(KaidoNetwork net, KaidoNetwork.Style style)
        {
            Undo.RecordObject(net, "Change road style");
            net.style = style;
            net.material = Counterpart(net.material, style);
            foreach (var seg in net.segments) if (seg != null) seg.material = Counterpart(seg.material, style);
            foreach (var nd in net.nodes) if (nd != null) nd.material = Counterpart(nd.material, style);
            foreach (var r in net.sideLines) if (r != null) r.material = Counterpart(r.material, style);
            EditorUtility.SetDirty(net);
        }

        // ---- 境目の帯のマテリアル（自分 a → 隣 b。頂点色 R で混ぜる）----
        public const string BlendFolder = KaidoPaths.Data + "/Blend";

        static bool IsWorldShader(Material m) => m != null && m.shader != null && (m.shader.name == RealisticShader || m.shader.name == ToonShader);

        /// <summary>2 つのマテリアルを境目の帯で混ぜられるか（別のマテリアルで、同じ Kaido のシェーダー同士）。</summary>
        public static bool CanBlend(Material a, Material b) => a != b && IsWorldShader(a) && IsWorldShader(b) && a.shader == b.shader;

        static readonly string[] blendTextures = { "_MainTex", "_BumpMap", "_MaskMap" };
        static readonly string[] blendFloats = { "_BumpScale", "_Tile", "_Glossiness", "_Metallic", "_OcclusionStrength", "_HeightDarken" };
        static readonly Dictionary<Material, (int, int)> blendSynced = new Dictionary<Material, (int, int)>();

        /// <summary>
        /// a から b へ混ぜる帯のマテリアル。組ごとに 1 つ、Assets/KaidoData/Blend に作って使い回す。中身は a・b の写しで、
        /// a・b が変わっていたら写し直す（1 組目 = a、2 組目 = b）。混ぜられなければ null。
        /// </summary>
        public static Material BlendMaterial(Material a, Material b)
        {
            if (!CanBlend(a, b)) return null;
            string ga = AssetDatabase.AssetPathToGUID(AssetDatabase.GetAssetPath(a)), gb = AssetDatabase.AssetPathToGUID(AssetDatabase.GetAssetPath(b));
            if (string.IsNullOrEmpty(ga) || string.IsNullOrEmpty(gb)) return null;
            string path = BlendFolder + "/" + a.name + "__" + b.name + "_" + ga.Substring(0, 4) + gb.Substring(0, 4) + ".mat";
            var mat = AssetDatabase.LoadAssetAtPath<Material>(path);
            int ca = a.ComputeCRC(), cb = b.ComputeCRC();
            if (mat != null && blendSynced.TryGetValue(mat, out var c) && c == (ca, cb)) return mat;
            bool made = mat == null;
            int before = made ? 0 : mat.ComputeCRC();
            if (made) mat = new Material(a);
            else { mat.shader = a.shader; mat.CopyPropertiesFromMaterial(a); }
            foreach (var p in blendTextures) if (b.HasProperty(p) && mat.HasProperty(p + "2")) mat.SetTexture(p + "2", b.GetTexture(p));
            foreach (var p in blendFloats) if (b.HasProperty(p) && mat.HasProperty(p + "2")) mat.SetFloat(p + "2", b.GetFloat(p));
            if (b.HasProperty("_Color") && mat.HasProperty("_Color2")) mat.SetColor("_Color2", b.GetColor("_Color"));
            mat.SetFloat("_Blend", 1f);
            mat.EnableKeyword("_BLEND");
            if (made) { Directory.CreateDirectory(BlendFolder); AssetDatabase.CreateAsset(mat, path); }
            else if (mat.ComputeCRC() != before) EditorUtility.SetDirty(mat);
            blendSynced[mat] = (ca, cb);
            return mat;
        }

        /// <summary>区画線用マテリアル（白 / 黄）。単色なので無ければ作る。</summary>
        public static Material LineMaterial(KaidoNetwork.LineColor color)
        {
            // 同梱の物があればそれ、無ければ Assets/KaidoData に作る（パッケージのフォルダには書かない）
            var mat = AssetDatabase.LoadAssetAtPath<Material>(LineMaterialFolder + "/Line" + color + ".mat");
            if (mat != null) return mat;
            string path = UserMaterialFolder + "/Line" + color + ".mat";
            mat = AssetDatabase.LoadAssetAtPath<Material>(path);
            if (mat != null) return mat;
            Directory.CreateDirectory(UserMaterialFolder);
            mat = new Material(Shader.Find("Standard"));
            mat.color = color == KaidoNetwork.LineColor.Yellow ? new Color(0.95f, 0.75f, 0.1f) : new Color(0.92f, 0.92f, 0.9f);
            mat.SetFloat("_Glossiness", 0.1f);
            AssetDatabase.CreateAsset(mat, path);
            return mat;
        }
    }
}
