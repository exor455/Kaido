using System.Collections.Generic;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.Rendering;

namespace KaidoTool.Editor
{
    public class KaidoWindow : EditorWindow
    {
        Vector2 scroll;

        [MenuItem("Window/Kaido")]
        static void Open() => GetWindow<KaidoWindow>("Kaido");

        const string ReadmeKey = "Kaido.readmeOpened";

        /// <summary>ツールのフォルダの README.md を既定のアプリで開き、Project でも示す。</summary>
        [MenuItem("Window/Kaido README")]
        public static void OpenReadme()
        {
            EditorPrefs.SetBool(ReadmeKey, true);
            string path = KaidoPaths.Root + "/README.md";   // Assets/Kaido でも Packages/… でも同じ
            if (AssetDatabase.LoadMainAssetAtPath(path) == null) return;
            EditorGUIUtility.PingObject(AssetDatabase.LoadMainAssetAtPath(path));
            EditorUtility.OpenWithDefaultApp(System.IO.Path.GetFullPath(path));
        }

        void OnFocus() => Repaint();
        void OnHierarchyChange() => Repaint();

        void OnGUI()
        {
            var scene = EditorSceneManager.GetActiveScene();
            // 受け取って最初に開いたときは README を大きく出す（一度開けば右上の小さいボタンだけ）
            if (!EditorPrefs.GetBool(ReadmeKey, false) && GUILayout.Button(L10n.C("b.readme", "Open README"), GUILayout.Height(36))) OpenReadme();
            using (new EditorGUILayout.HorizontalScope())
            {
                if (GUILayout.Button(L10n.C("b.drawNew", "New Road Network (draw)"), GUILayout.Height(28))) KaidoGenerator.CreateNetworkMenu();
                if (GUILayout.Button("README", GUILayout.Width(70), GUILayout.Height(28))) OpenReadme();
                if (GUILayout.Button(L10n.Japanese ? "English" : "日本語", GUILayout.Width(70), GUILayout.Height(28))) { L10n.Japanese = !L10n.Japanese; Repaint(); }
            }
            using (new EditorGUILayout.HorizontalScope())
            {
                if (GUILayout.Button(L10n.Japanese ? "サンプルを作る（お手本の道路網）" : "Create sample road network")) KaidoSample.Create();
                if (KaidoFeatures.ShowDetails && GUILayout.Button(L10n.Japanese ? "報告ファイルを読み込む…" : "Load bug report...")) KaidoReport.ImportMenu();
            }
            using (new EditorGUILayout.HorizontalScope())
            {
                if (GUILayout.Button(L10n.C("b.regenAll", "Regenerate All")))
                    foreach (var n in KaidoGenerator.FindNetworks(scene)) KaidoGenerator.Regenerate(n);
                if (GUILayout.Button(L10n.C("b.clean", "Clean Orphans")))
                    Debug.Log($"Kaido: removed {KaidoGenerator.CleanOrphans(scene)} orphan asset(s)");
            }
            KaidoInspector.DrawTerrainButtons(scene);

            EditorGUILayout.Space();
            scroll = EditorGUILayout.BeginScrollView(scroll);

            var nets = KaidoGenerator.FindNetworks(scene);
            long verts = 0, tris = 0, bytes = 0;
            EditorGUILayout.LabelField(L10n.S("w.roads", "Road networks"), EditorStyles.boldLabel);
            foreach (var n in nets)
            {
                long b = 0; int mt = 0;
                foreach (var c in new[] { KaidoNetwork.MeshChildName, KaidoNetwork.ColliderChildName, KaidoNetwork.MarkingsChildName })
                    foreach (var m in KaidoGenerator.PartMeshes(n.transform.Find(c))) { b += EstimateBytes(m); if (c == KaidoNetwork.MarkingsChildName) mt += KaidoGenerator.TriCount(m); }
                int v = n.lastVertexCount + n.lastColliderVertexCount + n.lastMarkingVertexCount;
                int t = n.lastTriangleCount + n.lastColliderTriangleCount + mt;
                verts += v; tris += t; bytes += b;
                using (new EditorGUILayout.HorizontalScope())
                {
                    if (GUILayout.Button(n.name, EditorStyles.linkLabel, GUILayout.Width(160))) Selection.activeObject = n;
                    int segs = n.splineContainer != null ? n.splineContainer.Splines.Count : 0;
                    EditorGUILayout.LabelField($"{L10n.S("i.segment", "seg")} {segs}  {L10n.S("h.nodes", "nodes")} {n.nodes.Count}  verts {v,7}  tris {t,7}  ~{b / 1024f,7:F1} KB");
                }
            }
            EditorGUILayout.LabelField(L10n.S("w.total", "Total"), $"verts {verts}  tris {tris}  ~{bytes / 1024f:F1} KB", EditorStyles.boldLabel);

            EditorGUILayout.Space();
            EditorGUILayout.LabelField(L10n.S("w.er", "EasyRoads3D (same scene)"), EditorStyles.boldLabel);
            var er = CollectEasyRoadsMeshes(scene);
            if (er.Count == 0) EditorGUILayout.LabelField(L10n.S("w.notFound", "not found"));
            else
            {
                long ev = 0, et = 0, eb = 0;
                foreach (var m in er) { ev += m.vertexCount; et += m.triangles.Length / 3; eb += EstimateBytes(m); }
                EditorGUILayout.LabelField(L10n.S("w.total", "Total"), $"meshes {er.Count}  verts {ev}  tris {et}  ~{eb / 1024f:F1} KB");
                if (verts > 0 && ev > 0)
                    EditorGUILayout.LabelField("Kaido / EasyRoads", $"verts {100f * verts / ev:F1}%  size {100f * bytes / eb:F1}%");
            }
            EditorGUILayout.EndScrollView();
        }

        /// <summary>頂点属性のストライド×頂点数 + インデックス。概算。</summary>
        public static long EstimateBytes(Mesh m)
        {
            if (m == null) return 0;
            int stride = 0;
            foreach (var d in m.GetVertexAttributes())
            {
                int size = d.format == VertexAttributeFormat.Float32 || d.format == VertexAttributeFormat.UInt32 || d.format == VertexAttributeFormat.SInt32 ? 4
                    : d.format == VertexAttributeFormat.Float16 || d.format == VertexAttributeFormat.UNorm16 || d.format == VertexAttributeFormat.SNorm16 || d.format == VertexAttributeFormat.UInt16 || d.format == VertexAttributeFormat.SInt16 ? 2 : 1;
                stride += size * d.dimension;
            }
            long idx = 0;
            for (int i = 0; i < m.subMeshCount; i++) idx += m.GetIndexCount(i);
            return (long)stride * m.vertexCount + idx * (m.indexFormat == IndexFormat.UInt16 ? 2 : 4);
        }

        static List<Mesh> CollectEasyRoadsMeshes(UnityEngine.SceneManagement.Scene scene)
        {
            var set = new HashSet<Mesh>();
            foreach (var mb in Object.FindObjectsOfType<MonoBehaviour>(true))
            {
                if (mb == null || mb.gameObject.scene != scene) continue;
                var type = mb.GetType();
                if (type.Namespace == null || !type.Namespace.StartsWith("EasyRoads3D")) continue;
                if (type.Name != "ERModularRoad") continue;
                foreach (var mf in mb.GetComponentsInChildren<MeshFilter>(true))
                    if (mf.sharedMesh != null) set.Add(mf.sharedMesh);
            }
            return new List<Mesh>(set);
        }
    }
}
