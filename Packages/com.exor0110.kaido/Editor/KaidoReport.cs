using System;
using System.Collections.Generic;
using System.IO;
using UnityEditor;
using UnityEngine;
using UnityEngine.Splines;

namespace KaidoTool.Editor
{
    /// <summary>
    /// 不具合の報告ファイル（.kaido.json）。道路網 1 つを、それだけで再現できる形で書き出す・読み込む。
    /// 中身: 道路網の設定（区間・交差点・沿道・ブラシ）、スプライン、道路の周りのテレインの高さ（2m おきの格子）、
    /// Kaido と Unity の版、直前に出たエラー。マテリアル・プレハブは参照（GUID）と名前だけ（買ったアセットの中身は入れない）。
    /// 読み込むと、新しい道路網と（高さがあれば）テレインを作り、同じ道路を作り直す。回帰の確認（開発用）も同じファイルを使う。
    /// </summary>
    [InitializeOnLoad]
    public static class KaidoReport
    {
        [Serializable]
        public class Data
        {
            public int format = 1;
            public string kaido, unity, date, sceneName, networkName;
            public string network;          // EditorJsonUtility の KaidoNetwork
            public string splines;          // EditorJsonUtility の SplineContainer
            public Vector3 position, scale = Vector3.one;
            public Quaternion rotation = Quaternion.identity;
            public List<string> assets = new List<string>();   // 使っているマテリアル・プレハブの名前と GUID（中身は入らない）
            public List<string> errors = new List<string>();   // 直前に出たエラー（新しい順に最大 30）
            // テレイン（道路の周り）: 原点、間隔、格子の大きさ、高さ（ワールドの y）。無ければ nx = 0
            public Vector3 terrainOrigin;
            public float terrainStep = 2f;
            public int nx, nz;
            public float[] heights = new float[0];   // 旧形式（読み込みだけ）
            // 高さ: 最低の高さ hMin からの cm を 16bit で並べ、Base64。道路から 60m より遠い所は 65535（使わない）
            public float hMin;
            public string h16 = "";
        }

        // ---- 直前のエラーを覚える ----
        static readonly List<string> recent = new List<string>();
        static KaidoReport()
        {
            Application.logMessageReceived -= OnLog;
            Application.logMessageReceived += OnLog;
        }
        static void OnLog(string msg, string stack, LogType type)
        {
            if (type != LogType.Error && type != LogType.Exception && type != LogType.Assert) return;
            recent.Insert(0, $"[{DateTime.Now:HH:mm:ss}] {type}: {msg}\n{stack}");
            if (recent.Count > 30) recent.RemoveAt(recent.Count - 1);
        }

        public static string Version()
        {
            var info = UnityEditor.PackageManager.PackageInfo.FindForAssembly(typeof(KaidoReport).Assembly);
            if (info != null) return info.version;
            var pj = AssetDatabase.LoadAssetAtPath<TextAsset>(KaidoPaths.Root + "/package.json");
            if (pj != null)
            {
                int i = pj.text.IndexOf("\"version\"", StringComparison.Ordinal);
                if (i >= 0) { int a = pj.text.IndexOf('"', pj.text.IndexOf(':', i) + 1), b = pj.text.IndexOf('"', a + 1); if (a > 0 && b > a) return pj.text.Substring(a + 1, b - a - 1); }
            }
            return "?";
        }

        // ---- 書き出し ----

        public static Data Build(KaidoNetwork net, bool withTerrain = true)
        {
            var d = new Data
            {
                kaido = Version(), unity = Application.unityVersion, date = DateTime.Now.ToString("yyyy-MM-dd HH:mm:ss"),
                sceneName = net.gameObject.scene.name, networkName = net.gameObject.name,
                network = EditorJsonUtility.ToJson(net), splines = net.splineContainer != null ? EditorJsonUtility.ToJson(net.splineContainer) : "",
                position = net.transform.position, rotation = net.transform.rotation, scale = net.transform.lossyScale,
                errors = new List<string>(recent),
            };
            var seen = new HashSet<UnityEngine.Object>();
            void Asset(UnityEngine.Object o)
            {
                if (o == null || !seen.Add(o)) return;
                string p = AssetDatabase.GetAssetPath(o);
                d.assets.Add($"{o.GetType().Name} {o.name} {AssetDatabase.AssetPathToGUID(p)} {p}");
            }
            Asset(net.material);
            foreach (var s in net.segments) if (s != null) Asset(s.material);
            foreach (var n in net.nodes) if (n != null) Asset(n.material);
            foreach (var r in net.sideLines) if (r != null) { Asset(r.material); Asset(r.prefab); }
            if (withTerrain) SampleTerrain(net, d);
            return d;
        }

        /// <summary>道路の周り（スプラインの範囲＋40m）のテレインの高さを 2m おきに。テレインが無ければ空。</summary>
        static void SampleTerrain(KaidoNetwork net, Data d)
        {
            if (Terrain.activeTerrains.Length == 0 || net.splineContainer == null) return;
            var b = new Bounds(); bool any = false;
            foreach (var sp in net.splineContainer.Splines)
                for (int k = 0; k < sp.Count; k++)
                {
                    var p = net.transform.TransformPoint((Vector3)sp[k].Position);
                    if (!any) { b = new Bounds(p, Vector3.zero); any = true; } else b.Encapsulate(p);
                }
            if (!any) return;
            b.Expand(new Vector3(80f, 0f, 80f));
            // 格子は最大 2048 マス四方（広い道路網は間隔を広げる）。道路から 60m より遠いマスは使わない
            float step = Mathf.Max(2f, Mathf.Max(b.size.x, b.size.z) / 2048f);
            int nx = Mathf.CeilToInt(b.size.x / step) + 1, nz = Mathf.CeilToInt(b.size.z / step) + 1;
            var near = new bool[nx * nz];
            int reach = Mathf.CeilToInt(60f / step);
            foreach (var sp in net.splineContainer.Splines)
            {
                float len = sp.GetLength();
                int n = Mathf.Max(2, Mathf.CeilToInt(len / step) + 1);
                for (int k = 0; k < n; k++)
                {
                    var p = net.transform.TransformPoint((Vector3)sp.EvaluatePosition(k / (float)(n - 1)));
                    int cx = Mathf.RoundToInt((p.x - b.min.x) / step), cz = Mathf.RoundToInt((p.z - b.min.z) / step);
                    for (int z = Mathf.Max(0, cz - reach); z <= Mathf.Min(nz - 1, cz + reach); z++)
                        for (int x = Mathf.Max(0, cx - reach); x <= Mathf.Min(nx - 1, cx + reach); x++) near[z * nx + x] = true;
                }
            }
            var h = new float[nx * nz]; bool hit = false; float min = float.MaxValue;
            for (int z = 0; z < nz; z++)
                for (int x = 0; x < nx; x++)
                {
                    int i = z * nx + x;
                    h[i] = float.NaN;
                    if (!near[i]) continue;
                    float y = KaidoTerrainTool.TerrainY(new Vector3(b.min.x + x * step, 0f, b.min.z + z * step));
                    if (float.IsNaN(y)) continue;
                    h[i] = y; hit = true; min = Mathf.Min(min, y);
                }
            if (!hit) return;
            var bytes = new byte[h.Length * 2];
            for (int i = 0; i < h.Length; i++)
            {
                ushort v = float.IsNaN(h[i]) ? (ushort)65535 : (ushort)Mathf.Clamp(Mathf.RoundToInt((h[i] - min) * 100f), 0, 65534);
                bytes[i * 2] = (byte)(v & 0xff); bytes[i * 2 + 1] = (byte)(v >> 8);
            }
            d.terrainOrigin = new Vector3(b.min.x, 0f, b.min.z); d.terrainStep = step; d.nx = nx; d.nz = nz; d.hMin = min; d.h16 = Convert.ToBase64String(Compress(bytes));
        }

        public static void Export(KaidoNetwork net)
        {
            if (net == null) return;
            string path = EditorUtility.SaveFilePanel(L10n.Japanese ? "不具合の報告ファイルを書き出す" : "Export bug report", "", net.gameObject.name + ".kaido.json", "json");
            if (string.IsNullOrEmpty(path)) return;
            File.WriteAllText(path, JsonUtility.ToJson(Build(net), false));
            EditorUtility.RevealInFinder(path);
        }

        // ---- 読み込み ----

        [MenuItem("Window/Kaido (load bug report)")]
        public static void ImportMenu()
        {
            string path = EditorUtility.OpenFilePanel(L10n.Japanese ? "報告ファイルを読み込む" : "Load bug report", "", "json");
            if (!string.IsNullOrEmpty(path)) Load(File.ReadAllText(path), Path.GetFileName(path));
        }

        /// <summary>報告ファイルの中身から道路網（とテレイン）を作る。offset だけ離して置く（今あるものと重ならないように）。</summary>
        public static KaidoNetwork Load(string json, string label, Vector3? offset = null)
        {
            var d = JsonUtility.FromJson<Data>(json);
            if (d == null || string.IsNullOrEmpty(d.network)) { Debug.LogError("Kaido: not a Kaido report file"); return null; }
            Vector3 off = offset ?? Vector3.zero;
            var net = KaidoGenerator.CreateNetwork();
            var container = net.splineContainer;
            EditorJsonUtility.FromJsonOverwrite(d.network, net);
            // 元のシーンの物への参照・生成物は捨てる（作り直す）
            net.splineContainer = container;
            net.generatedMesh = net.generatedColliderMesh = net.generatedMarkingsMesh = null;
            net.netId = KaidoGenerator.NewId();
            if (!string.IsNullOrEmpty(d.splines)) EditorJsonUtility.FromJsonOverwrite(d.splines, container);
            net.transform.SetPositionAndRotation(d.position + off, d.rotation);
            net.gameObject.name = (string.IsNullOrEmpty(d.networkName) ? "Kaido Network" : d.networkName) + " (" + label + ")";
            if (d.nx > 1 && d.nz > 1) { var hs = Heights(d); if (hs != null) MakeTerrain(d, hs, off, net.gameObject.name); }
            KaidoGenerator.Regenerate(net);
            Selection.activeGameObject = net.gameObject;
            if (d.errors != null && d.errors.Count > 0) Debug.Log($"Kaido report {label}: Kaido {d.kaido} / Unity {d.unity} / {d.date}\n--- errors at export ---\n" + string.Join("\n", d.errors));
            return net;
        }

        /// <summary>格子の高さからテレインを作る（解像度 513、範囲は格子の範囲）。</summary>
        /// <summary>報告ファイルの高さ（使わないマスは NaN）。無ければ null。</summary>
        static float[] Heights(Data d)
        {
            int n = d.nx * d.nz;
            if (d.heights != null && d.heights.Length == n) return d.heights;
            if (string.IsNullOrEmpty(d.h16)) return null;
            var bytes = Decompress(Convert.FromBase64String(d.h16));
            if (bytes.Length != n * 2) return null;
            var h = new float[n];
            for (int i = 0; i < n; i++) { int v = bytes[i * 2] | (bytes[i * 2 + 1] << 8); h[i] = v == 65535 ? float.NaN : d.hMin + v / 100f; }
            return h;
        }

        static byte[] Compress(byte[] data)
        {
            using (var ms = new MemoryStream())
            {
                using (var gz = new System.IO.Compression.GZipStream(ms, System.IO.Compression.CompressionLevel.Optimal)) gz.Write(data, 0, data.Length);
                return ms.ToArray();
            }
        }

        static byte[] Decompress(byte[] data)
        {
            using (var ms = new MemoryStream(data))
            using (var gz = new System.IO.Compression.GZipStream(ms, System.IO.Compression.CompressionMode.Decompress))
            using (var o = new MemoryStream()) { gz.CopyTo(o); return o.ToArray(); }
        }

        static Terrain MakeTerrain(Data d, float[] heights, Vector3 off, string name)
        {
            float sx = (d.nx - 1) * d.terrainStep, sz = (d.nz - 1) * d.terrainStep;
            float min = float.MaxValue, max = float.MinValue;
            foreach (var y in heights) if (!float.IsNaN(y)) { min = Mathf.Min(min, y); max = Mathf.Max(max, y); }
            if (min > max) return null;
            float range = Mathf.Max(1f, max - min);
            // 解像度は格子と同じかそれより細かく（粗いと路面がテレインに潜る）
            int Res = 33; while (Res < 4097 && (Res - 1) < Mathf.Max(d.nx, d.nz) - 1) Res = (Res - 1) * 2 + 1;
            var td = new TerrainData { heightmapResolution = Res, size = new Vector3(sx, range, sz) };
            var hs = new float[Res, Res];
            for (int j = 0; j < Res; j++)
                for (int i = 0; i < Res; i++)
                {
                    float fx = i / (float)(Res - 1) * (d.nx - 1), fz = j / (float)(Res - 1) * (d.nz - 1);
                    int x0 = Mathf.Min((int)fx, d.nx - 2), z0 = Mathf.Min((int)fz, d.nz - 2);
                    float tx = fx - x0, tz = fz - z0;
                    float H(int x, int z) { float v = heights[z * d.nx + x]; return float.IsNaN(v) ? min : v; }
                    float y = Mathf.Lerp(Mathf.Lerp(H(x0, z0), H(x0 + 1, z0), tx), Mathf.Lerp(H(x0, z0 + 1), H(x0 + 1, z0 + 1), tx), tz);
                    hs[j, i] = (y - min) / range;
                }
            td.SetHeights(0, 0, hs);
            var go = Terrain.CreateTerrainGameObject(td);
            go.name = name + " Terrain";
            go.transform.position = d.terrainOrigin + new Vector3(off.x, min + off.y, off.z);
            Undo.RegisterCreatedObjectUndo(go, "Load Kaido report");
            return go.GetComponent<Terrain>();
        }
    }
}
