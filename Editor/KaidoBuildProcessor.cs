using System.Collections.Generic;
using UnityEditor;
using UnityEditor.Build;
using UnityEditor.Build.Reporting;
using UnityEngine;
using UnityEngine.SceneManagement;

namespace KaidoTool.Editor
{
    /// <summary>
    /// ビルド（VRChat のアップロード）とプレイモードのときだけ、ビルド用のシーンのコピーで道路網のメッシュを区画に切り分ける。
    /// 保存したシーンとエディタ上の道路網は変えない（NDMF と同じ考え方）。カメラに映らない区画は描かれなくなる。
    /// - 対象: 信号の子（1 枚のメッシュ）。路面・区画線・沿道・コライダーは区間・交差点ごとの子のまま（最適化した写しに替えるだけ）
    /// - 区画は chunkSize 四方（原点基準）。道路網がその 1.5 倍より小さければ分けない
    /// - 焼いたライトマップ（lightmapIndex / scaleOffset）は区画に引き継ぐ（UV2 はそのまま写すので同じ場所を指す）
    /// - 見た目用の区画は CPU 側のコピーを持たない（UploadMeshData(true)）。コライダー用は読めるまま
    /// </summary>
    public class KaidoBuildProcessor : IProcessSceneWithReport
    {
        public int callbackOrder => -1000;   // VRChat SDK が IEditorOnly（KaidoNetwork）を外すより前

        static readonly string[] Kinds =
        {
            KaidoNetwork.MeshChildName, KaidoNetwork.MarkingsChildName, KaidoNetwork.RoadsideChildName,
            KaidoNetwork.SignalsChildName, KaidoNetwork.ColliderChildName, KaidoNetwork.RoadsideColliderChildName,
        };

        public void OnProcessScene(Scene scene, BuildReport report)
        {
            int chunks = 0, merged = 0;
            foreach (var root in scene.GetRootGameObjects())
                foreach (var net in root.GetComponentsInChildren<KaidoNetwork>(true))
                {
                    chunks += Split(net);
                    merged += Merge(net, KaidoNetwork.SignsChildName, true);
                    merged += Merge(net, KaidoNetwork.AttachmentsChildName, false);
                }
            if (chunks + merged > 0) Debug.Log($"Kaido: {chunks} road chunk(s), {merged} merged sign/attachment mesh(es) for {(report != null ? "build" : "play mode")}");
        }

        /// <summary>
        /// childName の下のプレハブ（標識・付属物）を、区画ごとに 1 つのメッシュにまとめる。マテリアルごとにサブメッシュ 1 つ。
        /// atlas なら、テクスチャを持つマテリアル（標識の板）の画像を 1 枚にまとめ、UV をその中に付け替えて 1 つのマテリアルにする
        /// （種類の違う標識も 1 回の描画）。まとめた画像は DXT5 に圧縮してミップマップを付ける。作ったメッシュの数を返す。
        /// 読めないメッシュ（Read/Write が無効のモデルなど）のレンダラーはそのまま残す。
        /// </summary>
        public static int Merge(KaidoNetwork net, string childName, bool atlas)
        {
            var root = net.transform.Find(childName);
            if (root == null) return 0;
            var items = new List<(MeshRenderer r, Mesh mesh, Material mat)>();
            foreach (var r in root.GetComponentsInChildren<MeshRenderer>(true))
            {
                var mf = r.GetComponent<MeshFilter>();
                if (mf == null || mf.sharedMesh == null || !mf.sharedMesh.isReadable || r.sharedMaterials.Length != 1 || r.sharedMaterial == null) continue;
                if (r.GetComponentInParent<LODGroup>(true) != null) continue;   // LOD の付いたプレハブ（木など）はまとめない（まとめると全部の段が同時に描かれる）
                items.Add((r, mf.sharedMesh, r.sharedMaterial));
            }
            if (items.Count < 2) return 0;

            // 板の画像を 1 枚に（読めない圧縮画像は一度描き写す）。シェーダーごとに 1 枚（表と裏で別のシェーダー）。
            // 同じ画像は 1 回だけ詰めるので、表と裏が同じ画像を使っても画像は増えない
            var rects = new Dictionary<Texture, Rect>();
            var atlasOf = new Dictionary<Shader, Material>();
            Texture2D sheet = null;
            if (atlas)
            {
                var texs = new List<Texture>();
                foreach (var it in items) if (it.mat.mainTexture != null && !texs.Contains(it.mat.mainTexture)) texs.Add(it.mat.mainTexture);
                if (texs.Count >= 2)
                {
                    var readable = new Texture2D[texs.Count];
                    for (int i = 0; i < texs.Count; i++) readable[i] = Readable(texs[i]);
                    sheet = new Texture2D(2, 2, TextureFormat.RGBA32, true) { name = net.name + " sign atlas" };
                    var uv = sheet.PackTextures(readable, 4, 2048, false);
                    foreach (var t in readable) Object.DestroyImmediate(t);
                    sheet.wrapMode = TextureWrapMode.Clamp;
                    EditorUtility.CompressTexture(sheet, TextureFormat.DXT5, TextureCompressionQuality.Best);
                    for (int i = 0; i < texs.Count; i++) rects[texs[i]] = uv[i];
                    foreach (var it in items)
                    {
                        if (it.mat.mainTexture == null || atlasOf.ContainsKey(it.mat.shader)) continue;
                        atlasOf[it.mat.shader] = new Material(it.mat) { name = net.name + " signs " + it.mat.shader.name, mainTexture = sheet, mainTextureScale = Vector2.one, mainTextureOffset = Vector2.zero };
                    }
                }
            }

            // 区画ごと → マテリアルごとにまとめる
            float size = net.chunkSize;
            var groups = new Dictionary<Vector2Int, Dictionary<Material, List<CombineInstance>>>();
            var temp = new List<Mesh>();
            Matrix4x4 toRoot = root.worldToLocalMatrix;
            foreach (var (r, mesh, mat) in items)
            {
                Vector3 local = net.transform.InverseTransformPoint(r.transform.position);
                var cell = size > 0f ? new Vector2Int(Mathf.FloorToInt(local.x / size), Mathf.FloorToInt(local.z / size)) : Vector2Int.zero;
                Material key = mat; Mesh src = mesh;
                if (mat.mainTexture != null && rects.TryGetValue(mat.mainTexture, out var rc) && atlasOf.TryGetValue(mat.shader, out var am))
                {
                    key = am;
                    src = Object.Instantiate(mesh); temp.Add(src);
                    var uvs = src.uv;
                    for (int i = 0; i < uvs.Length; i++) uvs[i] = new Vector2(rc.x + uvs[i].x * rc.width, rc.y + uvs[i].y * rc.height);
                    src.uv = uvs;
                }
                if (!groups.TryGetValue(cell, out var byMat)) groups[cell] = byMat = new Dictionary<Material, List<CombineInstance>>();
                if (!byMat.TryGetValue(key, out var list)) byMat[key] = list = new List<CombineInstance>();
                list.Add(new CombineInstance { mesh = src, transform = toRoot * r.transform.localToWorldMatrix });
            }

            var flags = GameObjectUtility.GetStaticEditorFlags(root.gameObject);
            int made = 0;
            foreach (var kv in groups)
            {
                var mats = new List<Material>(); var parts = new List<CombineInstance>();
                foreach (var m in kv.Value)
                {
                    var part = new Mesh { indexFormat = UnityEngine.Rendering.IndexFormat.UInt32 };
                    part.CombineMeshes(m.Value.ToArray(), true, true);
                    temp.Add(part);
                    mats.Add(m.Key); parts.Add(new CombineInstance { mesh = part, transform = Matrix4x4.identity });
                }
                var combined = new Mesh { name = $"{childName} {kv.Key.x},{kv.Key.y}", indexFormat = UnityEngine.Rendering.IndexFormat.UInt32 };
                combined.CombineMeshes(parts.ToArray(), false, false);
                combined.RecalculateBounds();
                combined.UploadMeshData(true);
                var go = new GameObject(combined.name);
                go.transform.SetParent(root, false);
                go.layer = root.gameObject.layer;
                GameObjectUtility.SetStaticEditorFlags(go, flags);
                go.AddComponent<MeshFilter>().sharedMesh = combined;
                go.AddComponent<MeshRenderer>().sharedMaterials = mats.ToArray();
                made++;
            }
            foreach (var m in temp) Object.DestroyImmediate(m);
            // まとめた元のレンダラーを消す（標識・付属物の GameObject ごと。まとめなかった物は残す）
            var done = new HashSet<GameObject>();
            foreach (var (r, _, _) in items) done.Add(r.gameObject);
            for (int i = root.childCount - 1; i >= 0; i--)
            {
                var c = root.GetChild(i).gameObject;
                if (c.name.StartsWith(childName + " ")) continue;   // 今作ったもの
                bool all = true;
                foreach (var r in c.GetComponentsInChildren<MeshRenderer>(true)) if (!done.Contains(r.gameObject)) { all = false; break; }
                if (all) Object.DestroyImmediate(c);
                else foreach (var r in c.GetComponentsInChildren<MeshRenderer>(true)) if (done.Contains(r.gameObject)) { Object.DestroyImmediate(r.GetComponent<MeshFilter>()); Object.DestroyImmediate(r); }
            }
            return made;
        }

        /// <summary>圧縮されていて読めない画像を、描き写して読める RGBA32 にする。</summary>
        static Texture2D Readable(Texture src)
        {
            var rt = RenderTexture.GetTemporary(src.width, src.height, 0, RenderTextureFormat.ARGB32, RenderTextureReadWrite.sRGB);
            Graphics.Blit(src, rt);
            var prev = RenderTexture.active; RenderTexture.active = rt;
            var t = new Texture2D(src.width, src.height, TextureFormat.RGBA32, false);
            t.ReadPixels(new Rect(0, 0, src.width, src.height), 0, 0); t.Apply();
            RenderTexture.active = prev; RenderTexture.ReleaseTemporary(rt);
            return t;
        }

        /// <summary>生成メッシュの写しの頂点の並びを最適化する（エディタでは作り直しを速くするため最適化していない）。</summary>
        static Mesh Optimized(Mesh src)
        {
            var m = Object.Instantiate(src);
            m.name = src.name;
            MeshUtility.Optimize(m);
            return m;
        }

        /// <summary>区間・交差点ごとの部品の子 1 つのメッシュを、頂点の並びを最適化した写しに替える（まとめない・分けない。static の印はそのまま）。</summary>
        static void OptimizePart(Transform t)
        {
            var mf = t.GetComponent<MeshFilter>();
            var mc = t.GetComponent<MeshCollider>();
            Mesh src = mf != null ? mf.sharedMesh : mc != null ? mc.sharedMesh : null;
            if (src == null || !src.isReadable) return;
            var opt = Optimized(src);
            if (mf != null && mf.sharedMesh == src) mf.sharedMesh = opt;
            if (mc != null && mc.sharedMesh == src) mc.sharedMesh = opt;
        }

        /// <summary>道路網 1 つの生成メッシュを区画に分ける。作った区画の数を返す。
        /// 区間・交差点ごとの部品の子（路面・区画線・沿道・当たり判定）はまとめず、最適化した写しに替えるだけ（静的バッチに任せる）。
        /// 区画に分けるのは、まとめ役が自分で 1 枚のメッシュを持つ物（信号機、部品に分ける前の古いシーン）。</summary>
        public static int Split(KaidoNetwork net)
        {
            float size = net.chunkSize;
            int made = 0;
            foreach (var kind in Kinds)
            {
                var t = net.transform.Find(kind);
                if (t == null) continue;
                foreach (Transform c in t) if (c.name.StartsWith(kind + " ")) OptimizePart(c);
                if (size <= 0f) continue;
                var mf = t.GetComponent<MeshFilter>();
                var mr = t.GetComponent<MeshRenderer>();
                var mc = t.GetComponent<MeshCollider>();
                Mesh src = mf != null ? mf.sharedMesh : mc != null ? mc.sharedMesh : null;
                if (src == null || !src.isReadable) continue;
                src = Optimized(src);
                var b = src.bounds;
                if (Mathf.Max(b.size.x, b.size.z) <= size * 1.5f)
                {
                    if (mf != null) mf.sharedMesh = src;
                    if (mc != null) mc.sharedMesh = src;
                    continue;
                }

                var flags = GameObjectUtility.GetStaticEditorFlags(t.gameObject);
                foreach (var (cell, part) in KaidoGenerator.SplitMesh(src, size))
                {
                    var go = new GameObject($"{kind} {cell.x},{cell.y}");
                    go.layer = t.gameObject.layer;
                    go.transform.SetParent(t, false);
                    GameObjectUtility.SetStaticEditorFlags(go, flags);
                    if (mf != null && mr != null)
                    {
                        go.AddComponent<MeshFilter>().sharedMesh = part;
                        var r = go.AddComponent<MeshRenderer>();
                        r.sharedMaterials = mr.sharedMaterials;
                        r.shadowCastingMode = mr.shadowCastingMode;
                        r.receiveShadows = mr.receiveShadows;
                        r.lightProbeUsage = mr.lightProbeUsage;
                        r.reflectionProbeUsage = mr.reflectionProbeUsage;
                        r.lightmapIndex = mr.lightmapIndex;
                        r.lightmapScaleOffset = mr.lightmapScaleOffset;
                    }
                    if (mc != null) go.AddComponent<MeshCollider>().sharedMesh = part;
                    part.UploadMeshData(mc == null);   // 見た目だけなら CPU 側のコピーを捨てる
                    made++;
                }
                if (mr != null) Object.DestroyImmediate(mr);
                if (mf != null) Object.DestroyImmediate(mf);
                if (mc != null) Object.DestroyImmediate(mc);
            }
            return made;
        }
    }
}
