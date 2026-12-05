using System.Collections.Generic;
using UnityEditor;
using UnityEngine;
using Sample = KaidoTool.Editor.KaidoMeshBuilder.Sample;

namespace KaidoTool.Editor
{
    /// <summary>沿道の種類「プレハブ」: プレハブのインスタンスを道路に沿って並べる。メッシュはプレハブと共有される。</summary>
    public static class KaidoAttachments
    {
        internal const float PrefabR = 0.3f;   // プレハブを柵などに重ねないときの半径（大きさは知らないので標識ほど）

        /// <summary>
        /// 街路樹の木（植えますの真ん中、土の面の高さ）と、プレハブを入れたバス停の標識。位置は沿道のメッシュと同じ式。
        /// 木のプレハブが空なら、基本図形で作った木（KaidoData/Prefabs/StreetTree.prefab）を使う。
        /// </summary>
        static void PlaceSpecial(KaidoNetwork net, KaidoNetwork.SideLine r, List<Sample> strip, float width, GameObject parent, KaidoFoot foot, ref int index)
        {
            var counter = new int[] { index };
            try { PlaceSpecialInner(net, r, strip, width, parent, foot, counter); } finally { index = counter[0]; }
        }

        static void PlaceSpecialInner(KaidoNetwork net, KaidoNetwork.SideLine r, List<Sample> strip, float width, GameObject parent, KaidoFoot foot, int[] counter)
        {
            float len = net.splineContainer.Splines[r.spline].GetLength();
            float from = Mathf.Max(Mathf.Min(r.from, r.to) * len, strip[0].distance), to = Mathf.Min(Mathf.Max(r.from, r.to) * len, strip[strip.Count - 1].distance);
            if (to - from < 0.5f) return;
            int sgn = r.left ? -1 : 1;
            float half = width * 0.5f, baseOff = KaidoSideLines.BaseOf(net, r);
            void Put(GameObject prefab, float d, float x, float y, Vector3 faceDir)
            {
                KaidoMeshBuilder.ShiftSide = sgn;
                KaidoMeshBuilder.Interpolate(strip, d, out Vector3 pos, out Vector3 fwd, out Vector3 right, out Vector3 up);
                KaidoMeshBuilder.ShiftSide = 0;
                var go = (GameObject)PrefabUtility.InstantiatePrefab(prefab, parent.transform);
                go.name = prefab.name + "_" + (counter[0]++);
                Vector3 at = pos + right * (sgn * (half + x)) + Vector3.up * y;
                { KaidoStandPlace.Foot(foot, at, float.NaN, 0f, out float fy); at.y = fy; }   // 根元を面（植えますの土・歩道・テレイン）に合わせる
                go.transform.localPosition = at;
                Vector3 f = faceDir.sqrMagnitude > 0f ? faceDir : fwd; f.y = 0f;
                go.transform.localRotation = Quaternion.LookRotation(f.normalized, Vector3.up);
            }
            if (r.type == KaidoNetwork.RoadsideType.StreetTree)
            {
                var prefab = r.prefab != null ? r.prefab : DefaultTreePrefab();
                if (prefab == null) return;
                // 木の向きは少しずつ回す（同じ形が並んで見えないように）
                int k = 0;
                foreach (float d in KaidoSideLines.TreeCenters(net, r, len, from, to))
                {
                    KaidoMeshBuilder.Interpolate(strip, d, out _, out Vector3 fwd, out _, out _);
                    Put(prefab, d, baseOff + KaidoSideLines.TreeLat(r), KaidoRoadside.WalkTop - KaidoRoadside.PitDepth, Quaternion.Euler(0f, 67f * k++, 0f) * fwd);
                }
                return;
            }
            // バス停の待合所（プレハブ）: 標識（沿道のメッシュが描く）の後ろに、同じ道に沿った位置で。位置は KaidoBusBays.SignSpot
            if (r.prefab == null) return;
            int dir = r.left ? +1 : -1;
            if (!KaidoBusBays.SignSpot(net, r, strip, len, half, out float dSign, out _, out float shelter, out bool onWalk)) return;
            KaidoMeshBuilder.Interpolate(strip, dSign, out _, out Vector3 fw, out _, out _);
            Put(r.prefab, dSign, shelter, onWalk ? KaidoRoadside.WalkTop : 0f, fw * dir);
        }

        /// <summary>基本図形で作った仮の街路樹（幹と 2 つの丸い葉、高さ約 5.5m）。一度作ったら同じプレハブを使う。</summary>
        public static GameObject DefaultTreePrefab()
        {
            string path = KaidoDecals.PrefabFolder + "/StreetTree.prefab";
            var existing = AssetDatabase.LoadAssetAtPath<GameObject>(path);
            if (existing != null) return existing;
            System.IO.Directory.CreateDirectory(KaidoDecals.PrefabFolder);
            var root = new GameObject("StreetTree");
            GameObject Part(PrimitiveType t, Vector3 p, Vector3 s, Color c)
            {
                var g = GameObject.CreatePrimitive(t);
                Object.DestroyImmediate(g.GetComponent<Collider>());
                g.transform.SetParent(root.transform, false);
                g.transform.localPosition = p; g.transform.localScale = s;
                g.GetComponent<MeshRenderer>().sharedMaterial = KaidoRoadside.MaterialFor(c);
                return g;
            }
            Part(PrimitiveType.Cylinder, new Vector3(0f, 1.6f, 0f), new Vector3(0.22f, 1.6f, 0.22f), new Color(0.36f, 0.26f, 0.18f));
            Part(PrimitiveType.Sphere, new Vector3(0f, 3.9f, 0f), new Vector3(2.6f, 2.3f, 2.6f), new Color(0.3f, 0.48f, 0.22f));
            Part(PrimitiveType.Sphere, new Vector3(0.3f, 4.9f, -0.2f), new Vector3(1.8f, 1.6f, 1.8f), new Color(0.34f, 0.53f, 0.25f));
            var prefab = PrefabUtility.SaveAsPrefabAsset(root, path);
            Object.DestroyImmediate(root);
            return prefab;
        }

        /// <summary>strips / splines / widths は区画線と同じく交差点の手前で止めたストリップと、その区間番号・幅。</summary>
        public static void Rebuild(KaidoNetwork net, List<List<Sample>> strips, List<int> splines, List<float> widths, KaidoRoadCover cover = null, KaidoFoot foot = null)
        {
            var parentT = net.transform.Find(KaidoNetwork.AttachmentsChildName);
            bool any = false;
            foreach (var r in net.sideLines)
                if (r != null && ((r.type == KaidoNetwork.RoadsideType.Prefab && r.prefab != null) || r.type == KaidoNetwork.RoadsideType.StreetTree
                    || (r.type == KaidoNetwork.RoadsideType.BusStop && r.prefab != null))) { any = true; break; }
            if (!any)
            {
                if (parentT != null) Object.DestroyImmediate(parentT.gameObject);
                return;
            }

            GameObject parent;
            if (parentT == null)
            {
                parent = new GameObject(KaidoNetwork.AttachmentsChildName);
                parent.transform.SetParent(net.transform, false);
            }
            else
            {
                parent = parentT.gameObject;
                for (int i = parent.transform.childCount - 1; i >= 0; i--)
                    Object.DestroyImmediate(parent.transform.GetChild(i).gameObject);
            }

            var bySpline = new Dictionary<int, int>();
            for (int si = 0; si < splines.Count; si++) bySpline[splines[si]] = si;
            int index = 0;
            if (foot == null) foot = new KaidoFoot(net);
            if (cover == null) { cover = new KaidoRoadCover(); cover.AddRoad(KaidoGenerator.RoadMesh(net)); }   // 車道の上（道路が近い・重なる所）には立てない
            foreach (var r in net.sideLines)
            {
                if (r == null) continue;
                if (r.type == KaidoNetwork.RoadsideType.StreetTree || r.type == KaidoNetwork.RoadsideType.BusStop)
                {
                    if (bySpline.TryGetValue(r.spline, out int ti) && strips[ti] != null && strips[ti].Count >= 2) PlaceSpecial(net, r, strips[ti], widths[ti], parent, foot, ref index);
                    continue;
                }
                if (r.type != KaidoNetwork.RoadsideType.Prefab || r.prefab == null) continue;
                if (!bySpline.TryGetValue(r.spline, out int si)) continue;
                var strip = strips[si];
                if (strip == null || strip.Count < 2) continue;
                float len = net.splineContainer.Splines[r.spline].GetLength();
                float half = widths[si] * 0.5f, spacing = r.size > 0f ? r.size : 10f;
                int sgn = r.left ? -1 : 1;
                foreach (var piece in KaidoSideLines.Bases(net, r.spline, r.left, r.layer, Mathf.Min(r.from, r.to), Mathf.Max(r.from, r.to)))
                {
                    float from = Mathf.Max(piece.a * len, strip[0].distance), to = Mathf.Min(piece.b * len, strip[strip.Count - 1].distance);
                    if (to - from < 0.3f) continue;
                    // 同じ所の柵・植え込みなどにかかるなら、その外へ（点で立つ物の規則。プレハブの大きさは知らないので半径 PrefabR とみなす）
                    float lat = sgn * (half + KaidoStandPlace.ClearOfLines(net, r.spline, r.left, from, to, piece.base_ + r.offset, PrefabR, r));
                    // 範囲の中に、両端から半間隔あけて並べる。横断歩道の歩く帯に当たった物はずらす（置けなければ置かない）
                    int n = Mathf.Max(1, Mathf.FloorToInt((to - from) / spacing + 0.5f));
                    float step = (to - from) / n;
                    var ds = new List<float>();
                    for (int k = 0; k < n; k++) ds.Add(from + step * (k + 0.5f));
                    ds = KaidoWalkBands.Along(net, KaidoWalkBands.OnStrip(strip, lat), ds, from, to);
                    foreach (float d in ds)
                    {
                        if (!KaidoRoadside.BuiltAt(net, r, d)) continue;   // 橋の範囲で欄干の外（床版の無い所）には置かない（沿道の線と同じ規則）
                        KaidoMeshBuilder.ShiftSide = sgn;   // 右左折車線・幅の変化で縁が動いた分
                        KaidoMeshBuilder.Interpolate(strip, d, out Vector3 pos, out Vector3 fwd, out Vector3 right, out Vector3 up);
                        KaidoMeshBuilder.ShiftSide = 0;
                        Vector3 at = pos + right * lat;
                        Vector3 outw = right; outw.y = 0f; outw = outw.normalized * sgn;
                        if (!float.IsNaN(cover.Height(at + outw * 0.15f, 1f))) { KaidoDiag.Hit("prefab.skipped", at); continue; }   // ほかの道の車道の上（自分の車道の縁から 0.15m 外で見る）
                        { KaidoStandPlace.Foot(foot, at, float.NaN, 0f, out float fy); at.y = fy; }   // 根元を面（歩道・テレイン）に合わせる
                        Vector3 dir = sgn < 0 ? -fwd : fwd;   // +X が道路の外側になる向き
                        var go = (GameObject)PrefabUtility.InstantiatePrefab(r.prefab, parent.transform);
                        go.name = r.prefab.name + "_" + (index++);
                        go.transform.localPosition = at;
                        go.transform.localRotation = Quaternion.LookRotation(dir, up);
                    }
                }
            }
        }
    }
}
