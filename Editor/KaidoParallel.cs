using System.Collections.Generic;
using Unity.Mathematics;
using UnityEditor;
using UnityEngine;
using UnityEngine.Splines;

namespace KaidoTool.Editor
{
    /// <summary>
    /// 平行な区間と沿道の線の「区間への従属」を保つ処理。
    /// - 平行な区間: SegmentSettings.parallelOf の区間から parallelOffset だけ横にずらした形に点を作り直す。
    ///   それ自体は普通の区間なので、交差点につなげたり沿道の線の親になったりできる。交差点につながった端の点は動かさない。
    /// - 区間の分割・削除のとき、沿道の線（割合で持つ範囲）と平行の親子関係を付け替える。
    /// </summary>
    public static class KaidoParallel
    {
        const float KnotSpacing = 8f;

        /// <summary>
        /// 親の区間から平行な区間を作る。offset は親の中心線からの横位置（正で親の進行方向の右）。
        /// その側にもう平行な区間があれば新しく作らず、その区間の横位置と一方通行を合わせて返す（何本も重ならないように）。
        /// </summary>
        public static int Create(KaidoNetwork net, int host, float offset, KaidoNetwork.OneWay oneWay)
        {
            var container = net.splineContainer;
            Undo.RecordObject(net, "Add parallel road");
            Undo.RecordObject(container, "Add parallel road");
            KaidoNodes.SyncSegments(net);
            for (int j = 0; j < net.segments.Count; j++)
            {
                var sj = net.segments[j];
                if (sj == null || sj.parallelOf != host || (sj.parallelOffset < 0f) != (offset < 0f)) continue;
                sj.parallelOffset = offset; sj.oneWay = oneWay;
                Rebuild(net);
                EditorUtility.SetDirty(net); EditorUtility.SetDirty(container);
                return j;
            }
            container.AddSpline(new Spline());
            int idx = container.Splines.Count - 1;
            KaidoNodes.SyncSegments(net);
            var seg = KaidoNodes.CloneSegment(net.segments[host]);
            seg.name = string.IsNullOrEmpty(net.segments[host].name) ? "" : net.segments[host].name + " 平行";
            seg.parallelOf = host; seg.parallelOffset = offset; seg.oneWay = oneWay;
            net.segments[idx] = seg;
            Rebuild(net);
            // 親が閉じた輪（始点と終点だけの継ぎ目）なら、平行な区間も始点と終点を継いで輪にする（端が 2 つ重なったまま残さない）
            var ringA = KaidoNodes.FindArm(net, host, false, out var ringNode);
            if (ringA != null && ringNode.arms.Count == 2 && ringNode.arms.Exists(a => a.spline == host && a.end) && container.Splines[idx].Count >= 2)
            {
                var c = container.Splines[idx];
                var nd = new KaidoNetwork.Node { position = (Vector3)c[0].Position };
                nd.arms.Add(KaidoNetwork.Arm.Create(idx, false, KaidoNetwork.ArmKind.Through));
                nd.arms.Add(KaidoNetwork.Arm.Create(idx, true, KaidoNetwork.ArmKind.Through));
                net.nodes.Add(nd);
                KaidoNodes.SyncNodes(net);
            }
            EditorUtility.SetDirty(net); EditorUtility.SetDirty(container);
            return idx;
        }

        /// <summary>全ての平行な区間の点を親から作り直す。変化が無ければ触らない（シーンを汚さない）。</summary>
        public static void Rebuild(KaidoNetwork net)
        {
            var container = net.splineContainer;
            if (container == null) return;
            var splines = container.Splines;
            for (int i = 0; i < net.segments.Count && i < splines.Count; i++)
            {
                var seg = net.segments[i];
                if (seg == null || seg.parallelOf < 0) continue;
                if (seg.parallelOf >= splines.Count || seg.parallelOf == i || net.Segment(seg.parallelOf)?.parallelOf == i) { seg.parallelOf = -1; continue; }
                var host = splines[seg.parallelOf];
                if (host.Count < 2) continue;
                var pts = OffsetPoints(host, seg.parallelOffset);
                var sp = splines[i];
                bool pinStart = KaidoNodes.FindArm(net, i, false, out _) != null && sp.Count > 0;
                bool pinEnd = KaidoNodes.FindArm(net, i, true, out _) != null && sp.Count > 0;
                if (pinStart) pts[0] = (Vector3)sp[0].Position;
                if (pinEnd) pts[pts.Count - 1] = (Vector3)sp[sp.Count - 1].Position;
                if (Same(sp, pts)) continue;
                // 親から計算する派生データなので Undo に記録しない（記録すると Ctrl+Z のたびに作り直しが積まれ、親の操作まで戻れなくなる）
                sp.Clear();
                foreach (var p in pts) sp.Add(new BezierKnot((float3)p), TangentMode.AutoSmooth);
                EditorUtility.SetDirty(container);
            }
        }

        static List<Vector3> OffsetPoints(Spline host, float offset)
        {
            float len = host.GetLength();
            int n = Mathf.Max(2, Mathf.CeilToInt(len / KnotSpacing) + 1);
            var pts = new List<Vector3>(n);
            for (int k = 0; k < n; k++)
            {
                float d = len * k / (n - 1);
                float t = host.ConvertIndexUnit(d, PathIndexUnit.Distance, PathIndexUnit.Normalized);
                var p = host.EvaluatePosition(t);
                // 向きは前後 0.5m の点を結ぶ向き（接線は柔らかさ 0 の点で長さ 0 になり、向きが決まらない。角では前後の向きの間）
                Vector3 pa = (Vector3)host.EvaluatePosition(host.ConvertIndexUnit(Mathf.Max(0f, d - 0.5f), PathIndexUnit.Distance, PathIndexUnit.Normalized));
                Vector3 pb = (Vector3)host.EvaluatePosition(host.ConvertIndexUnit(Mathf.Min(len, d + 0.5f), PathIndexUnit.Distance, PathIndexUnit.Normalized));
                Vector3 f = pb - pa; f.y = 0f;
                if (f.sqrMagnitude < 1e-8f) { f = (Vector3)host.EvaluateTangent(t); f.y = 0f; }
                if (f.sqrMagnitude < 1e-8f) f = Vector3.forward;
                Vector3 right = Vector3.Cross(Vector3.up, f.normalized);
                pts.Add((Vector3)p + right * offset);
            }
            return pts;
        }

        static bool Same(Spline sp, List<Vector3> pts)
        {
            if (sp.Count != pts.Count) return false;
            for (int k = 0; k < pts.Count; k++) if (Vector3.Distance((Vector3)sp[k].Position, pts[k]) > 1e-3f) return false;
            return true;
        }

        // ---- 分割・削除への追従 ----

        /// <summary>区間 s を距離 D（全長 L）で s と s2 に分けたあと。沿道の線を割合で付け替え、平行の親子は解除する。</summary>
        public static void OnSplit(KaidoNetwork net, int s, int s2, float D, float L)
        {
            if (L <= 1e-3f) return;
            float L1 = Mathf.Max(1e-3f, D), L2 = Mathf.Max(1e-3f, L - D);
            var add = new List<KaidoNetwork.SideLine>();
            foreach (var r in net.sideLines)
            {
                if (r.spline != s) continue;
                float a = r.from * L, b = r.to * L;
                if (b <= D) { r.from = a / L1; r.to = b / L1; }
                else if (a >= D) { r.spline = s2; r.from = (a - D) / L2; r.to = (b - D) / L2; }
                else
                {
                    var c = JsonUtility.FromJson<KaidoNetwork.SideLine>(JsonUtility.ToJson(r));
                    r.from = a / L1; r.to = 1f;
                    c.spline = s2; c.from = 0f; c.to = (b - D) / L2;
                    add.Add(c);
                }
            }
            net.sideLines.AddRange(add);
            // 路面の塗りも同じく付け替える（付け替えないと前半の割合のまま前半だけに縮んで残る）
            if (net.roadPaints != null)
            {
                var addP = new List<KaidoNetwork.RoadPaint>();
                foreach (var r in net.roadPaints)
                {
                    if (r == null || r.spline != s) continue;
                    float a = r.from * L, b = r.to * L;
                    if (b <= D) { r.from = a / L1; r.to = b / L1; }
                    else if (a >= D) { r.spline = s2; r.from = (a - D) / L2; r.to = (b - D) / L2; }
                    else
                    {
                        var c = JsonUtility.FromJson<KaidoNetwork.RoadPaint>(JsonUtility.ToJson(r));
                        r.from = a / L1; r.to = 1f;
                        c.spline = s2; c.from = 0f; c.to = (b - D) / L2;
                        addP.Add(c);
                    }
                }
                net.roadPaints.AddRange(addP);
            }
            // 橋の範囲も割合で付け替える（前半は s、後半は s2。s2 の設定は s の複製なので作り直す）
            if (s < net.segments.Count && s2 < net.segments.Count && net.segments[s].bridges != null)
            {
                var all = new List<Vector2>(net.segments[s].bridges);
                net.segments[s].bridges = new List<Vector2>(); net.segments[s2].bridges = new List<Vector2>();
                foreach (var r in all)
                {
                    float a = r.x * L, b = r.y * L;
                    if (a < D) net.segments[s].bridges.Add(new Vector2(a / L1, Mathf.Min(b, D) / L1));
                    if (b > D) net.segments[s2].bridges.Add(new Vector2(Mathf.Max(a - D, 0f) / L2, (b - D) / L2));
                }
            }
            // 平行な区間の親が分かれたら（または平行な区間自体が分かれたら）従属を解除して普通の区間にする
            foreach (var seg in net.segments)
                if (seg != null && (seg.parallelOf == s)) seg.parallelOf = -1;
            if (s < net.segments.Count) net.segments[s].parallelOf = -1;
            if (s2 < net.segments.Count) net.segments[s2].parallelOf = -1;
        }

        /// <summary>区間 removed を消したあと。沿道の線を消すか番号を詰め、平行の親を付け替える。</summary>
        public static void OnRemoved(KaidoNetwork net, int removed)
        {
            net.sideLines.RemoveAll(r => r.spline == removed);
            foreach (var r in net.sideLines) if (r.spline > removed) r.spline--;
            foreach (var seg in net.segments)
            {
                if (seg == null) continue;
                if (seg.parallelOf == removed) seg.parallelOf = -1;
                else if (seg.parallelOf > removed) seg.parallelOf--;
            }
        }

        /// <summary>一方通行の区間につながる枝の「一方通行」標識を区間の向きから決める。</summary>
        public static void SyncOneWayArms(KaidoNetwork net)
        {
            foreach (var node in net.nodes)
                foreach (var a in node.arms)
                {
                    var ow = net.SegmentOneWay(a.spline);
                    if (ow == KaidoNetwork.OneWay.None) continue;
                    // 始点側の枝で始点→終点（Forward）なら、交差点から区間へ出ていく向き = 一方通行の標識
                    bool outward = (ow == KaidoNetwork.OneWay.Forward) != a.end;
                    a.oneWay = true; a.oneWayOut = outward;
                }
        }

        /// <summary>この枝から交差点へ車が向かってくるか（一方通行で出ていく側の枝なら false）。</summary>
        public static bool Approaching(KaidoNetwork net, KaidoNetwork.Arm a)
        {
            var ow = net.SegmentOneWay(a.spline);
            if (ow == KaidoNetwork.OneWay.None) return true;
            return (ow == KaidoNetwork.OneWay.Forward) == a.end;
        }
    }
}
