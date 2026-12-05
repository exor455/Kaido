using UnityEngine;
using UnityEngine.Splines;
using RT = KaidoTool.KaidoNetwork.RoadsideType;
using SideLine = KaidoTool.KaidoNetwork.SideLine;

namespace KaidoTool.Editor
{
    /// <summary>
    /// 点で立つ物（照明・電柱・カーブミラー・プレハブ・標識・信号の柱）を、同じ所の線の物（柵・壁・植え込みなど、踏める面でない沿道の線）に重ねない規則。
    /// 重なるなら、その線の物の外（道路から遠い側）へ出す。避け方はこの 1 つの関数で決める。
    /// </summary>
    public static class KaidoStandPlace
    {
        const float Gap = 0.03f;   // 線の物の面から柱の面まで

        /// <summary>
        /// 柱を立てられるか（車道にかからない）: 元の高さでも、根元を置く面の高さ（foot。その所の車道の高さ KaidoFoot.RoadLevel から探す）で
        /// 柱の高さの範囲（根元の 1m 下〜3m 上）でも、水平 r 以内に車道が無い。
        /// 標識・信号の柱が同じ規則で使う（中心線の高さだけで見ると、高さの違う交差点の面や上を通る車道を見落とす）。
        /// </summary>
        public static bool RoadFree(KaidoRoadCover cover, KaidoFoot foot, Vector3 p, float r)
        {
            if (!cover.Clear(p, r)) return false;
            if (foot != null) { Foot(foot, p, float.NaN, KaidoDecals.PoleBury, out float y); p.y = y; }
            return cover.Clear(p, r) && cover.Clear(p + Vector3.up * 2f, r);
        }

        // 根元から決まった高さに付ける物（標識の板・歩行者用灯器）の下端の、仕える道路の路面の縁からの高さの範囲。
        // 検査（KaidoAuditStands の SignLevel）の 1.0〜3.5m に 0.1m の余裕
        const float BottomMin = 1.1f, BottomMax = 3.4f;

        /// <summary>
        /// 立てる物の根元の高さ（標識・信号の柱・街路樹・プレハブで 1 つの規則）。物ごとに違うのは 2 つだけ:
        /// bottomAbove: 根元から、高さを路面から決める部品（標識の板・歩行者用灯器）の下端まで。NaN なら高さの範囲は無い（街路樹・プレハブ・車用の信号の柱）。
        /// reach: 根元から地面の下へ伸ばせる長さ（標識・信号の柱は KaidoDecals.PoleBury、街路樹・プレハブは 0）。
        /// 1. 地面 g: 仕える道路の路面の縁（EdgeY）の高さから探した、路面・沿道の上面かテレイン（KaidoFoot.Ground）。
        /// 2. 根元 y: 地面が路面の縁より下で、差が reach 以内（盛り上がった道の脇）なら路面の縁の高さ（柱は地面まで伸びる）。それ以外は地面。
        ///    地面が無い（テレインを使わない場面）なら元の高さ。
        /// 3. 立てられるか: 根元がテレインに埋まらない（Buried）。bottomAbove があれば、部品の下端が路面の縁から BottomMin〜BottomMax。
        ///    地面が無ければ橋の上でないこと。
        /// </summary>
        public static bool Foot(KaidoFoot foot, Vector3 local, float bottomAbove, float reach, out float y)
        {
            var net = foot.Net;
            float lv = EdgeY(net, foot.RoadCover, local), g = foot.Ground(local, lv);
            if (float.IsNaN(g))
            {
                y = local.y;
                if (float.IsNaN(bottomAbove) || !Nearest(net, local, out int s, out _, out float t)) return true;
                float len = net.splineContainer.Splines[s].GetLength();
                return !KaidoGradeSep.OnBridge(net, s, t * len, len);
            }
            y = g < lv && lv - g <= reach ? lv : g;
            if (Buried(foot, local, y)) return false;
            if (float.IsNaN(bottomAbove)) return true;
            float h = y + bottomAbove - lv;
            return h >= BottomMin && h <= BottomMax;
        }

        const float BuryTol = 0.2f;   // 根元の上にテレインがこれより上にあれば埋まる

        /// <summary>根元 local（高さ y）がテレインに埋まるか（テレインが道路を覆う所。道路の縁の内側に移した標識の根元も同じ規則で見る）。</summary>
        public static bool Buried(KaidoFoot foot, Vector3 local, float y)
        {
            var net = foot.Net;
            Vector3 w = net.transform.TransformPoint(new Vector3(local.x, y, local.z));
            float ty = KaidoTerrainTool.TerrainY(w);
            return !float.IsNaN(ty) && net.transform.InverseTransformPoint(new Vector3(w.x, ty, w.z)).y > y + BuryTol;
        }

        /// <summary>
        /// 立てる物が仕える道路の路面の高さ: local に水平でいちばん近い区間（高さ ±3m）の、local の側の路面の縁（車道の中なら真下）の路面。
        /// 区間が無ければ local の高さ。検査（SignLevel）と同じ測り方。
        /// </summary>
        public static float EdgeY(KaidoNetwork net, KaidoRoadCover cover, Vector3 local)
        {
            if (!Nearest(net, local, out int s, out var np, out float t)) return local.y;
            Vector3 off = local - np; off.y = 0f;
            float half = Mathf.Max(0.2f, net.SegmentWidthAt(s, t) * 0.5f - 0.1f);
            Vector3 q = np + (off.magnitude > half ? off.normalized * half : off);
            float y = cover != null ? cover.Height(q, 1.5f) : float.NaN;
            return float.IsNaN(y) ? np.y : y;
        }

        /// <summary>local の水平でいちばん近い区間の中心線の点（高さ ±3m の区間だけ）。</summary>
        public static bool Nearest(KaidoNetwork net, Vector3 local, out int spline, out Vector3 np, out float t)
        {
            spline = -1; np = default; t = 0f; float best = float.MaxValue;
            var sps = net.splineContainer.Splines;
            for (int i = 0; i < sps.Count; i++)
            {
                if (sps[i].Count < 2 || KaidoGenerator.FarXZ(net, i, local, net.SegmentMaxWidth(i) * 0.5f + 8f)) continue;
                SplineUtility.GetNearestPoint(sps[i], (Unity.Mathematics.float3)local, out var q, out float tt, 4, 2);
                if (Mathf.Abs(q.y - local.y) > 3f) continue;
                float dd = new Vector2(q.x - local.x, q.z - local.z).magnitude;
                if (dd < best) { best = dd; spline = i; np = (Vector3)q; t = tt; }
            }
            return spline >= 0;
        }

        /// <summary>避ける線の物か（幅のある沿道の線のうち、歩道・縁石・側溝・サーキットの縁石のような踏める面でない物）。</summary>
        static bool IsLine(SideLine l)
        {
            if (l == null) return false;
            float fp = KaidoSideLines.Footprint(l);
            return fp > 0f && l.type != RT.Sidewalk && l.type != RT.Curb && l.type != RT.Gutter && l.type != RT.CircuitKerb;
        }

        // 電柱の通信線（KaidoRoadside.Wires: 地上 6m、たるみ 0.35m、柱の中心から車道側へ 0.29m）。これより高い物はその帯（柱を含む）にかからない
        const float CommWireLow = 5.6f, CommWireIn = 0.29f + 0.02f, UtilityPoleX = 0.3f, UtilityPoleR = 0.18f;

        /// <summary>
        /// 区間 spline の側 left の、区間の距離 a..b に立つ物（道路の縁から x が柱の中心、半径 r）が線の物の幅にかかるなら、
        /// その外へ出した x（かからなければ x のまま）。self は自分の線（数えない）。
        /// tall: 物の高さ。電柱の通信線より高い物（道路照明）は、同じ所の電柱の線の柱から通信線までの帯も線の物として避ける（通信線が柱を通らない）。
        /// </summary>
        public static float ClearOfLines(KaidoNetwork net, int spline, bool left, float a, float b, float x, float r, SideLine self = null, float tall = 0f)
        {
            if (net == null || net.sideLines == null || spline < 0 || spline >= net.splineContainer.Splines.Count) return x;
            float len = net.splineContainer.Splines[spline].GetLength();
            for (int it = 0; it < 8; it++)
            {
                bool moved = false;
                foreach (var l in net.sideLines)
                {
                    bool wire = tall > CommWireLow && l != null && l.type == RT.UtilityPole;
                    if (l == self || l == null || l.spline != spline || l.left != left || !(IsLine(l) || wire)) continue;
                    if (Mathf.Max(l.from, l.to) * len < a || Mathf.Min(l.from, l.to) * len > b) continue;
                    float o0 = KaidoSideLines.BaseOf(net, l) + l.offset, o1 = o0 + KaidoSideLines.Footprint(l);
                    if (wire)
                    {
                        // 電柱の中心（KaidoRoadside.Build と同じ: 線の物の外へ出した位置）から、車道側の通信線まで
                        float pc = ClearOfLines(net, spline, left, Mathf.Max(a, Mathf.Min(l.from, l.to) * len), Mathf.Min(b, Mathf.Max(l.from, l.to) * len), o0 + UtilityPoleX, UtilityPoleR, l);
                        o0 = pc - CommWireIn; o1 = pc + UtilityPoleR;
                    }
                    if (x + r <= o0 - Gap || x - r >= o1 + Gap) continue;
                    x = o1 + Gap + r; moved = true;
                }
                if (!moved) break;
            }
            return x;
        }

        /// <summary>道路網のローカルの点 p に半径 r で立つ物: いちばん近い区間で線の物にかかるなら、道路から遠い側へ出した点。車道の上・遠い所はそのまま。tall は区間の版と同じ（電柱の通信線より高い物）。</summary>
        public static Vector3 ClearOfLines(KaidoNetwork net, Vector3 p, float r, float tall = 0f)
        {
            if (net == null || net.splineContainer == null) return p;
            var sps = net.splineContainer.Splines;
            int best = -1; float bd = 40f, bt = 0f; Vector3 bp = Vector3.zero;
            for (int i = 0; i < sps.Count; i++)
            {
                if (sps[i].Count < 2 || KaidoGenerator.FarXZ(net, i, p, bd)) continue;
                SplineUtility.GetNearestPoint(sps[i], (Unity.Mathematics.float3)p, out var np, out float t, 4, 2);
                float d = new Vector2(np.x - p.x, np.z - p.z).magnitude;
                if (d < bd) { bd = d; best = i; bt = t; bp = np; }
            }
            if (best < 0) return p;
            Vector3 tan = sps[best].EvaluateTangent(bt); tan.y = 0f;
            if (tan.sqrMagnitude < 1e-8f) return p;
            Vector3 right = Vector3.Cross(Vector3.up, tan.normalized);
            Vector3 v = p - bp; v.y = 0f;
            float lat = Vector3.Dot(v, right);
            bool left = lat < 0f;
            float half = net.SegmentWidthAt(best, bt) * 0.5f;
            float x = Mathf.Abs(lat) - half;
            if (x < 0f) return p;
            float d0 = bt * sps[best].GetLength();
            float x2 = ClearOfLines(net, best, left, d0, d0, x, r, null, tall);
            return p + right * ((left ? -1f : 1f) * (x2 - x));
        }
    }
}
