using System.Collections.Generic;
using UnityEditor;
using UnityEngine;
using UnityEngine.Splines;
using RT = KaidoTool.KaidoNetwork.RoadsideType;
using SideLine = KaidoTool.KaidoNetwork.SideLine;

namespace KaidoTool.Editor
{
    /// <summary>
    /// 沿道は「区間・左右・層ごとに、その範囲に何があるか」の情報。なぞる＝塗る、消しゴム＝外す。
    /// - 同じ物（同じ種類。プレハブは同じプレハブ）と、同じ所に置けない組み合わせ（防護柵どうし）は上書き
    /// - それ以外（歩道の外の電柱・照明など）は共存。歩道と縁石は同じ層に共存し、重なる所は縁石付きの歩道になる
    /// - 値が同じで重なる・つながる範囲は 1 本にまとめる。ごく短い残りは消す
    /// 層 0 は道路の縁、層 n は層 n-1 の物の外縁が基準（その物が無い所には出ない）。
    /// 消すときは、なぞった線の下にある物を外す。外の層の物は動かさず、基準が無くなった所は層 0 に移して元の位置に残す。
    /// </summary>
    public static class KaidoSideLines
    {
        const float JoinGap = 0.5f;   // これ以下の隙間はつなぐ (m)
        const float MinLen = 0.3f;    // これより短い残りは消す (m)

        static float Len(KaidoNetwork net, int spline)
            => net.splineContainer != null && spline >= 0 && spline < net.splineContainer.Splines.Count ? Mathf.Max(1e-3f, net.splineContainer.Splines[spline].GetLength()) : 1f;

        /// <summary>同じ所に 1 つしか置けない組み合わせの組。-1 は組なし（同じ物どうしだけ上書き）。</summary>
        static int Group(RT t)
        {
            switch (t)
            {
                case RT.Guardrail: case RT.GuardPipe: case RT.GuardCable: case RT.BoxBeam: case RT.WoodRail: case RT.BridgeRail: case RT.ConcreteWall: return 1;
                default: return -1;
            }
        }

        // ---- 街路樹（植えます） ----
        public const float PitAcross = 1.0f, PitAlong = 1.2f, PitRim = 0.08f;   // 植えますの大きさの既定（道路に直角 × 沿う向き、縁取りの幅）

        public static float PitAcrossOf(SideLine r) => r.dims.x > 0.2f ? r.dims.x : PitAcross;
        public static float PitAlongOf(SideLine r) => r.dims.y > 0.2f ? r.dims.y : PitAlong;
        public static float PitRimOf(SideLine r) => r.dims.z > 0.01f ? Mathf.Min(r.dims.z, Mathf.Min(PitAcrossOf(r), PitAlongOf(r)) * 0.4f) : PitRim;

        /// <summary>街路樹の中心の、道路の縁（層の基準）からの距離。offset が 0 以下なら自動（縁石 0.18 ＋ 0.3 ＋ 植えますの半分）。</summary>
        public static float TreeLat(SideLine r) => r.offset > 0f ? r.offset : 0.18f + 0.3f + PitAcrossOf(r) * 0.5f;

        /// <summary>
        /// 街路樹を植える距離（区間のストリップ距離）。from..to を間隔（size、0 なら 8m）で等分した真ん中。
        /// 同じ側の乗入れ部の範囲（前後 1m）には植えない。植えますの穴と木の位置はこの 1 つの式から出す。
        /// </summary>
        public static List<float> TreeCenters(KaidoNetwork net, SideLine r, float len, float from, float to)
        {
            var res = new List<float>();
            float spacing = r.size > 0.5f ? r.size : 8f;
            if (to - from < PitAlongOf(r)) return res;
            int n = Mathf.Max(1, Mathf.RoundToInt((to - from) / spacing));
            float step = (to - from) / n;
            int sgn = r.left ? -1 : 1;
            var at = KaidoWalkBands.OnSpline(net, r.spline, sgn * (net.SegmentWidth(r.spline) * 0.5f + BaseOf(net, r) + TreeLat(r)));
            for (int k = 0; k < n; k++)
            {
                float d = KaidoWalkBands.Along(net, at, from + step * (k + 0.5f), from, to);   // 横断歩道の歩く帯に当たった木はずらす（植えますも同じ所）
                if (float.IsNaN(d)) continue;
                if (!KaidoRoadside.BuiltAt(net, r, d)) continue;   // 橋の範囲で欄干の外（床版の無い所）には植えない（沿道の線と同じ規則）
                bool skip = false;
                foreach (var x in net.sideLines)
                    if (x != null && x.type == RT.Driveway && x.spline == r.spline && x.left == r.left
                        && d > Mathf.Min(x.from, x.to) * len - 1f - PitAlongOf(r) * 0.5f && d < Mathf.Max(x.from, x.to) * len + 1f + PitAlongOf(r) * 0.5f) skip = true;
                if (!skip) res.Add(d);
            }
            return res;
        }

        static bool SameThing(SideLine a, SideLine b) => a.type == b.type && (a.type != RT.Prefab || a.prefab == b.prefab);

        /// <summary>a と b が同じ所に置けない（新しい方で上書きする）か。区間・左右・層は呼ぶ側でそろえる。</summary>
        public static bool Exclusive(SideLine a, SideLine b)
        {
            if (SameThing(a, b)) return true;
            int g = Group(a.type);
            return g >= 0 && g == Group(b.type);
        }

        /// <summary>範囲以外の値がすべて同じか（つながる範囲を 1 本にまとめてよいか）。</summary>
        static bool SameValues(SideLine a, SideLine b)
        {
            float af = a.from, at = a.to, bf = b.from, bt = b.to;
            a.from = a.to = b.from = b.to = 0f;
            bool same = JsonUtility.ToJson(a) == JsonUtility.ToJson(b) && a.prefab == b.prefab && a.material == b.material;
            a.from = af; a.to = at; b.from = bf; b.to = bt;
            return same;
        }

        static SideLine Clone(SideLine r)
        {
            var c = JsonUtility.FromJson<SideLine>(JsonUtility.ToJson(r));
            c.material = r.material; c.prefab = r.prefab;
            return c;
        }

        static void Order(SideLine r) { if (r.from > r.to) { float t = r.from; r.from = r.to; r.to = t; } r.from = Mathf.Clamp01(r.from); r.to = Mathf.Clamp01(r.to); }

        /// <summary>範囲の端で置き場所が決まる 1 つの物（バス停: 標識とバスベイ、カーブミラー）。消しゴムでは範囲が重なれば丸ごと外す（一部を外すと置き場所が動くだけで消えない）。</summary>
        static bool Whole(RT t) => t == RT.BusStop || t == RT.CurveMirror;

        /// <summary>lines から [lo,hi]（割合）を外す。match に合う線だけ。分かれた残りは足し、短すぎる残りは消す。erase なら 1 つの物（Whole）は丸ごと外す。</summary>
        static void Subtract(KaidoNetwork net, int spline, bool left, float lo, float hi, System.Func<SideLine, bool> match, bool erase = false)
        {
            float len = Len(net, spline), min = MinLen / len;
            var add = new List<SideLine>();
            for (int i = net.sideLines.Count - 1; i >= 0; i--)
            {
                var r = net.sideLines[i];
                if (r == null || r.spline != spline || r.left != left || !match(r)) continue;
                Order(r);
                if (r.to <= lo || r.from >= hi) continue;
                if (erase && Whole(r.type)) { net.sideLines.RemoveAt(i); continue; }
                bool keepA = lo - r.from >= min, keepB = r.to - hi >= min;
                if (keepA && keepB) { var c = Clone(r); c.from = hi; add.Add(c); r.to = lo; }
                else if (keepA) r.to = lo;
                else if (keepB) r.from = hi;
                else net.sideLines.RemoveAt(i);
            }
            net.sideLines.AddRange(add);
        }

        /// <summary>同じ区間・左右で、値が同じで重なる・つながる線を 1 本にまとめる。</summary>
        static void Merge(KaidoNetwork net, int spline, bool left)
        {
            float gap = JoinGap / Len(net, spline);
            bool again = true;
            while (again)
            {
                again = false;
                for (int i = 0; i < net.sideLines.Count && !again; i++)
                {
                    var a = net.sideLines[i];
                    if (a == null || a.spline != spline || a.left != left) continue;
                    for (int j = i + 1; j < net.sideLines.Count; j++)
                    {
                        var b = net.sideLines[j];
                        if (b == null || b.spline != spline || b.left != left || !SameValues(a, b)) continue;
                        Order(a); Order(b);
                        if (b.from > a.to + gap || a.from > b.to + gap) continue;
                        a.from = Mathf.Min(a.from, b.from); a.to = Mathf.Max(a.to, b.to);
                        net.sideLines.RemoveAt(j);
                        again = true;
                        break;
                    }
                }
            }
        }

        /// <summary>線 r の範囲を r の物で塗る（同じ所に置けない物は外し、つながる範囲は 1 本に）。</summary>
        public static void Paint(KaidoNetwork net, SideLine r)
        {
            Order(r);
            FillDefaults(r);
            if ((r.to - r.from) * Len(net, r.spline) < MinLen) return;
            // 縁石の外をなぞった歩道は、その縁石と同じ層に置く（組になって縁石付きの歩道）
            if (r.type == RT.Sidewalk && r.layer > 0 && OnlyCurbBelow(net, r)) r.layer--;
            Subtract(net, r.spline, r.left, r.from, r.to, o => o.layer == r.layer && Exclusive(o, r));
            net.sideLines.Add(r);
            Merge(net, r.spline, r.left);
        }

        /// <summary>r の範囲で、1 つ内側の層にある基準になる物が縁石だけか。</summary>
        static bool OnlyCurbBelow(KaidoNetwork net, SideLine r)
        {
            bool any = false;
            foreach (var o in net.sideLines)
            {
                if (o == null || o.spline != r.spline || o.left != r.left || o.layer != r.layer - 1 || Footprint(o) < 0f) continue;
                if (Mathf.Max(o.from, o.to) <= r.from || Mathf.Min(o.from, o.to) >= r.to) continue;
                if (o.type != RT.Curb) return false;
                any = true;
            }
            return any;
        }

        /// <summary>
        /// 線 r と組になる種類 type の線（同じ区間・左右・層、オフセットがほぼ同じ）が重なる範囲（割合、並べてまとめた物）。
        /// 歩道と縁石の組: 重なる所は縁石付きの歩道として歩道の側がまとめて作る。
        /// </summary>
        public static List<(float a, float b)> Paired(KaidoNetwork net, SideLine r, RT type)
        {
            var res = new List<(float a, float b)>();
            foreach (var o in net.sideLines)
            {
                if (o == null || o == r || o.type != type || o.spline != r.spline || o.left != r.left || o.layer != r.layer || Mathf.Abs(o.offset - r.offset) > 0.05f) continue;
                res.Add((Mathf.Min(o.from, o.to), Mathf.Max(o.from, o.to)));
            }
            res.Sort((p, q) => p.a.CompareTo(q.a));
            for (int k = res.Count - 1; k > 0; k--)
                if (res[k].a <= res[k - 1].b) { res[k - 1] = (res[k - 1].a, Mathf.Max(res[k - 1].b, res[k].b)); res.RemoveAt(k); }
            return res;
        }

        /// <summary>[from,to]（ストリップ距離）を、ranges（割合）の中と外に分ける。len は区間の長さ。短すぎる切れ端（0.05m 未満）は捨てる。</summary>
        public static List<(float a, float b, bool inside)> SplitBy(float from, float to, List<(float a, float b)> ranges, float len)
        {
            var res = new List<(float a, float b, bool inside)>();
            float cur = from;
            foreach (var p in ranges)
            {
                float a = Mathf.Max(cur, p.a * len), b = Mathf.Min(to, p.b * len);
                if (b <= a) continue;
                if (a - cur >= 0.05f) res.Add((cur, a, false));
                else a = cur;
                res.Add((a, b, true));
                cur = b;
            }
            if (to - cur >= 0.05f || res.Count == 0) res.Add((cur, to, false));
            else if (res.Count > 0) res[res.Count - 1] = (res[res.Count - 1].a, to, res[res.Count - 1].inside);
            return res;
        }

        /// <summary>
        /// 古いデータの移行（7）: 縁石付きの歩道（以前の curb フラグ）を、縁石なしの歩道＋同じ範囲・層・オフセットの縁石の 2 本にする（見た目は変わらない）。
        /// ブラシの沿道も同じ。
        /// </summary>
        public static void SplitSidewalkCurbs(KaidoNetwork net)
        {
            void Split(List<SideLine> list)
            {
                if (list == null) return;
                var add = new List<SideLine>();
                foreach (var r in list)
                {
                    if (r == null || r.type != RT.Sidewalk || !r.curb) continue;
                    r.curb = false;
                    var c = SideLine.Create(RT.Curb, r.spline, r.left, r.from, r.to);
                    c.layer = r.layer; c.offset = r.offset;
                    add.Add(c);
                }
                list.AddRange(add);
            }
            Split(net.sideLines);
            Split(net.brushSides);
        }

        /// <summary>消しゴム（全部）: 区間 spline の左右 left、[lo,hi]（割合）から、type の物を外す（type が null なら全部）。layer が負なら全部の層。外に残る物はその場に残す。</summary>
        public static void Erase(KaidoNetwork net, int spline, bool left, float lo, float hi, RT? type, int layer = -1)
        {
            if (lo > hi) { float t = lo; lo = hi; hi = t; }
            Pin(net, spline, left, lo, hi, () => Subtract(net, spline, left, lo, hi, o => (type == null || o.type == type.Value) && (layer < 0 || o.layer == layer), true));
        }

        /// <summary>
        /// 消しゴム（種類を選んで）: なぞった線（trace、ワールド座標）の下にある type の物を、[lo,hi]（割合）から外す。
        /// 車道側からなぞっても外側からなぞっても同じ物が選ばれるよう、層の番号ではなく位置で選ぶ:
        /// なぞった点から物の帯（縁からの距離の範囲）までの横の距離が近い物、ほぼ同じなら範囲がなぞった範囲に近い物。
        /// 外に残る物はその場に残す（内側へ寄せない）。消した物があれば true。
        /// </summary>
        public static bool EraseUnder(KaidoNetwork net, int spline, bool left, float lo, float hi, RT type, IList<Vector3> trace)
        {
            if (lo > hi) { float t = lo; lo = hi; hi = t; }
            var pick = Under(net, spline, left, lo, hi, type, trace);
            if (pick == null) return false;
            Pin(net, spline, pick.left, lo, hi, () => Subtract(net, spline, pick.left, lo, hi, o => o.layer == pick.layer && SameThing(o, pick), true));
            return true;
        }

        const float EraseReach = 2f;   // なぞった線から物の帯までこれより離れていたら選ばない (m)

        /// <summary>なぞった線の下にある type の物（区間 spline・左右 left、[lo,hi] に重なる線）。無ければ null。中央のラバーポールは左右を問わない。</summary>
        public static SideLine Under(KaidoNetwork net, int spline, bool left, float lo, float hi, RT type, IList<Vector3> trace)
        {
            if (net.splineContainer == null || spline < 0 || spline >= net.splineContainer.Splines.Count || trace == null || trace.Count == 0) return null;
            var sp = net.splineContainer.Splines[spline];
            float len = Len(net, spline), half = net.SegmentWidth(spline) * 0.5f;
            // なぞった点: 区間上の割合と、中心線からの横の距離（右が正）
            var pts = new List<(float f, float lat)>();
            foreach (var w in trace)
            {
                Vector3 local = net.transform.InverseTransformPoint(w);
                UnityEngine.Splines.SplineUtility.GetNearestPoint(sp, (Unity.Mathematics.float3)local, out var np, out float t, 6, 3);
                float f = sp.ConvertIndexUnit(Mathf.Clamp01(t), UnityEngine.Splines.PathIndexUnit.Normalized, UnityEngine.Splines.PathIndexUnit.Distance) / len;
                Vector3 tan = (Vector3)sp.EvaluateTangent(t); tan.y = 0f;
                Vector3 right = Vector3.Cross(Vector3.up, tan.normalized), v = local - (Vector3)np; v.y = 0f;
                if (Mathf.Abs(Vector3.Dot(v, tan.normalized)) > 0.5f) continue;   // 区間の端より先（交差点を越えて隣の区間をなぞった点）
                pts.Add((f, Vector3.Dot(v, right)));
            }
            var L0 = KaidoMarkings.LayoutAtEnd(net, spline, false); var L1 = KaidoMarkings.LayoutAtEnd(net, spline, true);
            SideLine best = null; float bestD = float.MaxValue, bestCover = -1f;
            foreach (var r in net.sideLines)
            {
                if (r == null || r.type != type || r.spline != spline || (r.left != left && type != RT.CenterPole)) continue;
                float a = Mathf.Min(r.from, r.to), b = Mathf.Max(r.from, r.to);
                if (b <= lo || a >= hi) continue;
                // 帯までの横の距離（なぞった点のうち、この線の範囲にある点の平均）
                float sum = 0f; int n = 0;
                foreach (var p in pts)
                {
                    if (p.f < a - 1e-4f || p.f > b + 1e-4f) continue;
                    float d;
                    if (type == RT.CenterPole) d = Mathf.Abs(p.lat - (Mathf.Lerp(L0.center, L1.center, p.f) + r.offset));
                    else
                    {
                        float x = (r.left ? -p.lat : p.lat) - half;   // 道路の縁から外への距離
                        float inner = BaseAt(net, r, p.f) + r.offset, outer = inner + Mathf.Max(0f, Footprint(r));
                        d = x < inner ? inner - x : x > outer ? x - outer : 0f;
                        // バスベイ付きのバス停: 標識は縁がふくらんだ分だけ外にある。ふくらんだ縁からも測る
                        if (KaidoBusBays.Wants(r)) { float bi = inner + KaidoBusBays.Width, bo = outer + KaidoBusBays.Width; d = Mathf.Min(d, x < bi ? bi - x : x > bo ? x - bo : 0f); }
                        // バス停: 標識の位置（歩道の上など、層の帯の外のことがある）からも測る
                        if (r.type == RT.BusStop)
                        {
                            float xs = BusSignX(net, r, p.f, out _, out _);
                            d = Mathf.Min(d, Mathf.Abs(x - xs));
                            if (KaidoBusBays.Wants(r)) d = Mathf.Min(d, Mathf.Abs(x - xs - KaidoBusBays.Width));
                        }
                    }
                    sum += d; n++;
                }
                if (n == 0) continue;
                float dist = sum / n;
                if (dist > EraseReach) continue;
                float cover = (Mathf.Min(b, hi) - Mathf.Max(a, lo)) / Mathf.Max(1e-6f, Mathf.Max(b, hi) - Mathf.Min(a, lo));   // 範囲の重なり / 合わせた範囲
                // 横の距離の差が 0.25m 以内なら、範囲がなぞった範囲に近い方
                if (best == null || dist < bestD - 0.25f || (dist <= bestD + 0.25f && cover > bestCover))
                { best = r; bestD = dist; bestCover = cover; }
            }
            return best;
        }

        const float BusSignFromCurb = 0.6f;    // バス停の標識: 縁石の内側の縁から歩道側へ (m)
        const float BusShelterFromOuter = 0.8f, BusShelterBehind = 0.5f, BusShelterNoWalk = 1.0f;   // 待合所: 歩道の外縁から内へ / 標識から後ろへ最低 / 歩道が無いとき標識の後ろ

        /// <summary>
        /// バス停の標識と待合所の横の位置（道路の縁＝バスベイでふくらんだ縁から外への距離 m）。割合 f の所。層の外へは積まない:
        /// 同じ区間・同じ側に歩道（幅が自動の物を除く、一番内の層）があれば、その上で縁石の内側の縁から 0.6m（歩道が狭ければ真ん中）。
        /// 無ければ線の位置（層の基準＋offset、offset が 0 なら縁石の内側 0.18＋0.45）。
        /// 待合所は標識の後ろ: 歩道の外縁から 0.8m 内（標識から 0.5m 以上後ろ）、歩道が無ければ標識の 1m 後ろ。onWalk は歩道の上か。
        /// </summary>
        public static float BusSignX(KaidoNetwork net, SideLine r, float f, out float shelter, out bool onWalk)
        {
            SideLine walk = null;
            foreach (var o in net.sideLines)
            {
                if (o == null || o.type != RT.Sidewalk || o.spline != r.spline || o.left != r.left || o.size < 0f) continue;
                if (f < Mathf.Min(o.from, o.to) || f > Mathf.Max(o.from, o.to)) continue;
                if (walk == null || o.layer < walk.layer) walk = o;
            }
            onWalk = walk != null;
            if (walk == null)
            {
                float x0 = BaseAt(net, r, f) + (r.offset > 0f ? r.offset : 0.18f + 0.45f);
                shelter = x0 + BusShelterNoWalk;
                return x0;
            }
            float inner = BaseAt(net, walk, f) + walk.offset + 0.18f;   // 縁石の内側の縁（歩道面の車道側の端）
            float w = walk.size > 0f ? walk.size : 2.5f;
            float x = inner + Mathf.Min(BusSignFromCurb, w * 0.5f);
            shelter = Mathf.Max(x + BusShelterBehind, inner + w - BusShelterFromOuter);
            return x;
        }

        /// <summary>線 r の割合 f の所の基準（道路の縁からの距離 m）。基準が無ければ 0。</summary>
        static float BaseAt(KaidoNetwork net, SideLine r, float f)
        {
            if (r.layer <= 0) return 0f;
            var p = Bases(net, r.spline, r.left, r.layer, Mathf.Max(0f, f - 1e-4f), Mathf.Min(1f, f + 1e-4f));
            return p.Count > 0 ? p[0].base_ : 0f;
        }

        /// <summary>
        /// change（線を外す処理）の前後で、[lo,hi] の外の層の物の基準が変わった・無くなった部分を、元の位置のまま残す
        /// （層 0 に移し、縁からの距離に元の基準を足す）。内側の物を消しても外の物は動かない。
        /// </summary>
        static void Pin(KaidoNetwork net, int spline, bool left, float lo, float hi, System.Action change)
        {
            var before = new List<(SideLine r, int layer, List<(float a, float b, float base_)> bases)>();
            foreach (var r in net.sideLines)
            {
                if (r == null || r.spline != spline || r.left != left || r.layer <= 0 || r.type == RT.CenterPole) continue;
                Order(r);
                float a = Mathf.Max(lo, r.from), b = Mathf.Min(hi, r.to);
                if (b > a) before.Add((r, r.layer, Bases(net, spline, left, r.layer, a, b)));
            }
            change();
            before.Sort((x, y) => x.layer.CompareTo(y.layer));   // 内の層から（外の層の基準は内の層の結果で決まる）
            float len = Len(net, spline);
            foreach (var (r, layer, bases) in before)
            {
                foreach (var old in bases)
                {
                    if (!net.sideLines.Contains(r)) break;
                    Order(r);
                    float a = Mathf.Max(old.a, r.from), b = Mathf.Min(old.b, r.to);
                    if (b <= a) continue;
                    // [a,b] のうち、今の基準が元と違う（無い）所
                    var moved = new List<(float a, float b)>();
                    float cur = a;
                    foreach (var p in Bases(net, spline, left, layer, a, b))
                    {
                        if (p.a > cur + 1e-5f) moved.Add((cur, p.a));
                        if (Mathf.Abs(p.base_ - old.base_) > 1e-3f) moved.Add((p.a, p.b));
                        cur = Mathf.Max(cur, p.b);
                    }
                    if (b > cur + 1e-5f) moved.Add((cur, b));
                    for (int k = moved.Count - 1; k >= 0; k--)   // 右から（Subtract は左の残りを r のまま残す）
                    {
                        var g = moved[k];
                        var c = Clone(r); c.from = g.a; c.to = g.b; c.layer = 0; c.offset = r.offset + old.base_;
                        var target = r;
                        Subtract(net, spline, left, g.a, g.b, o => ReferenceEquals(o, target));
                        if ((g.b - g.a) * len >= MinLen) net.sideLines.Add(c);
                    }
                }
            }
            Merge(net, spline, left);
        }

        /// <summary>一覧の「削除」: 線 r を外す。外の層の物はその場に残す。</summary>
        public static void Remove(KaidoNetwork net, SideLine r)
        {
            Order(r);
            Pin(net, r.spline, r.left, r.from, r.to, () => net.sideLines.Remove(r));
        }

        /// <summary>一括変更: 種類 type の全部の線に set を入れる（Undo 1 回）。値がそろってつながる線は 1 本にまとめる。</summary>
        public static void SetAll(KaidoNetwork net, RT type, System.Action<SideLine> set)
        {
            Undo.RecordObject(net, "Edit roadside lines");
            foreach (var r in net.sideLines) if (r != null && r.type == type) set(r);
            Normalize(net);
            EditorUtility.SetDirty(net);
        }

        // ---- 既定値（UI は 0 = 既定 を出さず、実際の値を入れて置く） ----

        /// <summary>種類ごとの「大きさ」（幅・高さ・間隔）の既定値。大きさを使わない種類は 0。</summary>
        public static float DefaultSize(RT t)
        {
            switch (t)
            {
                case RT.Sidewalk: return 2.5f;
                case RT.ConcreteWall: return 0.9f;
                case RT.SoundWall: return 3f;
                case RT.Delineator: return 40f;
                case RT.StreetLight: return 30f;
                case RT.UtilityPole: return 35f;
                case RT.Prefab: return 10f;
                case RT.StreetTree: return 8f;
                case RT.CenterPole: return 3f;
                case RT.CircuitKerb: return 1f;
                case RT.Hedge: return 0.8f;
                case RT.CurveMirror: return 15f;
                case RT.MeshFence: return 2.5f;
                case RT.Guardrail: return 4f;
                case RT.GuardCable: return 7f;
                case RT.BoxBeam: return 3f;
                case RT.GuardPipe: case RT.WoodRail: case RT.BridgeRail: case RT.PedestrianFence: return 2f;
                default: return 0f;
            }
        }

        /// <summary>寸法（dims）の既定値。街路樹: 植えますの横・縦・縁取りの幅。それ以外は 0。</summary>
        public static Vector3 DefaultDims(RT t) => t == RT.StreetTree ? new Vector3(PitAcross, PitAlong, PitRim) : Vector3.zero;

        /// <summary>0（以前の「既定」）の大きさ・寸法を、その種類の実際の既定値にする。値が変わったら true。</summary>
        public static bool FillDefaults(SideLine r)
        {
            if (r == null) return false;
            bool changed = false;
            float ds = DefaultSize(r.type);
            if (ds > 0f && r.size == 0f) { r.size = ds; changed = true; }   // 負（歩道の自動の幅）はそのまま
            var dd = DefaultDims(r.type);
            for (int k = 0; k < 3; k++) if (dd[k] > 0f && r.dims[k] <= 0f) { var d = r.dims; d[k] = dd[k]; r.dims = d; changed = true; }
            return changed;
        }

        /// <summary>古いデータの移行: 道路網の沿道（とブラシの沿道）の 0 の大きさ・寸法を既定値に。何度呼んでも同じ。</summary>
        public static void FillDefaults(KaidoNetwork net)
        {
            if (net.sideLines != null) foreach (var r in net.sideLines) FillDefaults(r);
            if (net.brushSides != null) foreach (var r in net.brushSides) FillDefaults(r);
        }

        /// <summary>
        /// 古いデータの移行: 値がまったく同じで重なる・つながる線だけを 1 本にまとめる（見た目は変わらない）。
        /// 種類の違う物どうしの上書き（歩道と縁石など）はしない（元のデータを勝手に消さない）。上書きはこれから塗るときだけ。
        /// </summary>
        public static void Normalize(KaidoNetwork net)
        {
            net.sideLines.RemoveAll(r => r == null);
            var keys = new HashSet<(int, bool)>();
            foreach (var r in net.sideLines) keys.Add((r.spline, r.left));
            foreach (var k in keys) Merge(net, k.Item1, k.Item2);
        }

        // ---- 層 ----

        /// <summary>種類ごとの、線の位置から外側への幅 (m)。外の層の基準になる。基準にならない物（柱・標識・乗入れ部・プレハブ）は負。</summary>
        public static float Footprint(SideLine r)
        {
            switch (r.type)
            {
                case RT.Sidewalk: return 0.18f + (r.size > 0f ? r.size : 2.5f);
                case RT.Curb: return 0.18f;
                case RT.Gutter: return r.variant == 3 ? 0f : 0.42f;   // L 形は車道の上（外の層は縁から）
                case RT.ConcreteWall: return 0.25f;
                case RT.SoundWall: return 0.27f;
                case RT.BridgeRail: return 0.30f;
                case RT.Guardrail: return 0.16f;
                case RT.BoxBeam: return 0.18f;
                case RT.WoodRail: return 0.16f;
                case RT.GuardPipe: return 0.11f;
                case RT.GuardCable: return 0.06f;
                case RT.PedestrianFence: return 0.02f;
                case RT.CircuitKerb: return r.size > 0.2f ? r.size : 1f;              // 路面の縁の外
                case RT.Hedge: return r.size > 0.2f ? r.size : 0.8f;
                case RT.MeshFence: return 0.05f;
                default: return -1f;
            }
        }

        /// <summary>
        /// 区間 spline・左右 left の層 layer の基準（道路の縁からの距離 m）が決まる範囲。[lo,hi] は割合。
        /// 層 0 は全体で 0。層 n は層 n-1 の基準になる物がある範囲だけ（重なれば外側の方）。
        /// </summary>
        public static List<(float a, float b, float base_)> Bases(KaidoNetwork net, int spline, bool left, int layer, float lo, float hi)
        {
            var res = new List<(float a, float b, float base_)>();
            if (hi <= lo) return res;
            if (layer <= 0) { res.Add((lo, hi, 0f)); return res; }
            var raw = new List<(float a, float b, float base_)>();
            foreach (var m in net.sideLines)
            {
                if (m == null || m.spline != spline || m.left != left || m.layer != layer - 1) continue;
                float fp = Footprint(m);
                if (fp < 0f || (m.type == RT.Sidewalk && m.size < 0f)) continue;   // 幅が自動の歩道（分離帯）は基準にしない
                float a = Mathf.Max(lo, Mathf.Min(m.from, m.to)), b = Mathf.Min(hi, Mathf.Max(m.from, m.to));
                if (b <= a) continue;
                foreach (var p in Bases(net, spline, left, layer - 1, a, b)) raw.Add((p.a, p.b, p.base_ + Mathf.Max(0f, m.offset) + fp));
            }
            if (raw.Count == 0) return res;
            // 重なる所は外側（大きい方）に。境目で切って区間ごとに最大を取る
            var cuts = new List<float>();
            foreach (var p in raw) { cuts.Add(p.a); cuts.Add(p.b); }
            cuts.Sort();
            for (int k = 0; k + 1 < cuts.Count; k++)
            {
                float a = cuts[k], b = cuts[k + 1];
                if (b - a < 1e-6f) continue;
                float mid = (a + b) * 0.5f, best = -1f;
                foreach (var p in raw) if (p.a <= mid && p.b >= mid) best = Mathf.Max(best, p.base_);
                if (best < 0f) continue;
                if (res.Count > 0 && Mathf.Abs(res[res.Count - 1].b - a) < 1e-6f && Mathf.Abs(res[res.Count - 1].base_ - best) < 1e-4f)
                    res[res.Count - 1] = (res[res.Count - 1].a, b, best);
                else res.Add((a, b, best));
            }
            return res;
        }

        /// <summary>線 r の基準（道路の縁からの距離 m）。範囲の中ほどの値（テレインなどの目安用）。基準が無ければ 0。</summary>
        public static float BaseOf(KaidoNetwork net, SideLine r)
        {
            if (r.layer <= 0) return 0f;
            float best = 0f, bestLen = -1f;
            foreach (var p in Bases(net, r.spline, r.left, r.layer, Mathf.Min(r.from, r.to), Mathf.Max(r.from, r.to)))
                if (p.b - p.a > bestLen) { bestLen = p.b - p.a; best = p.base_; }
            return best;
        }

        /// <summary>
        /// なぞり始めの点の層と基準。frac は区間上の割合、x は道路の縁から外への距離 (m)。
        /// 外の層の基準（外縁）より外（0.3m の余裕）をなぞっていれば、その層。
        /// </summary>
        public static int LayerAt(KaidoNetwork net, int spline, bool left, float frac, float x, out float baseLat)
        {
            int layer = 0; baseLat = 0f;
            float eps = 1e-4f;
            for (int L = 1; L < 6; L++)
            {
                var p = Bases(net, spline, left, L, Mathf.Max(0f, frac - eps), Mathf.Min(1f, frac + eps));
                if (p.Count == 0) break;
                float b = p[0].base_;
                // 幅のある物（歩道など）は外縁の少し内側から外の層。薄い物（柵・縁石）は、はっきり外をなぞったときだけ
                // （柵の付いた歩道の外縁あたりをなぞると、柵と同じ層になる）
                bool thin = b - baseLat < 1f;
                if (x < (thin ? b + 0.2f : b - 0.3f)) break;
                layer = L; baseLat = b;
            }
            return layer;
        }

        // ---- 付属物（古いデータ）を沿道のプレハブへ ----

        /// <summary>道路網全体の付属物（区間すべてに並べる設定）を、区間ごとのプレハブの沿道に移す。</summary>
        public static void MigrateAttachments(KaidoNetwork net)
        {
            if (net.attachments == null || net.attachments.Count == 0 || net.splineContainer == null) return;
            int n = net.splineContainer.Splines.Count;
            foreach (var a in net.attachments)
            {
                if (a == null || a.prefab == null) continue;
                for (int s = 0; s < n; s++)
                {
                    void Add(bool left, float off)
                    {
                        var r = SideLine.Create(RT.Prefab, s, left);
                        r.prefab = a.prefab; r.size = a.spacing; r.offset = off;
                        net.sideLines.Add(r);
                    }
                    switch (a.side)
                    {
                        case KaidoNetwork.Side.Left: Add(true, a.lateralOffset); break;
                        case KaidoNetwork.Side.Right: Add(false, a.lateralOffset); break;
                        case KaidoNetwork.Side.Both: Add(true, a.lateralOffset); Add(false, a.lateralOffset); break;
                        default: Add(false, a.lateralOffset - net.SegmentWidth(s) * 0.5f); break;   // 中央
                    }
                }
            }
            net.attachments.Clear();
        }
    }
}
