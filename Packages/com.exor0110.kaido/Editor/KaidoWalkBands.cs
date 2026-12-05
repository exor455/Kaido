using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Splines;
using Sample = KaidoTool.Editor.KaidoMeshBuilder.Sample;

namespace KaidoTool.Editor
{
    /// <summary>
    /// 横断歩道の歩く帯: 横断歩道の幅（前後に Margin の余裕）を、車道から両側の歩道・路肩の奥まで伸ばした帯。
    /// 隣の枝の口より先の、その枝の車道・沿道には入らない（隣の枝の歩道に食い込まない。交差点の角の歩道は帯に入る）。
    /// ここには立てる物（標識・信号・電柱・照明・街路樹・カーブミラー・バス停の標識・柵）を何も置かない。
    /// 点で立つ物は道に沿って帯の外へずらし（交差点から遠い側を先に）、ずらせなければ置かない。線で続く物（柵）は帯の所で切る。
    /// 帯は生成のたびに Set で作り直す（交差点の形から）。
    /// </summary>
    public static class KaidoWalkBands
    {
        public const float Margin = 0.5f;     // 横断歩道の前後の余裕
        const float ReachExtra = 0.5f;        // 沿道の線のいちばん外からさらに外へ
        const float MinReach = 2.5f;          // 沿道の線が無くても車道の縁からこれだけは伸ばす
        const float Step = 0.25f;             // ずらす・切るときに調べる間隔
        const float MaxShift = 12f;           // 点で立つ物をずらす最大

        public class Band
        {
            public Vector3 center, endPos, dir, right;   // 交差点の中心、枝の切り口の中心、枝の向き（交差点から外へ・水平）、右
            public float s0, s1;                         // 交差点の中心から枝に沿った帯の範囲
            public float side;                           // 枝の中心線から横へ帯が伸びる長さ
            public Vector3 p0, t0, p1, t1, pm, rm;        // 帯の両端（枝の中心線上の点と、交差点から外への接線）と、真ん中の点と右。曲がった枝でも縁石を下げる範囲（区間の距離）と同じ所
            public List<(Vector3 dir, Vector3 right, float trim, float reach)> others = new List<(Vector3, Vector3, float, float)>();   // 同じ交差点のほかの枝（向き・右・口の距離・中心線から沿道の奥まで）
        }

        static readonly Dictionary<KaidoNetwork, List<Band>> bands = new Dictionary<KaidoNetwork, List<Band>>();
        static readonly List<Band> none = new List<Band>();

        public static List<Band> Get(KaidoNetwork net) => net != null && bands.TryGetValue(net, out var l) ? l : none;

        /// <summary>区間の途中の横断歩道（枝 2 本の道なりの継ぎ目に横断歩道。交差点の中心を真ん中に描く）か。</summary>
        public static bool MidCrosswalk(KaidoNodes.Geometry g) => g != null && g.node != null && g.approaches.Count == 2 && g.throughMode && g.node.crosswalk;

        /// <summary>道路網の横断歩道の帯を作り直す。</summary>
        public static void Set(KaidoNetwork net, List<KaidoNodes.Geometry> geoms)
        {
            if (net == null) return;
            var res = new List<Band>();
            var x = net.intersection;
            if (geoms != null)
                foreach (var g in geoms)
                    foreach (var a in g.approaches)
                    {
                        bool mid = MidCrosswalk(g);
                        if (a.arm == null || (!a.arm.crosswalk && !mid)) continue;
                        Vector3 dir = a.dir; dir.y = 0f; if (dir.sqrMagnitude < 1e-8f) continue; dir.Normalize();
                        Vector3 rt = Vector3.Cross(Vector3.up, dir);
                        // 区間の途中の横断歩道は交差点の中心が真ん中（枝ごとに中心から半分ずつ）、交差点の横断歩道は枝の切り口の先
                        float c0 = mid ? 0f : a.markTrim + x.crosswalkInset, c1 = mid ? x.crosswalkLength * 0.5f : c0 + x.crosswalkLength;
                        var band = new Band { center = g.center, endPos = a.endPos, dir = dir, right = rt, s0 = c0 - Margin, s1 = c1 + Margin, side = a.half + Reach(net, a.arm.spline) };
                        // 枝に沿った距離 s0・s1・真ん中の、中心線の点と向き（曲がった枝でも縁石を下げる範囲と同じ所。交差点の中心からの直線で測るとずれる）
                        void At(float d, out Vector3 p, out Vector3 t)
                        {
                            var sp = net.splineContainer.Splines[a.arm.spline]; float len = sp.GetLength();
                            float u = sp.ConvertIndexUnit(Mathf.Clamp(a.arm.end ? len - d : d, 0f, len), PathIndexUnit.Distance, PathIndexUnit.Normalized);
                            sp.Evaluate(u, out var pp, out var tt, out _);
                            t = (Vector3)tt; t.y = 0f; t = t.sqrMagnitude > 1e-8f ? t.normalized * (a.arm.end ? -1f : 1f) : dir; p = (Vector3)pp + t * Mathf.Min(0f, d);   // 交差点の中心より手前（区間の途中の横断歩道）は延ばす
                        }
                        At(band.s0, out band.p0, out band.t0); At(band.s1, out band.p1, out band.t1);
                        At((band.s0 + band.s1) * 0.5f, out band.pm, out var tm); band.rm = Vector3.Cross(Vector3.up, tm);
                        // 枝の中心（切り口の中心 endPos）がスプラインから横にずれている枝（上下線をまとめた広い枝）は、帯もその分ずらす
                        At(a.trim, out var pT, out var tT);
                        Vector3 dT = a.endPos - pT; dT.y = 0f;
                        float off = Vector3.Dot(dT, Vector3.Cross(Vector3.up, tT));
                        band.p0 += Vector3.Cross(Vector3.up, band.t0) * off; band.p1 += Vector3.Cross(Vector3.up, band.t1) * off; band.pm += band.rm * off;
                        foreach (var o in g.approaches)
                        {
                            if (o == a || o.arm == null) continue;
                            Vector3 od = o.dir; od.y = 0f; if (od.sqrMagnitude < 1e-8f) continue; od.Normalize();
                            band.others.Add((od, Vector3.Cross(Vector3.up, od), o.markTrim, o.half + Reach(net, o.arm.spline)));
                        }
                        res.Add(band);
                    }
            bands[net] = res;
        }

        /// <summary>区間の沿道の線のいちばん外（道路の縁から）＋ReachExtra。両側の大きい方。</summary>
        static float Reach(KaidoNetwork net, int spline)
        {
            float r = MinReach;
            foreach (var l in net.sideLines)
                if (l != null && l.spline == spline)
                    r = Mathf.Max(r, KaidoSideLines.BaseOf(net, l) + Mathf.Max(0f, l.offset) + KaidoSideLines.Footprint(l) + ReachExtra);
            return r;
        }

        /// <summary>local（道路網のローカル）が入っている帯。無ければ null。</summary>
        public static Band Hit(KaidoNetwork net, Vector3 local) => Find(net, local, true);

        /// <summary>local が横断歩道の前後（隣の枝の物かは問わない。縁石を下げる所の検査用）。</summary>
        public static bool InCrosswalk(KaidoNetwork net, Vector3 local) => Find(net, local, false, Mathf.Max(0f, KaidoRoadside.Ramp - Margin)) != null;   // 縁石を下げる前後のすりつけ（Ramp）まで

        static Band Find(KaidoNetwork net, Vector3 local, bool yieldToOthers, float extra = 0f)
        {
            foreach (var b in Get(net))
            {
                Vector3 v = local - b.center; v.y = 0f;
                Vector3 e0 = local - b.p0, e1 = local - b.p1, w = local - b.pm; e0.y = 0f; e1.y = 0f; w.y = 0f;
                if (Vector3.Dot(e0, b.t0) < -extra || Vector3.Dot(e1, b.t1) > extra) continue;
                if (Mathf.Abs(Vector3.Dot(w, b.rm)) > b.side) continue;
                // 隣の枝の口より先の、その枝の車道・沿道（中心線から沿道の奥まで）は、その枝の物（帯は隣の枝の歩道に食い込まない）。角の歩道（口より手前）は帯に入る
                bool other = false;
                if (yieldToOthers) foreach (var o in b.others)
                    if (Vector3.Dot(v, o.dir) >= o.trim && Mathf.Abs(Vector3.Dot(v, o.right)) <= o.reach) { other = true; break; }
                if (other) continue;
                return b;
            }
            return null;
        }

        public static bool Free(KaidoNetwork net, Vector3 local) => Hit(net, local) == null;

        /// <summary>
        /// 半径 r の柱の根元（中心と周りの 8 点）がどれも帯の外か。立てる物の最後の位置はこれで見る（中心だけだと、帯の縁の線のちょうど上に立った柱が
        /// 座標の丸めで帯の中にも外にもなる。Off は柱の面まで帯の外へ出すので、Off の後はこれを満たす）。
        /// </summary>
        public static bool Free(KaidoNetwork net, Vector3 local, float r) => Hit(net, local, r) == null;

        /// <summary>半径 r の柱の根元（中心と周りの 8 点）が入っている帯。中心が先、無ければ縁の点。Free・Along・Off はこれで帯を見る。</summary>
        static Band Hit(KaidoNetwork net, Vector3 local, float r)
        {
            var b = Hit(net, local);
            for (int k = 0; k < 8 && r > 0f && b == null; k++)
            {
                float a = k * Mathf.PI * 0.25f;
                b = Hit(net, local + new Vector3(Mathf.Cos(a), 0f, Mathf.Sin(a)) * r);
            }
            return b;
        }

        /// <summary>
        /// 横断歩道で切る線の物（中央分離帯の歩道）の切れ目 a..b（ストリップの距離、at(距離) が縁の位置）を、横断歩道の帯の両端の線（帯の端から inset 内側）に合わせる。
        /// 上下線の両方が同じ線で切るので、斜めの横断歩道・開いていく上下線でも両側の切れ目（ノーズ）がそろう。帯が無ければ false。
        /// </summary>
        public static bool CutAt(KaidoNetwork net, System.Func<float, Vector3> at, float a, float b, float inset, out float na, out float nb)
        {
            na = a; nb = b;
            var band = Find(net, at((a + b) * 0.5f), false);
            if (band == null) return false;
            float Solve(Vector3 p, Vector3 t, float off, float guess)
            {
                float F(float d) { Vector3 v = at(d) - p; v.y = 0f; return Vector3.Dot(v, t) - off; }
                float lo = guess - 3f, hi = guess + 3f, flo = F(lo), fhi = F(hi);
                if (flo * fhi > 0f) return float.NaN;
                for (int k = 0; k < 30; k++) { float m = (lo + hi) * 0.5f, fm = F(m); if (fm * flo <= 0f) { hi = m; fhi = fm; } else { lo = m; flo = fm; } }
                return (lo + hi) * 0.5f;
            }
            float x0 = Solve(band.p0, band.t0, inset, a), x1 = Solve(band.p1, band.t1, -inset, b);
            if (float.IsNaN(x0)) x0 = Solve(band.p0, band.t0, inset, b);
            if (float.IsNaN(x1)) x1 = Solve(band.p1, band.t1, -inset, a);
            if (float.IsNaN(x0) || float.IsNaN(x1)) return false;
            na = Mathf.Min(x0, x1); nb = Mathf.Max(x0, x1);
            return nb - na > 0.1f;
        }

        /// <summary>
        /// 道に沿って立つ点（at(距離) が位置、r は柱の根元の半径）を帯の外へずらした距離。根元が帯の外（Free）ならそのまま。lo..hi の中で、交差点から遠くなる向きを先に、
        /// Step ごとに MaxShift まで探す。見つからなければ NaN（置かない）。
        /// </summary>
        public static float Along(KaidoNetwork net, System.Func<float, Vector3> at, float d, float lo, float hi, float r = 0f)
        {
            var b = Hit(net, at(d), r);
            if (b == null) return d;
            Vector3 p = at(d), q = at(Mathf.Min(hi, d + 1f));
            Vector3 v0 = p - b.center, v1 = q - b.center; v0.y = 0f; v1.y = 0f;
            float first = v1.sqrMagnitude >= v0.sqrMagnitude ? 1f : -1f;   // 交差点から遠くなる向き
            foreach (float sg in new[] { first, -first })
                for (float sh = Step; sh <= MaxShift + 1e-3f; sh += Step)
                {
                    float d2 = d + sg * sh;
                    if (d2 < lo || d2 > hi) break;
                    if (Free(net, at(d2), r)) return d2;
                }
            return float.NaN;
        }

        /// <summary>距離の並び ds を Along でずらす（帯に当たった物だけ動く。置けない物は抜く）。</summary>
        public static List<float> Along(KaidoNetwork net, System.Func<float, Vector3> at, List<float> ds, float lo, float hi, float r = 0f)
        {
            var res = new List<float>(ds.Count);
            foreach (float d in ds) { float d2 = Along(net, at, d, lo, hi, r); if (!float.IsNaN(d2)) res.Add(d2); }
            return res;
        }

        /// <summary>線で続く物の from..to のうち、帯の外の範囲（短すぎる切れ端 0.3m 未満は捨てる）。</summary>
        public static List<(float a, float b)> Open(KaidoNetwork net, System.Func<float, Vector3> at, float from, float to)
        {
            var res = new List<(float, float)>();
            if (Get(net).Count == 0) { res.Add((from, to)); return res; }
            float start = float.NaN;
            for (float d = from; ; d = Mathf.Min(to, d + Step))
            {
                bool free = Free(net, at(d));
                if (free && float.IsNaN(start)) start = d;
                if ((!free || d >= to) && !float.IsNaN(start))
                {
                    float end = free ? d : d - Step;
                    if (end - start >= 0.3f) res.Add((start, end));
                    start = float.NaN;
                }
                if (d >= to) break;
            }
            return res;
        }

        /// <summary>沿道のストリップの距離 d、横 lat（符号付き、中心から）の位置。</summary>
        public static System.Func<float, Vector3> OnStrip(List<Sample> strip, float lat)
            => d => { KaidoMeshBuilder.Interpolate(strip, d, out var p, out _, out var r, out _); return p + r * lat; };

        /// <summary>区間 spline の距離 d、横 lat（符号付き、中心から。水平な右向き）の位置。</summary>
        public static System.Func<float, Vector3> OnSpline(KaidoNetwork net, int spline, float lat)
        {
            var sp = net.splineContainer.Splines[spline];
            float len = sp.GetLength();
            return d =>
            {
                float t = sp.ConvertIndexUnit(Mathf.Clamp(d, 0f, len), PathIndexUnit.Distance, PathIndexUnit.Normalized);
                sp.Evaluate(t, out var p, out var tan, out _);
                Vector3 f = (Vector3)tan; f.y = 0f;
                Vector3 r = f.sqrMagnitude > 1e-8f ? Vector3.Cross(Vector3.up, f.normalized) : Vector3.right;
                return (Vector3)p + r * lat;
            };
        }

        /// <summary>
        /// 道に沿っていない点（標識・信号の柱）: 帯の中なら、その帯の枝に沿って交差点から遠い側へ帯の外まで動かす（別の帯に入ればもう一度）。
        /// r は柱の半径（柱の面まで帯の外に出す）。
        /// </summary>
        public static Vector3 Off(KaidoNetwork net, Vector3 local, float r = 0f)
        {
            for (int k = 0; k < 4; k++)
            {
                var b = Hit(net, local, r);   // 根元の縁だけが帯に入っている柱も動かす
                if (b == null) break;
                Vector3 e1 = local - b.p1; e1.y = 0f;
                local += b.t1 * (0.05f + r - Vector3.Dot(e1, b.t1));   // 帯の交差点から遠い端（Find と同じ線）の先まで
            }
            return local;
        }
    }
}
