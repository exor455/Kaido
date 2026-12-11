using System.Collections.Generic;
using UnityEngine;
using Sample = KaidoTool.Editor.KaidoMeshBuilder.Sample;

namespace KaidoTool.Editor
{
    /// <summary>
    /// 交差点の手前だけの車線（18）: 枝ごとの右折車線・左折車線。
    /// 交差点へ入ってくる側に車線を足すぶん、道幅を左右均等に広げ、中央線を対向側へずらす（出ていく側の幅は変わらない）。
    /// 入ってくる側の並び（外から）: 左折車線 → もとの車線 → 右折車線 → 中央線。
    /// 停止線の側から turnLaneLength は広がった幅のまま、その先 turnTaperLength ですりつける。枝が 3 本以上の交差点だけ。
    /// </summary>
    public static class KaidoTurnLanes
    {
        public static bool Has(KaidoNetwork.Arm a) => a != null && (a.rightTurnLane || a.leftTurnLane);

        /// <summary>この枝で左右それぞれに広げる幅（広がりきった所）。足さない・出ていくだけの一方通行・枝 2 本なら 0。</summary>
        public static float FullExtra(KaidoNetwork net, KaidoNetwork.Arm a, int armCount)
        {
            if (!Has(a) || armCount < 3 || !KaidoParallel.Approaching(net, a)) return 0f;
            return ((a.rightTurnLane ? 1 : 0) + (a.leftTurnLane ? 1 : 0)) * a.turnLaneWidth * 0.5f;
        }

        /// <summary>区間の両端の右左折車線で広がる幅の大きい方（テレインを合わせる幅など、区間全体の目安用）。</summary>
        public static float MaxExtra(KaidoNetwork net, int spline)
        {
            float m = 0f;
            foreach (var node in net.nodes)
                foreach (var a in node.arms)
                    if (a.spline == spline) m = Mathf.Max(m, FullExtra(net, a, node.arms.Count));
            return m;
        }

        /// <summary>交差点の切り口での、帯の横位置 lat の写し先（右左折車線で広がった枝）。広がっていなければそのまま。</summary>
        public static float MapEnd(KaidoNetwork net, KaidoNodes.Approach X, int armCount, float lat, bool edge)
        {
            float e = FullExtra(net, X.arm, armCount);
            if (e <= 0f) return lat;
            int side = X.arm.end ? -1 : +1;
            float left = X.arm.leftTurnLane ? X.arm.turnLaneWidth : 0f;
            return KaidoMeshBuilder.MapLat(lat, e, side * (e - left), side, edge);
        }

        /// <summary>
        /// 区間 spline のストリップに広がりを書き込む。すりつけの始まりと終わりに分割点を足す。
        /// startTrim / endTrim は交差点で切り詰めた長さ（停止線の側の基準）。addChanges なら境目を区間の変わり目（路面の塗りの端の吸い付く所）にも積む。
        /// </summary>
        public static void Apply(KaidoNetwork net, int spline, List<Sample> strip, float len, float startTrim, float endTrim, bool addChanges = false, float free0 = float.NegativeInfinity, float free1 = float.PositiveInfinity)
        {
            if (strip == null || strip.Count < 2) return;
            KaidoNetwork.Arm aStart = null, aEnd = null; int nStart = 0, nEnd = 0;
            foreach (var node in net.nodes)
                foreach (var a in node.arms)
                {
                    if (a.spline != spline) continue;
                    if (a.end) { aEnd = a; nEnd = node.arms.Count; } else { aStart = a; nStart = node.arms.Count; }
                }
            float eS = FullExtra(net, aStart, nStart), eE = FullExtra(net, aEnd, nEnd);
            if (eS <= 0f && eE <= 0f) return;
            // 車線とすりつけの長さ: 反対の端の標示の手前（free0 / free1。幅のすり付けと同じ所）までに収める。枝が短くても反対の交差点まで広がらない
            float lS = 0f, tS = 1f, lE = 0f, tE = 1f;
            if (eS > 0f) Lengths(aStart.turnLaneLength, aStart.turnTaperLength, Mathf.Min(free1, len - endTrim) - startTrim, out lS, out tS);
            if (eE > 0f) Lengths(aEnd.turnLaneLength, aEnd.turnTaperLength, len - endTrim - Mathf.Max(free0, startTrim), out lE, out tE);
            // 境目（広がりきる所・すりつけの始まり）に分割点を足す
            var cuts = new List<float>();
            if (eS > 0f) { float f = startTrim + lS; cuts.Add(f); cuts.Add(f + tS); }
            if (eE > 0f) { float f = len - endTrim - lE; cuts.Add(f); cuts.Add(f - tE); }
            foreach (float d in cuts) { Insert(strip, d); if (addChanges && d > strip[0].distance && d < strip[strip.Count - 1].distance) KaidoMarkings.AddChangePoint(spline, d); }
            for (int k = 0; k < strip.Count; k++)
            {
                var s = strip[k];
                float d = s.distance;
                float pS = 0f, pE = 0f;
                if (eS > 0f) pS = Mathf.Clamp01((startTrim + lS + tS - d) / tS);
                if (eE > 0f) pE = Mathf.Clamp01((d - (len - endTrim - lE - tE)) / tE);
                // 両端が重なる短い区間では、広い方
                if (eS * pS >= eE * pE && pS > 0f) Set(ref s, eS * pS, aStart.leftTurnLane ? aStart.turnLaneWidth * pS : 0f, +1);   // 始点側の枝: 入ってくる車は終点→始点、その左 = 右（+1）
                else if (pE > 0f) Set(ref s, eE * pE, aEnd.leftTurnLane ? aEnd.turnLaneWidth * pE : 0f, -1);                      // 終点側の枝: 入ってくる車は始点→終点、その左 = 左（-1）
                strip[k] = s;
            }
        }

        static void Set(ref Sample s, float e, float left, int side)
        {
            s.extra = e;
            s.inSide = side;
            s.inShift = side * (e - left);
        }

        static void Insert(List<Sample> strip, float d)
        {
            int n = strip.Count;
            if (d <= strip[0].distance + 0.05f || d >= strip[n - 1].distance - 0.05f) return;
            for (int k = 0; k + 1 < n; k++)
            {
                if (d <= strip[k].distance + 0.05f || d >= strip[k + 1].distance - 0.05f) continue;
                KaidoMeshBuilder.Interpolate(strip, d, out var p, out var f, out var r, out var u);
                strip.Insert(k + 1, new Sample { pos = p, forward = f, right = r, up = u, distance = d });
                return;
            }
        }

        /// <summary>
        /// 車線の長さ L とすりつけ T を、使える長さ avail に収める（枝が短いとき）。すりつけは半分まで残し、車線を先に縮める。
        /// 広がり（Apply）と区画線（Marks）が同じ長さを使う。
        /// </summary>
        public static void Lengths(float L, float T, float avail, out float l, out float t)
        {
            avail = Mathf.Max(0.1f, avail);
            t = Mathf.Min(T, Mathf.Max(avail - L, avail * 0.5f));
            l = Mathf.Max(0f, Mathf.Min(L, avail - t));
            t = Mathf.Max(0.1f, t);
        }

        /// <summary>区画線: 右左折車線の境の線（実線）と矢印。広がりきった所（停止線から turnLaneLength）に描く。</summary>
        public static void Marks(KaidoMeshBuilder.Builder b, List<Sample> strip, KaidoMarkings.EndMarks a, bool atEnd, float stopEdge, float otherEdge, float half, float lift, List<float> throughLanes = null)
        {
            if (!a.turnR && !a.turnL) return;
            int side = atEnd ? -1 : +1;                // 入ってくる車の左の側（スプラインの横位置の符号）
            int toward = atEnd ? +1 : -1;              // 入ってくる車の進む向き（距離の増減）
            KaidoMeshBuilder.WidenAt(strip, stopEdge, out float e, out _, out _);
            if (e <= 0f) return;
            float lw = a.turnWidth, L = a.turnL ? lw : 0f;
            Lengths(a.turnLength, a.turnTaper, Mathf.Abs(otherEdge - stopEdge), out float len, out _);   // 枝が短ければ反対の端の印 otherEdge の手前まで（路面の外・反対の交差点に描かない）
            float from = stopEdge - toward * len, to = stopEdge;
            float lo = Mathf.Min(from, to), hi = Mathf.Max(from, to);
            // 境の線（車線の変更禁止ではないので白の実線で区切る）
            if (a.turnR) KaidoMarkings.LineRaw(b, strip, lo, hi, side * (e - L), 0.15f, lift);
            if (a.turnL) KaidoMarkings.LineRaw(b, strip, lo, hi, side * (half + e - lw), 0.15f, lift);
            // 矢印: 停止線の 5m 手前と、さらに 20m 手前
            foreach (float back in new[] { 5f, 25f })
            {
                if (back + 5f > len) break;
                // 置いてある記号（止まれ・◇・先の矢印）と重ならない、決めた位置にいちばん近い所（右左折車線の中だけ）
                float tip = KaidoMarkings.FreeTip(stopEdge - toward * back, 5f, toward, stopEdge, from);
                if (float.IsNaN(tip)) continue;
                KaidoMarkings.Claim(tip, tip - toward * 5f, toward);
                if (a.turnR) Arrow(b, strip, tip, toward, -side * (L * 0.5f), +1, lift);                 // 右折車線の中ほど
                if (a.turnL) Arrow(b, strip, tip, toward, side * (half + e - lw * 0.5f), -1, lift);      // 左折車線の中ほど
                // 元の車線には直進の矢印（入ってくる側の車線の中ほどを、広がった並びへ写した位置）
                if (throughLanes != null)
                {
                    KaidoMeshBuilder.WidenAt(strip, tip, out float ex, out float sh, out int sd);
                    foreach (float lat in throughLanes) Straight(b, strip, tip, toward, KaidoMeshBuilder.MapLat(lat, ex, sh, sd, false), lift);
                }
            }
        }

        /// <summary>直進の矢印（長さ 5m）。tip は矢印の先の側の距離。</summary>
        internal static void Straight(KaidoMeshBuilder.Builder b, List<Sample> strip, float tip, int toward, float lat, float lift)
            => Mark(b, strip, tip, toward, lat, true, false, false, lift);

        /// <summary>右左折の矢印（長さ 5m）。tip は矢印の先の側の距離、toward は進む向き、lat は車線の中ほど、turn = +1 右折 / -1 左折。</summary>
        internal static void Arrow(KaidoMeshBuilder.Builder b, List<Sample> strip, float tip, int toward, float lat, int turn, float lift)
            => Mark(b, strip, tip, toward, lat, false, turn > 0, turn < 0, lift);

        // 矢印の形（m）。標識令の進行方向別通行区分（110）・進行方向（204）の図と、実際の路面の写真に合わせた。
        // s = 根元からの長さ（0〜5）、x = 進む向きの右への横位置
        const float ArrowLen = 5f, ShaftW = 0.15f;
        const float HeadLen = 2.5f, HeadW = 0.45f;       // 直進だけの頭（全長の半分）
        const float HeadLenWith = 2.2f;                  // 右左折と一緒のときの直進の頭
        // 右左折の頭（標識令の図の寸法）。d = 頭の上の端から根元の側への長さ
        const float FinLen = 2.2f;                       // 頭の長さ（上の端から下の端まで）
        const float FinTipAt = 1.0f;                     // 上の端から、横の先までの長さ
        const float FinGap = 0.15f;                      // 軸の縁と、頭の付け根（道と平行な辺）の間の隙間
        const float FinFoot = 0.04f;                     // 頭の下の端の幅
        const float NeckTop = 0.9f, NeckBend = 1.3f;     // 首の上の縁: 付け根に付く所 / 丸みが終わって軸の縁になる所
        const float NeckLow = 1.65f, NeckEnd = 1.75f;    // 首の下の縁: 付け根に付く所 / 軸の縁に溶ける所
        /// <summary>矢印が車線の中ほどから横に張り出す幅（右左折の頭の先。軸の向こうの縁から 0.6m）。</summary>
        internal const float ArrowReach = 0.525f;

        /// <summary>
        /// 車線の矢印 1 つ（長さ 5m）。直進・右折・左折を 1 つの形として描く。
        /// 直進: 細い軸（0.15m）の先に、長さ 2.5m・幅 0.45m の細長い頭。
        /// 右左折: 軸の先が丸く横へ曲がり、軸から 0.15m 離れた三角の頭（付け根は道と平行、先は横、長さ 2.2m）の中ほどにつながる。
        /// 直進＋右左折: 上に直進の頭（2.2m）、0.3m あけて、同じ右左折の頭が軸の横に付く。
        /// 全部の点を道に沿って置く（曲がった坂でも路面に沿う）。squeeze は狭い車線で横だけ縮める倍率。
        /// </summary>
        internal static void Mark(KaidoMeshBuilder.Builder b, List<Sample> strip, float tip, int toward, float lat, bool straight, bool right, bool left, float lift, float squeeze = 1f)
        {
            if (!straight && !right && !left) return;
            float tail = tip - toward * ArrowLen;
            if (!KaidoMarkings.InShare(Mathf.Min(tip, tail), Mathf.Max(tip, tail), lat - ArrowReach * squeeze, lat + ArrowReach * squeeze)) return;   // 取り分の外へ出る車線には描かない
            Vector3 up = Vector3.up;
            Vector3 P(float s, float x)
            {
                KaidoMeshBuilder.Interpolate(strip, tail + toward * s, out var p, out _, out var r, out var u);
                up = u;
                return p + r * (lat + toward * x * squeeze) + u * (lift + KaidoMarkings.StackLift);
            }
            void Tri(Vector2 a, Vector2 c, Vector2 d)
            {
                Vector3 pa = P(a.y, a.x), pc = P(c.y, c.x), pd = P(d.y, d.x);
                int i = b.Add(pa, up, Vector2.zero); b.Add(pc, up, Vector2.zero); b.Add(pd, up, Vector2.zero);
                b.Tri(i, i + 1, i + 2, up, 0);
            }
            void Quad(Vector2 a0, Vector2 a1, Vector2 b1, Vector2 b0) { Tri(a0, a1, b1); Tri(a0, b1, b0); }
            const float Step = 0.5f;   // 道に沿ってこれ以下に区切る（長い 1 枚は曲がった坂で路面に潜る）
            float hs = ShaftW * 0.5f;
            // 軸: 根元から to まで
            void Shaft(float to)
            {
                int n = Mathf.Max(1, Mathf.CeilToInt(to / Step));
                for (int k = 0; k < n; k++)
                {
                    float s0 = to * k / n, s1 = to * (k + 1) / n;
                    Quad(new Vector2(-hs, s0), new Vector2(hs, s0), new Vector2(hs, s1), new Vector2(-hs, s1));
                }
            }
            // 細長い三角: 根元 from（左右の端 x0・x1）から先 (0, to) へ
            void Taper(float from, float to, float x0, float x1)
            {
                int n = Mathf.Max(1, Mathf.CeilToInt((to - from) / Step));
                for (int k = 0; k < n; k++)
                {
                    float t0 = (float)k / n, t1 = (float)(k + 1) / n;
                    Vector2 a0 = new Vector2(x0 * (1 - t0), Mathf.Lerp(from, to, t0)), a1 = new Vector2(x1 * (1 - t0), Mathf.Lerp(from, to, t0));
                    Vector2 b0 = new Vector2(x0 * (1 - t1), Mathf.Lerp(from, to, t1)), b1 = new Vector2(x1 * (1 - t1), Mathf.Lerp(from, to, t1));
                    if (k == n - 1) Tri(a0, a1, b0); else Quad(a0, a1, b1, b0);
                }
            }
            // 右左折の部分。top = 頭の上の端、side = +1 右 / -1 左、far = 首が届く軸の側の端（軸が上へ続くなら軸の縁、軸がここで曲がるなら向こうの縁）。
            // 頭: 軸の縁から隙間をあけた、道と平行な付け根を持つ三角。先は横、下の端は首より下まで伸びる。
            // 首: 付け根の中ほどから丸く軸へ。上の縁は大きい丸み、下の縁は小さい丸み
            void Fin(float top, int side, float far)
            {
                float g = hs + FinGap;
                Vector2 V(float x, float d) => new Vector2(side * x, top - d);
                float Outer(float d) => d <= FinTipAt
                    ? Mathf.Lerp(g, ArrowReach, d / FinTipAt)
                    : Mathf.Lerp(ArrowReach, g + FinFoot, (d - FinTipAt) / (FinLen - FinTipAt));
                var head = new[] { 0f, 0.5f, FinTipAt, 1.4f, 1.8f, FinLen };
                for (int k = 1; k < head.Length; k++)
                {
                    float d0 = head[k - 1], d1 = head[k];
                    if (k == 1) Tri(V(g, d0), V(Outer(d1), d1), V(g, d1));
                    else Quad(V(g, d0), V(Outer(d0), d0), V(Outer(d1), d1), V(g, d1));
                }
                float FarEdge(float d)
                {
                    if (d >= NeckBend) return far;
                    float c = (NeckBend - d) / (NeckBend - NeckTop);
                    return Mathf.Max(far, g - (g + hs) * Mathf.Sqrt(Mathf.Max(0f, 1f - c * c)));
                }
                float NearEdge(float d)
                {
                    if (d <= NeckLow) return g;
                    float u = (d - NeckLow) / (NeckEnd - NeckLow);
                    return Mathf.Lerp(g, hs, u * (2f - u));
                }
                var neck = new[] { NeckTop, 0.92f, 0.95f, 1.0f, 1.1f, 1.2f, NeckBend, NeckLow, 1.7f, NeckEnd };
                for (int k = 1; k < neck.Length; k++)
                {
                    float d0 = neck[k - 1], d1 = neck[k];
                    Quad(V(FarEdge(d0), d0), V(NearEdge(d0), d0), V(NearEdge(d1), d1), V(FarEdge(d1), d1));
                }
            }
            if (straight)
            {
                bool turn = right || left;
                float head = turn ? HeadLenWith : HeadLen;
                Shaft(ArrowLen - head);
                Taper(ArrowLen - head, ArrowLen, -HeadW * 0.5f, HeadW * 0.5f);
                // 右左折の頭は、直進の頭の 0.3m 下から
                float top = ArrowLen - head - 0.3f;
                if (right) Fin(top, +1, hs);
                if (left) Fin(top, -1, hs);
            }
            else
            {
                // 軸は首の下まで。その先は首が丸く曲がって頭につながる。左右の両方なら真ん中で分かれる
                Shaft(ArrowLen - NeckEnd);
                float far = right && left ? 0f : -hs;
                if (right) Fin(ArrowLen, +1, far);
                if (left) Fin(ArrowLen, -1, far);
            }
        }
    }
}
