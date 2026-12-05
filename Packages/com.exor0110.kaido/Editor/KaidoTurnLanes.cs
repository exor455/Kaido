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
                float tip = stopEdge - toward * back;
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
        {
            KaidoMeshBuilder.Interpolate(strip, tip, out var pos, out var fwd, out var right, out var up);
            Vector3 f = fwd * toward, r = Vector3.Cross(up, f).normalized;
            Vector3 o = pos + right * lat + up * lift;
            Vector3 P(float along, float across) => o + f * along + r * across;
            // 軸は路面の分割点で折る線（平らな長い四角だと凸の路面に沈む）。頭は小さいので 1 枚
            KaidoMarkings.LineRaw(b, strip, Mathf.Min(tip - toward * 5f, tip - toward * 1.2f), Mathf.Max(tip - toward * 5f, tip - toward * 1.2f), lat, 0.3f, lift);
            Vector3 lu = up * 0.005f;
            int i0 = b.Add(P(-1.2f, -0.45f) + lu, up, Vector2.zero), i1 = b.Add(P(-1.2f, 0.45f) + lu, up, Vector2.zero), i2 = b.Add(P(0f, 0f) + lu, up, Vector2.zero);
            b.Tri(i0, i1, i2, up, 0);
        }

        /// <summary>
        /// 右左折の矢印（長さ 5m）。tip は矢印の先の側の距離、toward は進む向き、lat は車線の中ほど、turn = +1 右折 / -1 左折。
        /// まっすぐな軸のあと、曲がる向きへ横に出て、先に三角の頭。
        /// </summary>
        internal static void Arrow(KaidoMeshBuilder.Builder b, List<Sample> strip, float tip, int toward, float lat, int turn, float lift)
        {
            KaidoMeshBuilder.Interpolate(strip, tip, out var pos, out var fwd, out var right, out var up);
            Vector3 f = fwd * toward, r = Vector3.Cross(up, f).normalized;   // 進む向きの右
            Vector3 o = pos + right * lat + up * lift;
            Vector3 P(float along, float across) => o + f * along + r * (across * turn);
            const float w = 0.15f;
            // 軸: -5m から -1.2m（路面の分割点で折る線）
            KaidoMarkings.LineRaw(b, strip, Mathf.Min(tip - toward * 5f, tip - toward * 1.2f), Mathf.Max(tip - toward * 5f, tip - toward * 1.2f), lat, 0.3f, lift);
            o += up * 0.005f;
            // 曲がり: 横へ 0.9m
            b.Quad(P(-1.2f - w, -w), P(-1.2f + w, -w), P(-1.2f + w, 0.75f), P(-1.2f - w, 0.75f), up, 0);
            // 頭: 横向きの三角
            int i0 = b.Add(P(-1.2f - 0.45f, 0.75f), up, Vector2.zero), i1 = b.Add(P(-1.2f + 0.45f, 0.75f), up, Vector2.zero), i2 = b.Add(P(-1.2f, 1.35f), up, Vector2.zero);
            b.Tri(i0, i1, i2, up, 0);
        }
    }
}
