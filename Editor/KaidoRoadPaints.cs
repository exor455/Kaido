using System.Collections.Generic;
using UnityEngine;
using RoadPaint = KaidoTool.KaidoNetwork.RoadPaint;
using PaintTarget = KaidoTool.KaidoNetwork.PaintTarget;

namespace KaidoTool.Editor
{
    /// <summary>
    /// 路面の塗り（KaidoNetwork.roadPaints）の編集。「区間・種類（・左右）ごとに、その範囲を何で塗るか」の情報。
    /// なぞる＝塗る（重なる既存の塗りは重なる所だけ切り取って上書き）、消す＝その範囲の塗りを外して区間の設定（元の線）に戻す。
    /// 同じ値で重なる・つながる塗りは 1 本にまとめる。橋（PaintTarget.Bridge）は区間の bridges に足す・外す。
    /// 「テレインを合わせない」（PaintTarget.NoTerrain）は値を持たない範囲だけの塗り（KaidoTerrainTool が見る）。
    /// </summary>
    public static class KaidoRoadPaints
    {
        const float MinLen = 0.05f;    // これより短い切れ端は捨てる (m)
        const float JoinGap = 0.05f;   // これ以下の隙間はつなぐ (m)

        /// <summary>左右を見る種類（車線の境・外側線）か。中央線・中央のポールは見ない。</summary>
        public static bool UsesSide(PaintTarget t) => t == PaintTarget.LaneLine || t == PaintTarget.EdgeLine;

        static float Len(KaidoNetwork net, int spline)
            => net.splineContainer != null && spline >= 0 && spline < net.splineContainer.Splines.Count ? Mathf.Max(1e-3f, net.splineContainer.Splines[spline].GetLength()) : 1f;

        static void Order(RoadPaint r) { if (r.from > r.to) { float t = r.from; r.from = r.to; r.to = t; } r.from = Mathf.Clamp01(r.from); r.to = Mathf.Clamp01(r.to); }

        static bool Same(RoadPaint r, int spline, bool left, PaintTarget target)
            => r != null && r.spline == spline && r.target == target && (!UsesSide(target) || r.left == left);

        /// <summary>p の範囲を p で塗る。同じ区間・種類（・左右）で重なる既存の塗りは重なる所だけ切り取る。</summary>
        public static void Paint(KaidoNetwork net, RoadPaint p)
        {
            if (net == null || p == null) return;
            Order(p);
            if (!UsesSide(p.target)) p.left = false;
            if (p.target == PaintTarget.NoTerrain) { p.kind = 0; p.size = 0f; }
            if ((p.to - p.from) * Len(net, p.spline) < MinLen) return;
            if (p.target == PaintTarget.Bridge) { var seg = net.Segment(p.spline); if (seg != null) KaidoGradeSep.AddBridge(seg, p.from, p.to); return; }
            Subtract(net, p.spline, p.left, p.from, p.to, p.target);
            net.roadPaints.Add(p);
            Merge(net, p.spline, p.left, p.target);
        }

        /// <summary>区間 spline の [lo,hi]（割合）から target の塗りを外す。中央線・ポールは left を見ない。</summary>
        public static void Erase(KaidoNetwork net, int spline, bool left, float lo, float hi, PaintTarget target)
        {
            if (net == null) return;
            if (lo > hi) { float t = lo; lo = hi; hi = t; }
            if (target == PaintTarget.Bridge) { KaidoGradeSep.RemoveBridge(net.Segment(spline), lo, hi, MinLen / Len(net, spline)); return; }
            Subtract(net, spline, left, lo, hi, target);
        }

        static void Subtract(KaidoNetwork net, int spline, bool left, float lo, float hi, PaintTarget target)
        {
            float min = MinLen / Len(net, spline);
            var add = new List<RoadPaint>();
            for (int i = net.roadPaints.Count - 1; i >= 0; i--)
            {
                var r = net.roadPaints[i];
                if (!Same(r, spline, left, target)) continue;
                Order(r);
                if (r.to <= lo || r.from >= hi) continue;
                bool keepA = lo - r.from >= min, keepB = r.to - hi >= min;
                if (keepA && keepB) { var c = Clone(r); c.from = hi; add.Add(c); r.to = lo; }
                else if (keepA) r.to = lo;
                else if (keepB) r.from = hi;
                else net.roadPaints.RemoveAt(i);
            }
            net.roadPaints.AddRange(add);
        }

        static RoadPaint Clone(RoadPaint r) => new RoadPaint { target = r.target, spline = r.spline, left = r.left, from = r.from, to = r.to, kind = r.kind, size = r.size };

        static bool SameValues(RoadPaint a, RoadPaint b) => a.kind == b.kind && (a.target != PaintTarget.CenterPole || Mathf.Approximately(a.size, b.size));

        static void Merge(KaidoNetwork net, int spline, bool left, PaintTarget target)
        {
            float gap = JoinGap / Len(net, spline);
            bool again = true;
            while (again)
            {
                again = false;
                for (int i = 0; i < net.roadPaints.Count && !again; i++)
                {
                    var a = net.roadPaints[i];
                    if (!Same(a, spline, left, target)) continue;
                    for (int j = i + 1; j < net.roadPaints.Count; j++)
                    {
                        var b = net.roadPaints[j];
                        if (!Same(b, spline, left, target) || !SameValues(a, b)) continue;
                        Order(a); Order(b);
                        if (b.from > a.to + gap || a.from > b.to + gap) continue;
                        a.from = Mathf.Min(a.from, b.from); a.to = Mathf.Max(a.to, b.to);
                        net.roadPaints.RemoveAt(j);
                        again = true;
                        break;
                    }
                }
            }
        }
    }
}
