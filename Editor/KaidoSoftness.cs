using System.Collections.Generic;
using System.Reflection;
using Unity.Mathematics;
using UnityEditor;
using UnityEngine;
using UnityEngine.Splines;

namespace KaidoTool.Editor
{
    /// <summary>
    /// 点の柔らかさ。値は Splines の点ごとの tension に保存する（シーン・Undo・報告ファイルにそのまま残る）。0 = 角ばる、0.5 = 標準、1 = 丸い。
    /// 規則は 1 つ: 自動（AutoSmooth）の点の接線 = 標準（tension 0.5）の自動の接線 × (tension / 0.5)。
    /// Splines 2.5 の tension は点の間隔の重み（Catmull-Rom の α）で、等間隔の点では形が変わらないので、Kaido は接線の長さとして使う。
    /// 生成の最初に Apply で道路網の全部の点へ当てる（Splines が点の移動などで接線を作り直しても、ここで戻る）。標準の点は何も変わらない。
    /// </summary>
    public static class KaidoSoftness
    {
        public const float Standard = SplineUtility.CatmullRomTension;   // 0.5
        public const float Max = 1f;
        public const float Step = 0.05f;

        static readonly FieldInfo knotsField = typeof(Spline).GetField("m_Knots", BindingFlags.NonPublic | BindingFlags.Instance);
        static readonly MethodInfo setDirty = typeof(Spline).GetMethod("SetDirtyNoNotify", BindingFlags.NonPublic | BindingFlags.Instance);

        /// <summary>刻み（Step）に丸めて 0〜Max に収める。刻みは割り算で作るので 0.5 は誤差なく 0.5 になる。</summary>
        public static float Snap(float t) => Mathf.Round(Mathf.Clamp(t, 0f, Max) / Step) / Mathf.Round(1f / Step);

        /// <summary>柔らかさを変えられる点か（自動の接線の点。平行な区間は親から作られるので変えない）。</summary>
        public static bool Can(KaidoNetwork net, int s, int k)
        {
            if (net == null || net.splineContainer == null || s < 0 || s >= net.splineContainer.Splines.Count) return false;
            var sp = net.splineContainer.Splines[s];
            return k >= 0 && k < sp.Count && sp.GetTangentMode(k) == TangentMode.AutoSmooth && !KaidoStroke.IsParallel(net, s);
        }

        /// <summary>点 k の柔らかさを t にする（Ctrl+Z で戻せる）。Spline.Changed → KaidoSplineWatcher が点を動かすときと同じく周りだけ作り直す。</summary>
        public static bool Set(KaidoNetwork net, int s, int k, float t)
        {
            if (!Can(net, s, k)) return false;
            var sp = net.splineContainer.Splines[s];
            t = Snap(t);
            if (t == sp.GetAutoSmoothTension(k)) return false;
            Undo.RecordObject(net.splineContainer, "Change road point softness");
            sp.SetAutoSmoothTension(k, t);
            Apply(sp);
            EditorUtility.SetDirty(net.splineContainer);
            return true;
        }

        public static void Apply(KaidoNetwork net)
        {
            if (net == null || net.splineContainer == null) return;
            foreach (var sp in net.splineContainer.Splines) Apply(sp);
        }

        /// <summary>自動の接線の点すべてに規則を当てる（形が同じ点は書かない）。</summary>
        public static void Apply(Spline sp)
        {
            List<BezierKnot> knots = null;
            for (int k = 0; k < sp.Count; k++)
            {
                // 標準の点は Splines の自動の接線そのもの（書き直さない。向きを今の向きから作り直すと誤差が積み重なり、作り直すたびに形が揺れる）
                float t = sp.GetAutoSmoothTension(k);
                if (sp.GetTangentMode(k) != TangentMode.AutoSmooth || t == Standard) continue;
                var kn = sp[k];
                var b = SplineUtility.GetAutoSmoothKnot(kn.Position, sp.Previous(k).Position, sp.Next(k).Position, math.mul(kn.Rotation, math.up()), Standard);
                float f = t / Standard;
                b.TangentIn *= f; b.TangentOut *= f;
                if (math.abs(math.dot(b.Rotation.value, kn.Rotation.value)) > 0.9999999f) b.Rotation = kn.Rotation;   // 向きが誤差だけ違うなら今の向き（何度当てても同じ）
                if (b.Equals(kn)) continue;
                if (knots == null) knots = (List<BezierKnot>)knotsField.GetValue(sp);
                knots[k] = b;
            }
            if (knots != null) Invalidate(sp);
        }

        // Splines がシーンビューに描く線（黄色い線）の覚え。点を通知なしで書くと古い形のまま残り、線が道とカーソルの点から外れて見えるので、一緒に捨てる
        static readonly System.Collections.IDictionary drawCache = FindDrawCache();
        static System.Collections.IDictionary FindDrawCache()
        {
            try
            {
                System.Type t = null;
                foreach (var a in System.AppDomain.CurrentDomain.GetAssemblies()) { t = a.GetType("UnityEditor.Splines.SplineCacheUtility"); if (t != null) break; }
                return t?.GetField("s_SplineCacheTable", BindingFlags.NonPublic | BindingFlags.Static)?.GetValue(null) as System.Collections.IDictionary;
            }
            catch (System.Exception) { return null; }
        }

        /// <summary>Splines の長さと、シーンビューに描く線の覚え（キャッシュ）を捨てる（点を直接書いた後・Undo の後）。</summary>
        public static void Invalidate(Spline sp)
        {
            setDirty.Invoke(sp, null);
            if (drawCache != null && drawCache.Contains(sp)) drawCache.Remove(sp);
        }
    }
}
