using System.Collections.Generic;
using UnityEditor;
using UnityEngine;
using UnityEngine.Splines;

namespace KaidoTool.Editor
{
    /// <summary>
    /// サンプルの道路網（GameObject/Kaido/Create Sample Road Network、Kaido のウィンドウのボタン）。
    /// 道具と同じ「描く」処理で引くので、出来上がりは手で引いたものと同じ。平らな地面（500m 四方）も置く。
    /// 入っているもの: 4 車線の幹線、T 字（一時停止・止まれ）、十字路（信号）、歩道、区間の途中の横断歩道、カーブとガードレール、電柱。
    /// </summary>
    public static class KaidoSample
    {
        [MenuItem("GameObject/Kaido/Create Sample Road Network", false, 11)]
        public static void CreateMenu() => Create();

        public static KaidoNetwork Create()
        {
            // シーンビューの見ている所に置く
            var view = SceneView.lastActiveSceneView;
            Vector3 o = view != null ? view.pivot : Vector3.zero;
            o.y = 0f;
            Undo.IncrementCurrentGroup();
            int group = Undo.GetCurrentGroup();

            var ground = GameObject.CreatePrimitive(PrimitiveType.Plane);
            ground.name = "Kaido Sample Ground";
            ground.transform.position = o + Vector3.down * 0.05f;
            ground.transform.localScale = new Vector3(50f, 1f, 50f);
            var gm = GroundMaterial();
            if (gm != null) ground.GetComponent<MeshRenderer>().sharedMaterial = gm;
            Undo.RegisterCreatedObjectUndo(ground, "Create Kaido sample");

            var net = KaidoGenerator.CreateNetwork();
            net.gameObject.name = "Kaido Sample";
            net.transform.position = Vector3.zero;
            bool auto = net.autoRegenerate; net.autoRegenerate = false;
            Vector3 P(float x, float z) => new Vector3(o.x + x, o.y, o.z + z);

            // 幹線（4 車線、東西 400m）
            KaidoRoadTypes.Apply(net, -1, KaidoRoadTypes.RoadType.Local4);
            KaidoStroke.DrawPath(net, Line(P(-200, 0), P(200, 0)));
            // 十字路: 南北の 2 車線＋歩道（幹線を横切るので交差点になる）
            KaidoRoadTypes.Apply(net, -1, KaidoRoadTypes.RoadType.LocalSidewalk);
            KaidoStroke.DrawPath(net, Line(P(80, -150), P(80, 150)));
            // T 字: 幹線から北へ、途中から西へ曲がる 2 車線
            KaidoRoadTypes.Apply(net, -1, KaidoRoadTypes.RoadType.Local);
            var bend = new List<Vector3> { P(-90, 0), P(-90, 60) };
            for (int i = 1; i <= 12; i++) { float a = Mathf.PI * 0.5f * i / 12f; bend.Add(P(-90 - 40f + 40f * Mathf.Cos(a), 60 + 40f * Mathf.Sin(a))); }
            bend.Add(P(-200, 100));
            KaidoStroke.DrawPath(net, Line(bend.ToArray()));
            // 土の道（南西）
            KaidoRoadTypes.Apply(net, -1, KaidoRoadTypes.RoadType.Dirt);
            KaidoStroke.DrawPath(net, Line(P(-30, 0), P(-60, -60), P(-140, -110)));
            KaidoRoadTypes.Apply(net, -1, KaidoRoadTypes.RoadType.Local);

            KaidoNodes.SyncSegments(net);
            KaidoNodes.SyncNodes(net);
            // 十字路に信号、区間の途中に横断歩道
            foreach (var n in net.nodes)
                if (n.arms.Count >= 4)
                {
                    n.signal.mode = KaidoNetwork.SignalMode.Fixed; n.signal.autoPlan = true;
                    foreach (var a in n.arms) a.crosswalk = true;
                }
            KaidoStroke.AddCrosswalkAt(net, P(-150, 0));
            // 沿道: 幹線の両側に歩道、カーブの外側にガードレール、T 字の道に電柱
            var sps = net.splineContainer.Splines;
            for (int i = 0; i < sps.Count; i++)
            {
                var mid = (Vector3)sps[i].EvaluatePosition(0.5f);
                var seg = net.segments[i];
                if (seg.width >= 13f)
                    foreach (bool left in new[] { true, false })
                    {
                        var sw = KaidoNetwork.SideLine.Create(KaidoNetwork.RoadsideType.Sidewalk, i, left);
                        sw.material = KaidoPresets.FindSidewalkMaterial("Interlocking", net.style);
                        KaidoSideLines.Paint(net, sw);
                        KaidoSideLines.Paint(net, KaidoNetwork.SideLine.Create(KaidoNetwork.RoadsideType.Curb, i, left));
                    }
                if (mid.x < o.x - 100f && mid.z > o.z + 50f)
                {
                    var gr = KaidoNetwork.SideLine.Create(KaidoNetwork.RoadsideType.Guardrail, i, false, 0.3f, 0.9f);
                    gr.variant = 3;   // カーブの外側: 反射材と矢印板
                    KaidoSideLines.Paint(net, gr);
                    KaidoSideLines.Paint(net, KaidoNetwork.SideLine.Create(KaidoNetwork.RoadsideType.UtilityPole, i, true));
                }
            }
            net.autoRegenerate = auto;
            KaidoGenerator.Regenerate(net);
            Undo.CollapseUndoOperations(group);
            Selection.activeGameObject = net.gameObject;
            if (view != null) view.LookAt(o, Quaternion.Euler(45f, 20f, 0f), 260f);
            return net;
        }

        /// <summary>地面は土のプリセットを草色にしたもの（土の道が地面に溶けないように）。KaidoData/Generated に 1 つだけ作る。</summary>
        static Material GroundMaterial()
        {
            string path = KaidoGenerator.GeneratedRoot + "/Kaido Sample Ground.mat";
            var mat = AssetDatabase.LoadAssetAtPath<Material>(path);
            if (mat != null) return mat;
            var dirt = KaidoPresets.FindPreset("Dirt", KaidoNetwork.Style.Realistic);
            if (dirt == null) return null;
            mat = new Material(dirt) { name = "Kaido Sample Ground", color = new Color(0.55f, 0.72f, 0.38f) };
            KaidoGenerator.EnsureFolder(KaidoGenerator.GeneratedRoot);
            AssetDatabase.CreateAsset(mat, path);
            return mat;
        }

        /// <summary>折れ線を 2m ごとの点の列にする（ドラッグと同じく、間隔はブラシの点間隔で間引かれる）。</summary>
        static List<Vector3> Line(params Vector3[] pts)
        {
            var res = new List<Vector3>();
            for (int i = 0; i + 1 < pts.Length; i++)
            {
                int n = Mathf.Max(1, Mathf.CeilToInt(Vector3.Distance(pts[i], pts[i + 1]) / 2f));
                for (int k = 0; k < n; k++) res.Add(Vector3.Lerp(pts[i], pts[i + 1], k / (float)n));
            }
            res.Add(pts[pts.Length - 1]);
            return res;
        }

        static List<Vector3> Line(List<Vector3> pts) => Line(pts.ToArray());
    }
}
