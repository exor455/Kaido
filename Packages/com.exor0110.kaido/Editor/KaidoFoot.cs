using UnityEngine;

namespace KaidoTool.Editor
{
    /// <summary>
    /// 立てる物の根元の地面: 車道の高さから Below〜Above にある路面・沿道の上面（歩道・床版など）のいちばん高いもの。無ければテレイン。
    /// 根元の高さそのもの（板の高さの範囲・地面の下へ伸ばせる長さ）は KaidoStandPlace.Foot の 1 つの規則で決める。
    /// 道路網のローカルで扱う。路面と沿道のメッシュができてから作る（標識・信号は最後に作るので、その時の形を使う）。
    /// </summary>
    public class KaidoFoot
    {
        const float Below = 1.5f;   // 車道の高さからこれだけ下までの面を探す（側溝・下り勾配）
        const float Above = 0.4f;   // 車道の高さからこれだけ上までの面（歩道の上面）。柵・植え込みの上面は入れない
        const float Level = 3f;     // 車道を探す高さ: 元の高さ ±これ（立体交差の上下の別の道路は見ない）
        const float RingStep = 1f, RingMax = 6f;     // まわりの車道を探す輪の間隔と最大の半径 (m)

        readonly KaidoNetwork net;
        readonly KaidoRoadCover surf = new KaidoRoadCover();
        readonly KaidoRoadCover road;            // 車道（生成が作ったものを使い回す）。null なら surf に車道も入っている
        readonly KaidoRoadCover roadOnly;        // 車道だけ（メッシュから作ったとき）
        readonly System.Func<KaidoRoadCover> sideOf; KaidoRoadCover side;   // 沿道の面。初めて使うときに作る（立てる物が無ければ作らない）

        /// <summary>作ったばかりの車道と沿道の面から（メッシュを読み直さない。生成の 1 回の中で標識・信号・付属物が使い回す）。</summary>
        public KaidoFoot(KaidoNetwork net, KaidoRoadCover road, System.Func<KaidoRoadCover> side)
        {
            this.net = net;
            this.road = road; sideOf = side;
        }

        public KaidoFoot(KaidoNetwork net)
        {
            this.net = net;
            surf.AddRoad(KaidoGenerator.RoadMesh(net));
            roadOnly = new KaidoRoadCover(); roadOnly.AddRoad(KaidoGenerator.RoadMesh(net));
            foreach (Transform c in net.transform)
                if (c.name.StartsWith(KaidoNetwork.RoadsideChildName) && !c.name.StartsWith(KaidoNetwork.RoadsideColliderChildName))
                    foreach (var mf in c.GetComponentsInChildren<MeshFilter>(true))
                        if (mf.sharedMesh != null) surf.AddRoad(mf.sharedMesh);
        }

        public KaidoNetwork Net => net;
        /// <summary>車道の面（生成が作ったもの、無ければメッシュから作ったもの）。</summary>
        public KaidoRoadCover RoadCover => road ?? roadOnly;

        /// <summary>
        /// local のまわりの車道の路面の高さ: 水平 RingMax m 以内（RingStep ごとの輪）の車道のいちばん高いもの。
        /// 鋭角の角・横の傾きでは近い枝ほど低いことがあるので、まわりの車道（その所の歩道の元になる車道を含む）の高い方を使う。
        /// 元の高さ ±Level の車道だけ。無ければ元の高さ。
        /// </summary>
        public float RoadLevel(Vector3 local)
        {
            var rc = RoadCover;
            if (rc == null || rc.Empty) return local.y;
            float best = float.NaN;
            for (float r = 0f; r <= RingMax + 1e-3f; r += RingStep)
            {
                int n = r <= 0f ? 1 : Mathf.Max(8, Mathf.CeilToInt(2f * Mathf.PI * r / RingStep));
                for (int k = 0; k < n; k++)
                {
                    float a = k * 2f * Mathf.PI / n;
                    float y = rc.Height(local + new Vector3(Mathf.Cos(a), 0f, Mathf.Sin(a)) * r, Level);
                    if (!float.IsNaN(y) && (float.IsNaN(best) || y > best)) best = y;
                }
            }
            return float.IsNaN(best) ? local.y : best;
        }

        /// <summary>
        /// local（道路網のローカル）の地面の高さ: 車道の高さ level から Below〜Above にある路面・沿道の上面（歩道・床版など）のいちばん高いもの。
        /// 無ければテレイン。どちらも無ければ NaN。立てる物の根元は KaidoStandPlace.Foot が決める（これを使う）。
        /// </summary>
        public float Ground(Vector3 local, float level)
        {
            if (side == null && sideOf != null) side = sideOf();
            Vector3 q = local; q.y = level + (Above - Below) * 0.5f;
            float y = surf.Height(q, (Above + Below) * 0.5f);
            foreach (var c in new[] { road, side })   // 車道と沿道のいちばん高いもの
                if (c != null) { float cy = c.Height(q, (Above + Below) * 0.5f); if (float.IsNaN(y) || cy > y) y = cy; }
            if (!float.IsNaN(y)) return y;
            Vector3 w = net.transform.TransformPoint(local);
            float ty = KaidoTerrainTool.TerrainY(w);
            return float.IsNaN(ty) ? float.NaN : net.transform.InverseTransformPoint(new Vector3(w.x, ty, w.z)).y;
        }
    }
}
