using System;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Splines;

namespace KaidoTool
{
    /// <summary>
    /// 道路ネットワーク 1 つ。1 つの SplineContainer に複数のスプライン（道路の区間）を持ち、
    /// 区間の端が集まる所が交差点（Node）。エディタ専用で、VRChat SDK があればビルド時に除去される。
    /// 座標はすべてこのオブジェクトのローカル（スプライン子は常に原点・無回転）。
    /// </summary>
    [AddComponentMenu("Kaido/Kaido Road Network")]
    [SelectionBase]   // シーンビューで道路（子のメッシュ）をクリックしても道路網が選ばれる
    public class KaidoNetwork : MonoBehaviour
#if KAIDO_VRCSDK
        , VRC.SDKBase.IEditorOnly
#endif
    {
        public const string SplineChildName = "Spline (EditorOnly)";
        public const string MeshChildName = "Road Mesh";
        public const string ColliderChildName = "Road Collider";
        public const string MarkingsChildName = "Road Markings";
        public const string AttachmentsChildName = "Attachments";
        public const string SignsChildName = "Signs";
        public const string RoadsideChildName = "Road Roadside";
        public const string SignalsChildName = "Road Signals";
        public const string RoadsideColliderChildName = "Road Roadside Collider";

        public enum Side { Right, Left, Both, Center }
        /// <summary>中央線の線種。Double = 実線 2 本、SolidDashed = 始点→終点の車の側が実線・反対側が白の破線（片側だけはみ出し禁止）、DashedSolid はその逆。</summary>
        public enum LineStyle { None, Solid, Dashed, Double, SolidDashed, DashedSolid }
        /// <summary>車線の路面の矢印（進める向き）。Auto は自動（車線が増える所では、増えた車線に右折・元の車線に直進。それ以外は描かない）。</summary>
        public enum LaneArrow { Auto, None, Straight, Right, Left, StraightRight, StraightLeft, RightLeft }
        public enum LineColor { White, Yellow }
        public enum ArmKind { Through, SideRoad }
        public enum RoadsideType { Guardrail, GuardPipe, GuardCable, ConcreteWall, Curb, Sidewalk, PedestrianFence, Delineator, SoundWall, Driveway, BoxBeam, WoodRail, BridgeRail, StreetLight, UtilityPole, Gutter, Prefab, StreetTree, BusStop, CenterPole, CircuitKerb, Hedge, MeshFence, Chevron, CurveMirror }   // 並びは保存値なので末尾に足す
        /// <summary>交差点の脇道の口で、本線の歩道をどうするか。Auto は Wrap（日本の公道ではほとんど巻き込み。Continue は歩行者優先で整備した所などの特例）。</summary>
        public enum SidewalkMode { Auto, Wrap, Continue }

        public enum OneWay { None, Forward, Backward }
        /// <summary>幅・車線の変わる区間で、すり付けをどこに置くか。End = 終点側の交差点の印の手前、Start = 始点側の印の先、Middle = 真ん中、Manual = 始まりからの距離、Linear = 区間全体で直線（以前の形）。</summary>
        public enum LaneChangeAt { End, Start, Middle, Manual, Linear }
        public enum Style { Realistic, Toon }   // Forward = 始点→終点の向きだけ通れる

        /// <summary>
        /// 沿道（防護柵・歩道・縁石・電柱など）の「この範囲に何があるか」の情報。道路の区間に寄り添い、座標は持たない。
        /// 「どの区間の、どこからどこまで（区間の長さに対する割合）、左右どちら、どの層、層の基準から何 m」だけを持ち、
        /// 形は毎回その区間のスプラインから計算するので、道路を編集しても平行のまま付いてくる。
        /// なぞる＝その範囲を塗る（同じ物・置けない組み合わせは上書きし、つながる範囲は 1 本にまとまる）。KaidoSideLines が扱う。
        /// 層: 0 = 道路の縁が基準、1 = 層 0 の物（歩道など）の外縁が基準、2 = 層 1 の物の外縁、…（外へ順に積む）。
        /// </summary>
        [Serializable]
        public class SideLine
        {
            public RoadsideType type = RoadsideType.Guardrail;
            public int spline;                        // 親の区間
            public bool left;                         // 始点→終点に向かって左側
            [Range(0f, 1f)] public float from = 0f;   // 区間の長さに対する割合
            [Range(0f, 1f)] public float to = 1f;
            [Tooltip("道路の縁から外側への距離 (m)。負なら車道側")]
            public float offset = 0f;
            [Tooltip("歩道の幅・壁の高さ・支柱の間隔など。0 なら種類の既定値")]
            [Min(0f)] public float size = 0f;
            public Color color = Color.white;
            [Tooltip("歩道面のマテリアル（歩道だけ）。空なら色で塗る。縁石は色のまま")]
            public Material material;
            [Tooltip("層。0 = 道路の縁から、1 = その外の歩道などの外縁から、…")]
            [Min(0)] public int layer = 0;
            [HideInInspector] public bool curb = true;   // 移行前のデータだけ: 縁石付きの歩道（7 で歩道＋縁石の 2 本に分ける。今は使わない）
            [Tooltip("種類。側溝: 0 = 蓋（10m ごとにグレーチング）、1 = グレーチングだけ、2 = 蓋なし、3 = L 形。ガードレール: 1 = 反射材。ガードケーブル: 0 / 1 / 2 = ケーブル 3 / 4 / 5 本。線形誘導標: 0 = 黒地に黄緑、1 = 黄緑地に赤、2 = 黄色地に黒。道路照明: 0 = 光らせない、1 = 焼き込み、2 = 光の輪")]
            public int variant = 0;
            [Tooltip("寸法 (m、0 なら既定)。街路樹: x = 植えますの横（道路に直角、1.0）、y = 縦（道路に沿う、1.2）、z = 縁取りの幅（0.08）")]
            public Vector3 dims = Vector3.zero;
            [Tooltip("並べるプレハブ（プレハブの種類だけ）。+Z が進行方向、+X が道路の外側")]
            public GameObject prefab;

            /// <summary>種類ごとの既定値（色・位置）で作る。</summary>
            public static SideLine Create(RoadsideType t, int spline, bool left, float from = 0f, float to = 1f)
            {
                var r = new SideLine { type = t, spline = spline, left = left, from = from, to = to };
                r.color = DefaultColor(t);
                r.curb = false;
                if (t == RoadsideType.Delineator) r.offset = -0.15f;
                return r;
            }

            public static Color DefaultColor(RoadsideType t)
            {
                switch (t)
                {
                    case RoadsideType.ConcreteWall: case RoadsideType.Curb: case RoadsideType.Sidewalk: return new Color(0.55f, 0.55f, 0.53f);   // コンクリートのプリセットが無いときだけ使う
                    case RoadsideType.GuardPipe: return new Color(0.25f, 0.2f, 0.17f);   // ダークブラウン（景観色）
                    case RoadsideType.SoundWall: return new Color(0.62f, 0.66f, 0.66f);
                    case RoadsideType.WoodRail: return new Color(0.42f, 0.29f, 0.18f);
                    case RoadsideType.BridgeRail: return new Color(0.78f, 0.8f, 0.8f);
                    case RoadsideType.StreetLight: return new Color(0.58f, 0.6f, 0.6f);
                    case RoadsideType.CenterPole: return new Color(1f, 0.45f, 0.08f);    // 橙のラバーポール
                    case RoadsideType.Hedge: return new Color(0.22f, 0.4f, 0.17f);
                    case RoadsideType.MeshFence: return new Color(0.35f, 0.45f, 0.38f);   // 濃い緑の金網
                    case RoadsideType.Chevron: return new Color(0.7f, 0.72f, 0.72f);      // 線形誘導標の柱（鋼管）
                    case RoadsideType.CurveMirror: return new Color(0.91f, 0.44f, 0.10f);  // カーブミラーの橙（#E8701A）
                    default: return Color.white;
                }
            }
        }

        /// <summary>交差点に集まる道路の端 1 本分。</summary>
        [Serializable]
        public class Arm
        {
            public int spline;
            public bool end;                          // true: その区間の終点、false: 始点
            public ArmKind kind = ArmKind.SideRoad;   // 道なり（切らずに通す）か脇道か
            public bool mouthDashes = true;           // 脇道の開口部に本線の外側線の破線を引く
            public bool crosswalk = true;
            public bool diamond = true;               // 横断歩道の予告（◇）
            public bool warningText = true;           // 横断歩道の手前の「横断者注意」（一時停止が無いとき）
            public bool stop = true;                  // 一時停止（脇道の既定 ON、道なりの既定 OFF）
            public bool stopLine = true;              //   停止線
            public bool stopText = true;              //   停止線の手前の「止まれ」路面文字
            public bool stopSign = true;              //   止まれ標識
            public bool oneWay = false;               // 一方通行
            public bool oneWayOut = true;             //   true: 交差点から出る向きだけ通れる（一方通行の標識）、false: 入る向きだけ（進入禁止の標識）
            public bool oneWaySign = true;            //   標識を立てる
            public bool crosswalkSign = false;        // 横断歩道の標識（407 の A）を横断歩道の両脇に
            public bool slowSign = false;             // 徐行の標識（329 の A）を入ってくる車の左の路肩に
            public bool speedSign = true;             // 交差点を出た所の最高速度の標識
            public bool speedText = true;             // 交差点を出た所の路面の速度数字
            public SidewalkMode sidewalk = SidewalkMode.Auto; // 脇道の口: 歩道を巻き込む（切る）か、続ける（縁石を下げて車が横切る）か
            // 信号（交差点の信号が「固定周期」のとき）。周期の中で、この枝から入る車の青の始まりと長さ（秒）。
            // 歩行者用はこの枝を渡る横断歩道の青（点滅を含む）。自動なら生成のたびに決め直す
            public float greenStart, greenLength = 40f;
            public float pedStart, pedLength = 30f;
            // 交差点の手前だけの車線（18）。この枝から交差点へ入る側に足す。道幅は左右均等に広がり、中央線は対向側へずれる
            public bool rightTurnLane = false;        // 右折車線（中央線の側）
            public bool leftTurnLane = false;         // 左折車線（外側）
            [Min(5f)] public float turnLaneLength = 30f;   // 広がった幅のままの長さ（停止線の側から）
            [Min(5f)] public float turnTaperLength = 20f;  // 広がり始めのすりつけの長さ
            [Min(2f)] public float turnLaneWidth = 3f;     // 足す車線 1 本の幅
            [Tooltip("端点の、交差点の中心からの横のずれ (m)。枝の向き（交差点から離れる向き）の右が正。0 なら中心に集まる。食い違い交差点などに。分離帯のある道路の上下線は自動")]
            public float offset = 0f;

            public static Arm Create(int spline, bool end, ArmKind kind = ArmKind.SideRoad)
                => new Arm { spline = spline, end = end, kind = kind, stop = kind == ArmKind.SideRoad };

            /// <summary>種別を変える。一時停止はその種別の既定に戻す。</summary>
            public void SetKind(ArmKind k) { kind = k; stop = k == ArmKind.SideRoad; }

            public bool HasStopLine => stop && stopLine;
        }

        [Serializable]
        public class Node
        {
            public string name = "";
            public Vector3 position;                  // ネットワークのローカル座標
            public List<Arm> arms = new List<Arm>();
            [Tooltip("負なら既定値")]
            public float cornerRadius = -1f;
            [Tooltip("空なら本線は道路の、脇道パッチは脇道の道路のマテリアル")]
            public Material material;
            [Tooltip("枝が 2 本の継ぎ目に横断歩道を置く（道路の途中の横断歩道）")]
            public bool crosswalk;
            public bool stopLines = true;             // 継ぎ目の横断歩道の両側の停止線
            public bool diamond = true;               // 継ぎ目の横断歩道の ◇
            public bool warningText = true;           // 継ぎ目の横断歩道の「横断者注意」
            [Tooltip("道なり 2 本の中央線を交差点内も続ける（脇道の無い側など）")]
            public bool centerLineThrough = false;
            public bool turnGuides = false;           // 交差点の中の右折の誘導線（白の破線）。実際は大きな交差点にしか無いので既定は無し
            public NodeSignal signal = new NodeSignal();
        }

        public enum SignalMode { None, Fixed, Flash }

        /// <summary>
        /// 交差点の信号。灯火はシェーダーが時刻から点灯を決める（Udon 不要）。周期の中の位置 = (時刻 + offset) mod cycle。
        /// Fixed: 枝ごとの青の開始・長さ（autoPlan なら道なり → 脇道の 2 現示を自動）。青の後に黄、その後は赤。
        /// Flash: 一灯点滅（道なりは黄、脇道は赤の点滅。歩行者用は消灯）。
        /// </summary>
        [Serializable]
        public class NodeSignal
        {
            public SignalMode mode = SignalMode.None;
            [Tooltip("周期（秒）")] [Min(10f)] public float cycle = 90f;
            [Tooltip("周期のずらし（秒）。隣の交差点と青をつなぐ（系統制御）とき")] public float offset = 0f;
            [Tooltip("黄（秒）")] [Min(0f)] public float yellow = 3f;
            [Tooltip("全赤（秒）。黄のあと、次の青までの全方向赤")] [Min(0f)] public float allRed = 2f;
            [Tooltip("歩行者の青点滅（秒）")] [Min(0f)] public float pedFlash = 6f;
            [Tooltip("歩行者の赤を、車の青の終わりよりこれだけ早める（秒）")] [Min(0f)] public float pedLead = 2f;
            [Tooltip("道なり（主道路）の青の割合")] [Range(0.2f, 0.8f)] public float mainShare = 0.55f;
            [Tooltip("枝ごとの青を自動で決める（道なり → 脇道の 2 現示）。外すと枝ごとに手で入れる")] public bool autoPlan = true;
        }

        /// <summary>交差点まわりの区画線の寸法（ネットワーク共通）。何を描くかは交差点の枝ごとに切り替える。</summary>
        [Serializable]
        public class IntersectionSettings
        {
            [Min(0.1f)] public float stopLineWidth = 0.45f;
            [Min(0f)] public float stopLineGap = 2f;
            [Min(1f)] public float stopTextLength = 5f;
            [Min(0.3f)] public float stopTextWidth = 1.2f;
            [Min(0f)] public float stopTextGap = 1.5f;
            [Min(1f)] public float warningTextLength = 8f;
            [Min(0.3f)] public float warningTextWidth = 1.2f;
            [Tooltip("横断歩道の縁から文字の先端までの距離 (m)")]
            [Min(0f)] public float warningTextGap = 8f;
            [Min(0.5f)] public float crosswalkLength = 4f;
            [Min(0.1f)] public float crosswalkStripeWidth = 0.45f;
            [Min(0.1f)] public float crosswalkStripeGap = 0.45f;
            [Min(0f)] public float crosswalkInset = 0.5f;
            [Min(1f)] public float diamondDistance1 = 30f;
            [Min(0f)] public float diamondDistance2 = 50f;
            [Min(0.5f)] public float diamondLength = 5.0f;
            [Min(0.3f)] public float diamondWidth = 1.5f;
            [Tooltip("◇ の枠線の太さ。東京都は 30cm、県によって 15〜20cm")]
            [Min(0.05f)] public float diamondLineWidth = 0.3f;
            [Min(0.1f)] public float sideRoadDashLength = 1f;
            [Min(0.1f)] public float sideRoadDashGap = 1f;
            [Tooltip("交差点を出た所から速度標識・路面の数字までの距離 (m)")]
            [Min(0f)] public float speedSignOffset = 3f;
            [Min(1f)] public float speedTextLength = 4f;
            [Min(0.3f)] public float speedTextWidth = 1.2f;
            [Tooltip("長い道路では路面の数字をこの間隔で繰り返す (m)。0 なら繰り返さない")]
            [Min(0f)] public float speedTextInterval = 150f;
            [Tooltip("警戒標識を急カーブ・急勾配の手前この距離に置く (m)")]
            [Min(5f)] public float warningSignDistance = 30f;
        }

        /// <summary>
        /// 区間（スプライン）ごとの設定。index はスプラインと同じ。区間は引いた時点のブラシの値（ネットワークの幅・マテリアル・区画線）を
        /// 書き写して自分で持つので、あとでネットワークの値を変えても引いてある区間は変わらない。
        /// </summary>
        [Serializable]
        public class SegmentSettings
        {
            public string name = "";
            [Min(0f)] public float width = 0f;        // 0 は移行前のデータだけ（ネットワークの幅）
            [Tooltip("終わり（終点側）の幅 (m)。0 以下なら始まりと同じ。始点から終点へ幅が直線で変わる（車線を増やす所のすりつけなど）")]
            public float endWidth = -1f;
            public LaneChangeAt laneChangeAt = LaneChangeAt.End;   // 幅・車線が変わる区間のすり付けの位置（長さは速度から自動）
            public float laneChangeDistance = 0f;                  // Manual のとき、区間の始まりからの距離 (m)
            [Tooltip("道幅を車線の数・車線の幅・路肩から自動で決める。OFF なら幅を手で決める")]
            public bool autoWidth = true;
            public Material material;
            [HideInInspector] public bool customMarkings = false;   // 移行前のデータ: false ならネットワークの区画線を使っていた
            public MarkingSettings markings = new MarkingSettings();
            [Tooltip("一方通行（Forward = 始点→終点の向きだけ）。交差点の一方通行・進入禁止の標識と区画線が自動で合う")]
            public OneWay oneWay = OneWay.None;
            [Tooltip("平行な道路: 親の道路のスプラインからこの距離だけ横にずらした形になる（-1 で従属なし）")]
            public int parallelOf = -1;
            [Tooltip("親の中心線からの横位置 (m)。正で親の進行方向の右")]
            public float parallelOffset = 0f;
            [Tooltip("最高速度 (km/h)。0 なら幅・車線数・曲がり・土道から自動判定")]
            public int speed = 0;
            [Tooltip("直線ツールの角を丸める最小半径 (m)。-1 で自動（道幅の半分＋歩道などの幅＋1m）。0 で丸めない（角のまま）")]
            public float minRadius = -1f;
            [Tooltip("橋の範囲（道路の長さに対する割合 x..y）。欄干・桁・橋脚を作り、テレインを合わせる範囲から外す")]
            public List<Vector2> bridges = new List<Vector2>();
        }

        /// <summary>道路に沿って並べるプレハブ。+Z が進行方向、+X が道路の外側。左側は進行方向を反転して置く。</summary>
        [Serializable]
        public class Attachment
        {
            public GameObject prefab;
            [Min(0.01f)] public float spacing = 5f;
            public Side side = Side.Both;
            public float lateralOffset = 0f;
            public float heightOffset = 0f;
            [Min(0f)] public float startMargin = 0f;
            [Min(0f)] public float endMargin = 0f;
            public bool continuous = false;
        }

        /// <summary>区画線（日本仕様）。道の途中に関する永続的な設定だけ（交差点まわりは IntersectionSettings と交差点の枝）。長さの単位は m。</summary>
        [Serializable]
        public class MarkingSettings
        {
            [Tooltip("未舗装（土の道など）。ON なら区画線・停止線・「止まれ」・横断歩道・速度数字など塗るものを一切描かない")]
            public bool unpaved = false;
            [Tooltip("車線数 1/2/4/6/8。1 は一方通行の 1 車線か、中央線の無い狭い道")]
            public int lanes = 2;
            [Tooltip("対面通行のとき、終点へ向かう（始点→終点に走る）車線の数。-1 なら自動（半分。奇数なら終点へ向かう側を 1 つ多く）。始点へ向かう車線は lanes からこれを引いた数")]
            public int forwardLanes = -1;
            [Tooltip("車線の幅 (m)。0 なら自動（外側線の内側を車線数で等分）。対面通行で、道幅が車線ぶんより広ければ余った幅は中央の導流帯（ゼブラ）になる。手前で車線が増えると導流帯が細って右折車線が生まれる")]
            [Min(0f)] public float laneWidth = 0f;
            [HideInInspector] public bool extraToShoulder = true;
            [HideInInspector] public bool widenLanes = false;   // 道幅が車線ぶんより広い所は車線を太くする（false = 路肩を広げる。新しい道だけ）   // 道幅が車線ぶんより広いとき、余りを路肩に（false = 以前の道: 中央の導流帯。終点が広ければ車線を足す）
            [Tooltip("終点での車線数（終点へ向かう / 始点へ向かう）。-1 なら自動: 終点が広ければ終点へ向かう側に右折車線を足し、狭ければ減らす。始点と違えば、間で車線の線が直線で移る（増える車線は中央側から生まれ、減る車線は中央側で消える）")]
            public int endForwardLanes = -1, endBackwardLanes = -1;
            [Tooltip("車線ごとの路面の矢印（外側の車線から順に）。forwardArrows は終点へ向かう車線（終点の手前に描く）、backwardArrows は始点へ向かう車線（始点の手前）。空なら自動")]
            public List<LaneArrow> forwardArrows = new List<LaneArrow>(), backwardArrows = new List<LaneArrow>();
            public LineStyle centerLine = LineStyle.Dashed;
            public LineColor centerLineColor = LineColor.White;
            [Min(0.05f)] public float centerLineWidth = 0.15f;
            [Min(0.1f)] public float dashLength = 5f;
            [Min(0.1f)] public float dashGap = 5f;
            public bool edgeLines = true;
            [Min(0.05f)] public float edgeLineWidth = 0.15f;
            [Tooltip("道路の縁から外側線までの距離 = 左側の路肩 (m)")]
            [Min(0f)] public float edgeLineInset = 0.25f;
            [Tooltip("一方通行のとき、進行方向の右側の路肩 (m)。負なら左（外側線の位置）と同じ。高速の上下線なら 0.75")]
            public float rightShoulder = -1f;
            [Tooltip("車線境界線（破線）の長さ / 間隔 (m)。一般道 6/9、高速 8/12")]
            [Min(0.1f)] public float laneDashLength = 6f;
            [Min(0.1f)] public float laneDashGap = 9f;
            [Min(0.001f)] public float heightOffset = 0.01f;
        }

        // 形
        [Min(0.1f)] public float width = 6f;
        [Min(0f)] public float thickness = 0.15f;
        [Min(0.01f)] public float uvRepeatLength = 6f;
        [Min(0f)] public float blendLength = 3f;   // マテリアルの違う区間・交差点の境目をなじませる帯の長さ (m)。0 なら境目はくっきり
        [Tooltip("見た目。プリセットのマテリアル（路面・歩道・沿道の色）がこの版になる。どちらもワールド座標で貼るシェーダーなので UV は使わない")]
        public Style style = Style.Realistic;
        [Tooltip("メッシュに UV を作る。Kaido のシェーダーは UV を使わないので OFF（頂点データが軽くなる）。自分の Standard マテリアルを使うときだけ ON")]
        public bool generateUV = false;
        [Tooltip("UV を作るとき: 上を向いた面は真上から投影する（境目で模様が切れない）。OFF なら道路に沿って貼る")]
        public bool worldUV = true;
        public Material material;

        [Header("Markings")]
        public MarkingSettings markings = new MarkingSettings();

        [Tooltip("これから引く道路に付ける沿道（道路タイプで入る。spline は使わない）")]
        public List<SideLine> brushSides = new List<SideLine>();
        [Tooltip("これから引く道路の一方通行（引いた向きが始点→終点）")]
        public OneWay brushOneWay = OneWay.None;
        [Tooltip("これから引く道路の道幅を、車線の数・車線の幅・路肩から自動で決める")]
        public bool brushAutoWidth = true;

        [Header("Intersections")]
        [Tooltip("脇道の停止線の脇に止まれ標識を置く")]
        public bool stopSigns = true;
        [Min(0f)] public float cornerRadius = 3f;
        [Min(0f)] public float trimMargin = 0.5f;
        [Tooltip("急カーブ・急勾配の手前に警戒標識を立てる")]
        public bool warningSigns = true;
        [Tooltip("急カーブの手前の路面に「速度落とせ」を描く（両方向、車線ごと）")]
        public bool slowDownText = true;
        public IntersectionSettings intersection = new IntersectionSettings();

        [Header("Adaptive Subdivision")]
        [Min(0.1f)] public float minSegmentLength = 1f;
        [Min(0.1f)] public float maxSegmentLength = 20f;
        [Range(0.1f, 45f)] public float angleThreshold = 3f;

        [Header("Vertex Data (optional)")]
        public bool generateTangents = false;
        public bool generateLightmapUV = false;

        [Header("Collider")]
        public bool generateCollider = true;   // 上面だけ、見た目と同じ分割
        [Tooltip("アップロード（ビルド）時とプレイモードで、メッシュをこの大きさ (m) の区画に分ける。カメラに映らない区画は描かれない。エディタ上は 1 枚のまま。0 なら分けない。道路網がこの 1.5 倍より小さければ分けない")]
        [Min(0f)] public float chunkSize = 300f;

        [Header("Terrain")]
        [Min(0f)] public float terrainShoulder = 1f;
        [Min(0f)] public float terrainFalloff = 4f;
        [Min(0f)] public float terrainSlope = 0.67f;   // 法面の勾配（rise/run、0.67 = 1:1.5）。テレインを道に合わせるとき、肩の外をこの勾配までで元の地形へ戻す
        [Min(0f)] public float terrainSlopeWidth = 10f;   // 法面の最大幅 (m)。法面は肩の外この幅まで。その先は法面の端から元の地形へなだらかにつなぐ。0 なら法面なし
        public float terrainHeightOffset = -0.03f;
        public bool removeTrees = true;
        public bool removeDetails = true;
        [Tooltip("Terrain Layers の 1 つを道路の下に塗る（路面の下の地面の見た目）")]
        public bool paintSplat = false;
        [Tooltip("Terrain の Layers の並び順（0 始まり）")]
        [Min(0)] public int splatLayerIndex = 0;
        [Tooltip("「道をテレインに沿わせる」で、路面を道の中心の地面からどれだけ上げるか (m)")]
        [Min(0f)] public float liftClearance = 0.05f;

        [Header("Roadside")]
        public List<SideLine> sideLines = new List<SideLine>();

        /// <summary>路面の塗りで書き換える物。</summary>
        public enum PaintTarget { CenterLine, LaneLine, EdgeLine, CenterPole, Bridge, NoTerrain }   // Bridge は roadPaints に入らず、区間の bridges を書き換える。NoTerrain は「テレインを道に合わせる」をかけない範囲

        /// <summary>
        /// 路面の塗り（道具「路面」）: 区間 spline の [from, to]（割合）で、target の線の種類を kind に書き換える（ポールは置く）。
        /// kind: 中央線 = KaidoMarkings.CenterKinds の番号、車線の境 = 0 白の破線 / 1 白の実線 / 2 黄の実線 / 3 なし、外側線 = 0 実線 / 1 破線 / 2 なし。
        /// left は車線の境・外側線でどちら側か（始点→終点に向かって左）。中央線・ポールでは使わない。size はポールの間隔 (m)。
        /// </summary>
        [Serializable]
        public class RoadPaint
        {
            public PaintTarget target;
            public int spline;
            public bool left;
            [Range(0f, 1f)] public float from, to = 1f;
            public int kind;
            public float size = 3f;
        }

        [HideInInspector] public List<RoadPaint> roadPaints = new List<RoadPaint>();

        [Header("Attachments")]
        [HideInInspector] public List<Attachment> attachments = new List<Attachment>();   // 移行前のデータ（今は沿道の種類「プレハブ」）

        [Header("Misc")]
        public bool batchingStatic = false;
        public bool autoRegenerate = true;
        [Min(0.5f)] public float brushSpacing = 8f;
        [Tooltip("ブラシで置く点の最大勾配（0.12 = 12%）。0 なら制限なし。地形の起伏に追従しすぎて急坂になるのを防ぐ")]
        [Range(0f, 1f)] public float brushMaxGrade = 0.12f;
        [Min(0f)] public float brushMinKnotGap = 4f;   // 描き終わり・立体交差の後に、これより近い点をまとめる（m）

        [Header("Data")]
        [HideInInspector] public int dataVersion = 0;   // 1: 枝の stopLine を導入（種別から埋める）、2: 一時停止 stop を導入（stopLine から埋める）、3: 区間が幅・マテリアル・区画線を自分で持つ、4: 沿道を塗り方式に（重なりをまとめる・付属物をプレハブの沿道へ）、5: 対面通行の奇数車線を偶数に、6: 土の区間を未舗装に、7: 縁石付きの歩道を歩道＋縁石の 2 本に
        public List<Node> nodes = new List<Node>();
        public List<SegmentSettings> segments = new List<SegmentSettings>();

        public SegmentSettings Segment(int i) => i >= 0 && i < segments.Count ? segments[i] : null;
        public float SegmentWidth(int i) { var s = Segment(i); return s != null && s.width > 0f ? s.width : width; }
        /// <summary>区間の終わり（終点側）の幅。終わりの幅を指定していなければ始まりと同じ。</summary>
        public float SegmentEndWidth(int i) { var s = Segment(i); return s != null && s.endWidth > 0f ? s.endWidth : SegmentWidth(i); }
        /// <summary>区間の端の幅（end = 終点側）。</summary>
        public float SegmentWidthAtEnd(int i, bool end) => end ? SegmentEndWidth(i) : SegmentWidth(i);
        /// <summary>区間の途中（frac = 長さに対する割合 0..1）の幅。始まりから終わりへ直線で変わる。</summary>
        public float SegmentWidthAt(int i, float frac) => Mathf.Lerp(SegmentWidth(i), SegmentEndWidth(i), Mathf.Clamp01(frac));
        /// <summary>区間でいちばん広い所の幅。</summary>
        public float SegmentMaxWidth(int i) => Mathf.Max(SegmentWidth(i), SegmentEndWidth(i));
        public Material SegmentMaterial(int i) { var s = Segment(i); return s != null && s.material != null ? s.material : material; }
        public MarkingSettings SegmentMarkings(int i) { var s = Segment(i); return s != null && s.markings != null ? s.markings : markings; }
        /// <summary>区間の最小カーブ半径 (m)。自動なら、内側の縁（歩道・壁など）が折り返さない大きさ。</summary>
        public float SegmentMinRadius(int i)
        {
            var s = Segment(i);
            if (s != null && s.minRadius >= 0f) return s.minRadius;
            return AutoMinRadius(i);
        }

        public float AutoMinRadius(int i)
        {
            float side = 0f;
            foreach (var l in sideLines)
            {
                if (l == null || l.spline != i) continue;
                float w;
                switch (l.type)
                {
                    case RoadsideType.Driveway: continue;
                    case RoadsideType.Sidewalk: w = (l.size > 0f ? l.size : 2.5f) + 0.2f; break;
                    case RoadsideType.ConcreteWall: case RoadsideType.SoundWall: w = 0.5f; break;
                    default: w = 0.3f; break;
                }
                side = Mathf.Max(side, Mathf.Max(0f, l.offset) + w);
            }
            return SegmentWidth(i) * 0.5f + side + 1f;
        }

        public OneWay SegmentOneWay(int i) { var s = Segment(i); return s != null ? s.oneWay : OneWay.None; }
        public string netId;
        public SplineContainer splineContainer;
        public Mesh generatedMesh;
        public Mesh generatedColliderMesh;
        public Mesh generatedMarkingsMesh;

        [HideInInspector] public int lastVertexCount;
        [HideInInspector] public int lastTriangleCount;
        [HideInInspector] public int lastColliderVertexCount;
        [HideInInspector] public int lastColliderTriangleCount;
        [HideInInspector] public int lastMarkingVertexCount;
    }
}
