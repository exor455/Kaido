using UnityEditor;

namespace KaidoTool.Editor
{
    /// <summary>
    /// 最初のリリースで UI に出す機能の段: 核（いつも出す）/ 詳細（「詳細を表示」を ON にすると出る）/ 隠す（この版では選べない）。
    /// コードは消さず、表示だけを切り替える。既に塗ってある物の生成・表示・消しゴムは今まで通り。
    /// </summary>
    public static class KaidoFeatures
    {
        const string DetailsKey = "Kaido.ui.details";

        /// <summary>詳細を表示（既定は OFF）。ON にすると詳細の種類と詳細の項目が出る。</summary>
        public static bool ShowDetails
        {
            get => EditorPrefs.GetBool(DetailsKey, false);
            set => EditorPrefs.SetBool(DetailsKey, value);
        }

        /// <summary>隠す種類: この版では塗る・選ぶ候補に出さない（既存の物は残る）。</summary>
        public static bool Hidden(KaidoNetwork.RoadsideType t)
        {
            switch (t)
            {
                case KaidoNetwork.RoadsideType.GuardPipe:
                case KaidoNetwork.RoadsideType.GuardCable:
                case KaidoNetwork.RoadsideType.ConcreteWall:
                case KaidoNetwork.RoadsideType.Delineator:
                case KaidoNetwork.RoadsideType.SoundWall:
                case KaidoNetwork.RoadsideType.BoxBeam:
                case KaidoNetwork.RoadsideType.WoodRail:
                case KaidoNetwork.RoadsideType.BridgeRail:
                case KaidoNetwork.RoadsideType.CenterPole:
                case KaidoNetwork.RoadsideType.CircuitKerb:
                case KaidoNetwork.RoadsideType.Chevron:
                    return true;
                default:
                    return false;
            }
        }

        /// <summary>詳細の種類: 「詳細を表示」を ON にしたときだけ選べる。</summary>
        public static bool Detail(KaidoNetwork.RoadsideType t)
        {
            switch (t)
            {
                case KaidoNetwork.RoadsideType.PedestrianFence:
                case KaidoNetwork.RoadsideType.StreetTree:
                case KaidoNetwork.RoadsideType.Hedge:
                case KaidoNetwork.RoadsideType.MeshFence:
                case KaidoNetwork.RoadsideType.Prefab:
                    return true;
                default:
                    return false;
            }
        }

        /// <summary>UI の種類の選択肢に出すか。</summary>
        public static bool Visible(KaidoNetwork.RoadsideType t) => !Hidden(t) && (ShowDetails || !Detail(t));

        /// <summary>右折・左折車線の UI（枝）。この版では出さない（データと生成は残す）。</summary>
        public const bool TurnLanes = false;
        /// <summary>車線数 3・5・6・8、向きごとの本数、終点の車線数（最初の版では出さない。既存のデータはそのまま描く）。</summary>
        public const bool LaneVariety = false;
    }
}
