// Kaido: 信号の灯火。点灯はシェーダーが時刻から決める（Udon 不要、テクスチャ不要）。
// 頂点データ: TEXCOORD0 = レンズ内の UV (0..1)
//            TEXCOORD2 = (青の開始, 青の長さ, 黄, 歩行者の青点滅) 秒
//            TEXCOORD3 = (周期, ずらし, 種別, モード)
//   種別: 0 青 / 1 黄 / 2 赤（車用の丸いレンズ） 3 歩行者の青 / 4 歩行者の赤（四角いレンズに人の形）
//   モード: 1 固定周期 / 2 黄の点滅 / 3 赤の点滅 / 0 消灯
// 時刻は _Time.y + _LR_SignalTimeOffset。プレイヤー間でそろえたいときは、任意の Udon がサーバー時刻との差をこのグローバル変数に入れる。
// 見た目: LED の粒（手続き描画）、点灯は HDR の発光（ポストのブルームがあればにじむ）、消灯は暗いレンズ
Shader "Kaido/Signal Lamp"
{
    Properties
    {
        _Intensity ("On Intensity", Float) = 6
        _OffLevel ("Off Level", Range(0, 0.3)) = 0.06
        _DotCount ("LED Dots Across", Float) = 16
    }
    SubShader
    {
        Tags { "RenderType" = "Opaque" "Queue" = "AlphaTest" }
        Pass
        {
            CGPROGRAM
            #pragma vertex vert
            #pragma fragment frag
            #pragma multi_compile_fog
            #include "UnityCG.cginc"

            float _Intensity, _OffLevel, _DotCount;
            float _LR_SignalTimeOffset;

            struct appdata { float4 vertex : POSITION; float2 uv : TEXCOORD0; float4 timing : TEXCOORD2; float4 info : TEXCOORD3; };
            struct v2f { float4 pos : SV_POSITION; float2 uv : TEXCOORD0; nointerpolation float2 state : TEXCOORD1; UNITY_FOG_COORDS(2) };

            // 点灯（0/1）を時刻から
            float Lit(float4 timing, float4 info)
            {
                float t = _Time.y + _LR_SignalTimeOffset + info.y;
                float kind = info.z, mode = info.w;
                if (mode < 0.5) return 0;
                if (mode > 2.5) return (kind > 1.5 && kind < 2.5) ? step(frac(t), 0.5) : 0;   // 赤の点滅
                if (mode > 1.5) return (kind > 0.5 && kind < 1.5) ? step(frac(t), 0.5) : 0;   // 黄の点滅
                float cyc = max(info.x, 1);
                float lt = fmod(fmod(t - timing.x, cyc) + cyc, cyc);
                float len = timing.y, yel = timing.z, flash = timing.w;
                if (kind < 0.5) return lt < len ? 1 : 0;
                if (kind < 1.5) return (lt >= len && lt < len + yel) ? 1 : 0;
                if (kind < 2.5) return lt >= len + yel ? 1 : 0;
                if (kind < 3.5) return lt < len - flash ? 1 : (lt < len ? step(frac(lt), 0.5) : 0);   // 歩行者の青と点滅
                return lt >= len ? 1 : 0;
            }

            v2f vert(appdata v)
            {
                v2f o;
                o.pos = UnityObjectToClipPos(v.vertex);
                o.uv = v.uv;
                o.state = float2(Lit(v.timing, v.info), v.info.z);
                UNITY_TRANSFER_FOG(o, o.pos);
                return o;
            }

            float Seg(float2 p, float2 a, float2 b, float r)
            {
                float2 pa = p - a, ba = b - a;
                float h = saturate(dot(pa, ba) / dot(ba, ba));
                return length(pa - ba * h) - r;
            }
            float Box(float2 p, float2 c, float2 h, float r) { float2 d = abs(p - c) - h + r; return length(max(d, 0)) + min(max(d.x, d.y), 0) - r; }

            // 歩行者用の人の形（距離。負が内側）。止まっている人（赤）と歩いている人（青）
            float Figure(float2 p, float walking)
            {
                if (walking > 0.5)
                {
                    float d = length(p - float2(0.55, 0.80)) - 0.075;                 // 頭
                    d = min(d, Seg(p, float2(0.54, 0.66), float2(0.49, 0.44), 0.065)); // 胴
                    d = min(d, Seg(p, float2(0.49, 0.44), float2(0.33, 0.14), 0.05));  // 後ろ足
                    d = min(d, Seg(p, float2(0.49, 0.44), float2(0.66, 0.15), 0.05));  // 前足
                    d = min(d, Seg(p, float2(0.53, 0.63), float2(0.36, 0.47), 0.04));  // 腕
                    d = min(d, Seg(p, float2(0.53, 0.63), float2(0.70, 0.50), 0.04));
                    return d;
                }
                float s = length(p - float2(0.5, 0.80)) - 0.075;
                s = min(s, Box(p, float2(0.5, 0.53), float2(0.085, 0.15), 0.04));      // 胴
                s = min(s, Seg(p, float2(0.46, 0.40), float2(0.46, 0.13), 0.04));     // 足
                s = min(s, Seg(p, float2(0.54, 0.40), float2(0.54, 0.13), 0.04));
                s = min(s, Seg(p, float2(0.39, 0.64), float2(0.37, 0.40), 0.035));    // 腕
                s = min(s, Seg(p, float2(0.61, 0.64), float2(0.63, 0.40), 0.035));
                return s;
            }

            fixed4 frag(v2f i) : SV_Target
            {
                float kind = i.state.y, on = i.state.x;
                float2 p = i.uv;
                float3 col = kind < 0.5 ? float3(0.1, 1.0, 0.75) : kind < 1.5 ? float3(1.0, 0.6, 0.05) : kind < 2.5 ? float3(1.0, 0.08, 0.05)
                           : kind < 3.5 ? float3(0.15, 1.0, 0.75) : float3(1.0, 0.1, 0.06);
                float aa = fwidth(p.x) * 1.5;
                float shape;
                if (kind < 2.5)
                {
                    float r = length(p - 0.5);
                    clip(0.5 - r);                               // 丸いレンズ
                    shape = 1;
                }
                else
                {
                    shape = 1 - smoothstep(-aa, aa, Figure(p, kind < 3.5 ? 1 : 0));   // 人の形だけ光る
                }
                // LED の粒
                float2 cell = frac(p * _DotCount) - 0.5;
                float dots = 1 - smoothstep(0.28, 0.42, length(cell));
                float lit = on * shape;
                float3 emit = col * _Intensity * lit * (0.45 + 0.55 * dots);
                float3 off = col * _OffLevel * (0.3 + 0.7 * shape) * (0.6 + 0.4 * dots) + 0.015;
                fixed4 c = fixed4(lerp(off, emit, lit), 1);
                UNITY_APPLY_FOG(i.fogCoord, c);
                return c;
            }
            ENDCG
        }
    }
    FallBack Off
}
