// Kaido: ワールド座標で貼るリアル調シェーダー（Built-in RP / VRChat ワールド用、物理ベース）。
// メッシュの UV もタンジェントも使わない。上面は XZ、側面は XY / ZY に投影し、法線の向きで混ぜる（三平面投影）。
// - アルベド・ノーマル・マスク（R 金属度 / G AO / B 高さ / A 滑らかさ）を読む
// - 上面はストキャスティック・タイリング（六角形のマスごとにランダムにずらした 3 枚を混ぜる）で繰り返しを消す
// - ノーマルは各投影面で Whiteout 合成してワールド法線にし、頂点で作った接空間へ戻して Standard ライティングに渡す
// - 高さで凹みを少し暗くし（目地の汚れ）、大きな明暗のむらを足す。遠くではノーマルを弱めてちらつきを抑える
// - _BLEND（境目の帯のマテリアルだけ）: 2 組目のテクスチャを持ち、頂点色 R（0 = 1 組目 → 1 = 2 組目）で混ぜる。
//   混ぜ目は両方のマスクの高さとノイズで食い込ませる（テレインの層と同じ考え方）。プリセットでは無効で、2 組目は読まない
Shader "Kaido/World (Realistic)"
{
    Properties
    {
        _MainTex ("Albedo", 2D) = "white" {}
        _Color ("Color", Color) = (1,1,1,1)
        [Normal] _BumpMap ("Normal Map (OpenGL)", 2D) = "bump" {}
        _BumpScale ("Normal Strength", Range(0, 2)) = 1
        [NoScaleOffset] _MaskMap ("Mask (R Metallic, G AO, B Height, A Smoothness)", 2D) = "white" {}
        _Tile ("Tile Size (m)", Float) = 2
        _Sharpness ("Projection Blend Sharpness", Range(1, 16)) = 6
        [Header(Surface)]
        _Glossiness ("Smoothness Scale", Range(0, 2)) = 1
        _Metallic ("Metallic Scale", Range(0, 1)) = 0
        _OcclusionStrength ("Occlusion Strength", Range(0, 1)) = 1
        _HeightDarken ("Darken Low Areas", Range(0, 1)) = 0.25
        [Header(Anti Tiling)]
        [Toggle] _Stochastic ("Stochastic Tiling (top)", Float) = 1
        _StochasticContrast ("Stochastic Blend Contrast", Range(1, 16)) = 6
        _Variation ("Macro Variation", Range(0, 1)) = 0.3
        _VariationSize ("Macro Variation Size (m)", Float) = 18
        _NormalFade ("Normal Fade Distance (m)", Float) = 60
        // 境目の帯（KaidoPresets.BlendMaterial が作る）だけが使う 2 組目
        [HideInInspector] [Toggle(_BLEND)] _Blend ("Blend (vertex color R)", Float) = 0
        [HideInInspector] _MainTex2 ("Albedo 2", 2D) = "white" {}
        [HideInInspector] _Color2 ("Color 2", Color) = (1,1,1,1)
        [HideInInspector] [Normal] _BumpMap2 ("Normal Map 2", 2D) = "bump" {}
        [HideInInspector] _BumpScale2 ("Normal Strength 2", Range(0, 2)) = 1
        [HideInInspector] [NoScaleOffset] _MaskMap2 ("Mask 2", 2D) = "white" {}
        [HideInInspector] _Tile2 ("Tile Size 2 (m)", Float) = 2
        [HideInInspector] _Glossiness2 ("Smoothness Scale 2", Range(0, 2)) = 1
        [HideInInspector] _Metallic2 ("Metallic Scale 2", Range(0, 1)) = 0
        [HideInInspector] _OcclusionStrength2 ("Occlusion Strength 2", Range(0, 1)) = 1
        [HideInInspector] _HeightDarken2 ("Darken Low Areas 2", Range(0, 1)) = 0.25
        [HideInInspector] _BlendHeight ("Blend by Height", Range(0, 2)) = 1
        [HideInInspector] _BlendNoise ("Blend Noise", Range(0, 1)) = 0.5
        [HideInInspector] _BlendSoft ("Blend Softness", Range(0.02, 1)) = 0.8
    }
    SubShader
    {
        Tags { "RenderType" = "Opaque" }
        LOD 300

        CGPROGRAM
        #pragma surface surf Standard fullforwardshadows vertex:vert
        #pragma target 3.5
        #pragma shader_feature_local _BLEND

        sampler2D _MainTex, _BumpMap, _MaskMap;
        fixed4 _Color;
        float _Tile, _Sharpness, _Variation, _VariationSize, _Stochastic, _StochasticContrast, _NormalFade;
        half _BumpScale, _Glossiness, _Metallic, _OcclusionStrength, _HeightDarken;
    #ifdef _BLEND
        sampler2D _MainTex2, _BumpMap2, _MaskMap2;
        fixed4 _Color2;
        float _Tile2, _BlendHeight, _BlendNoise, _BlendSoft;
        half _BumpScale2, _Glossiness2, _Metallic2, _OcclusionStrength2, _HeightDarken2;
    #endif

        struct Input
        {
            float3 worldPos;
            float3 worldNormal;
            float4 color : COLOR;
            INTERNAL_DATA
        };

        // メッシュにタンジェントが無いので、法線から接空間を作る（ノーマルの合成はワールド空間なので向きは任意でよい）
        void vert(inout appdata_full v)
        {
            float3 n = normalize(v.normal);
            float3 t = abs(n.y) < 0.99 ? cross(n, float3(0, 1, 0)) : cross(n, float3(1, 0, 0));
            v.tangent = float4(normalize(t), 1);
        }

        float3 WorldToTangentNormal(Input IN, float3 nws)
        {
            float3 t2w0 = WorldNormalVector(IN, float3(1, 0, 0));
            float3 t2w1 = WorldNormalVector(IN, float3(0, 1, 0));
            float3 t2w2 = WorldNormalVector(IN, float3(0, 0, 1));
            return normalize(mul(float3x3(t2w0, t2w1, t2w2), nws));
        }

        float Hash1(float2 p) { return frac(sin(dot(p, float2(127.1, 311.7))) * 43758.5453); }
        float2 Hash2(float2 p) { return frac(sin(float2(dot(p, float2(127.1, 311.7)), dot(p, float2(269.5, 183.3)))) * 43758.5453); }
        float ValueNoise(float2 p)
        {
            float2 i = floor(p), f = frac(p);
            f = f * f * (3 - 2 * f);
            return lerp(lerp(Hash1(i), Hash1(i + float2(1, 0)), f.x), lerp(Hash1(i + float2(0, 1)), Hash1(i + float2(1, 1)), f.x), f.y);
        }

        // ---- ストキャスティック・タイリング（六角形のマスの 3 頂点ごとにずらした 3 枚を混ぜる）----
        struct Stoch { float2 o1, o2, o3; float3 w; };

        Stoch HexStoch(float2 uv)
        {
            Stoch s;
            float2 sk = float2(uv.x - 0.57735027 * uv.y, 1.15470054 * uv.y) * 3.4641;   // 六角格子へ
            float2 b = floor(sk);
            float3 t = float3(frac(sk), 0); t.z = 1 - t.x - t.y;
            float2 v1, v2, v3;
            if (t.z > 0) { s.w = float3(t.z, t.y, t.x); v1 = b; v2 = b + float2(0, 1); v3 = b + float2(1, 0); }
            else { s.w = float3(-t.z, 1 - t.y, 1 - t.x); v1 = b + 1; v2 = b + float2(1, 0); v3 = b + float2(0, 1); }
            s.o1 = Hash2(v1); s.o2 = Hash2(v2); s.o3 = Hash2(v3);
            s.w = pow(max(s.w, 1e-4), _StochasticContrast);
            s.w /= (s.w.x + s.w.y + s.w.z);
            return s;
        }

        half4 SampleStoch(sampler2D tex, float2 uv, Stoch s, float2 dx, float2 dy)
        {
            return tex2Dgrad(tex, uv + s.o1, dx, dy) * s.w.x + tex2Dgrad(tex, uv + s.o2, dx, dy) * s.w.y + tex2Dgrad(tex, uv + s.o3, dx, dy) * s.w.z;
        }

        // 1 組（アルベド・ノーマル・マスク）を三平面で読む。c = むら・凹みの暗さを掛けたアルベド、nws = ワールド法線、mask = 混ぜたマスク
        void SampleSet(sampler2D tex, sampler2D bump, sampler2D maskTex, float tile, half bumpScale, half heightDarken,
            float3 p, float3 n, float3 w, float m, out fixed3 c, out float3 nws, out half4 mask)
        {
            float2 uvX = p.zy / tile, uvY = p.xz / tile, uvZ = p.xy / tile;

            // 上面（Y 投影）: ストキャスティックかそのまま
            half4 cY, nY, mY;
            if (_Stochastic > 0.5)
            {
                float2 dx = ddx(uvY), dy = ddy(uvY);
                Stoch s = HexStoch(uvY);
                cY = SampleStoch(tex, uvY, s, dx, dy);
                nY = SampleStoch(bump, uvY, s, dx, dy);
                mY = SampleStoch(maskTex, uvY, s, dx, dy);
            }
            else { cY = tex2D(tex, uvY); nY = tex2D(bump, uvY); mY = tex2D(maskTex, uvY); }

            // 側面（X / Z 投影）は普通に
            half4 cX = tex2D(tex, uvX), cZ = tex2D(tex, uvZ);
            half4 mX = tex2D(maskTex, uvX), mZ = tex2D(maskTex, uvZ);

            mask = mX * w.x + mY * w.y + mZ * w.z;
            c = cX.rgb * w.x + cY.rgb * w.y + cZ.rgb * w.z;
            // 大きな明暗のむら（汚れ・日焼け）と、低い所（目地・凹み）を少し暗く
            c *= lerp(1, 0.8 + 0.4 * m, _Variation);
            c *= lerp(1, 0.6 + 0.4 * mask.b, heightDarken);

            // ノーマル（各面で Whiteout 合成 → ワールド法線）
            half3 tx = UnpackScaleNormal(tex2D(bump, uvX), bumpScale);
            half3 ty = UnpackScaleNormal(nY, bumpScale);
            half3 tz = UnpackScaleNormal(tex2D(bump, uvZ), bumpScale);
            tx = half3(tx.xy + n.zy, abs(tx.z) * n.x);
            ty = half3(ty.xy + n.xz, abs(ty.z) * n.y);
            tz = half3(tz.xy + n.xy, abs(tz.z) * n.z);
            nws = normalize(tx.zyx * w.x + ty.xzy * w.y + tz.xyz * w.z);
        }

        void surf(Input IN, inout SurfaceOutputStandard o)
        {
            float3 n = normalize(WorldNormalVector(IN, float3(0, 0, 1)));
            float3 w = pow(abs(n), _Sharpness);
            w /= (w.x + w.y + w.z + 1e-5);
            float3 p = IN.worldPos;
            float m = ValueNoise(p.xz / _VariationSize) * 0.65 + ValueNoise(p.xz / (_VariationSize * 0.31)) * 0.35;
            // 遠くではノーマルを弱める
            float fade = saturate(1 - distance(_WorldSpaceCameraPos, p) / max(1, _NormalFade));
            half far = lerp(0.35, 1, fade);

            fixed3 c; float3 nws; half4 mask;
            SampleSet(_MainTex, _BumpMap, _MaskMap, _Tile, _BumpScale * far, _HeightDarken, p, n, w, m, c, nws, mask);
            c *= _Color.rgb;
            half metallic = _Metallic * mask.r, smooth = _Glossiness * mask.a, occl = lerp(1, mask.g, _OcclusionStrength);
        #ifdef _BLEND
            fixed3 c2; float3 nws2; half4 mask2;
            SampleSet(_MainTex2, _BumpMap2, _MaskMap2, _Tile2, _BumpScale2 * far, _HeightDarken2, p, n, w, m, c2, nws2, mask2);
            c2 *= _Color2.rgb;
            // 頂点色 R（0 → 1）に、高さの差とノイズを足して混ぜ目を崩す。両端（0 と 1）は崩さず、隣とぴったり合う
            float t = IN.color.r, k = t * (1 - t) * 4;
            float tt = t + ((mask2.b - mask.b) * _BlendHeight + (ValueNoise(p.xz / 1.5) - 0.5) * _BlendNoise) * k;
            float bw = saturate((tt - 0.5) / _BlendSoft + 0.5);
            // 両端では tt = t なので、端の値そのもの（0 と 1）へ寄せる
            bw = lerp(t, bw, k);
            c = lerp(c, c2, bw);
            nws = normalize(lerp(nws, nws2, bw));
            metallic = lerp(metallic, _Metallic2 * mask2.r, bw);
            smooth = lerp(smooth, _Glossiness2 * mask2.a, bw);
            occl = lerp(occl, lerp(1, mask2.g, _OcclusionStrength2), bw);
        #endif
            o.Albedo = c;
            o.Normal = WorldToTangentNormal(IN, nws);
            o.Metallic = saturate(metallic);
            o.Smoothness = saturate(smooth);
            o.Occlusion = occl;
            o.Alpha = 1;
        }
        ENDCG
    }
    FallBack "Diffuse"
}
