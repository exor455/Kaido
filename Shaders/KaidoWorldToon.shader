// Kaido: ワールド座標で貼るトゥーン調シェーダー（Built-in RP / VRChat ワールド用）。
// メッシュの UV は使わない（三平面投影）。陰影は 2 段（境目の柔らかさを指定）で、影の色を指定できる。
// ライトマップがあるときは、ライトマップの明るさも段階に丸めてトゥーン風にする。影は受ける。
// _BLEND（境目の帯のマテリアルだけ）: 2 枚目のアルベドを持ち、頂点色 R（0 = 1 枚目 → 1 = 2 枚目）で混ぜる。混ぜ目はノイズで崩す
Shader "Kaido/World (Toon)"
{
    Properties
    {
        _MainTex ("Albedo", 2D) = "white" {}
        _Color ("Color", Color) = (1,1,1,1)
        _Tile ("Tile Size (m)", Float) = 4
        _Sharpness ("Projection Blend Sharpness", Range(1, 16)) = 6
        [Header(Toon)]
        _ShadeColor ("Shade Color", Color) = (0.62, 0.66, 0.8, 1)
        _Threshold ("Shade Threshold", Range(0, 1)) = 0.45
        _Softness ("Shade Softness", Range(0.001, 0.5)) = 0.04
        _Steps ("Lightmap Steps (0 = smooth)", Range(0, 6)) = 3
        _Posterize ("Albedo Posterize Levels (0 = off)", Range(0, 16)) = 0
        _Flatten ("Flatten Texture Detail", Range(0, 1)) = 0.65
        _Saturation ("Saturation", Range(0, 2)) = 1.25
        // 境目の帯（KaidoPresets.BlendMaterial が作る）だけが使う 2 枚目
        [HideInInspector] [Toggle(_BLEND)] _Blend ("Blend (vertex color R)", Float) = 0
        [HideInInspector] _MainTex2 ("Albedo 2", 2D) = "white" {}
        [HideInInspector] _Color2 ("Color 2", Color) = (1,1,1,1)
        [HideInInspector] _Tile2 ("Tile Size 2 (m)", Float) = 4
        [HideInInspector] _BlendNoise ("Blend Noise", Range(0, 1)) = 0.5
        [HideInInspector] _BlendSoft ("Blend Softness", Range(0.02, 1)) = 0.8
    }
    SubShader
    {
        Tags { "RenderType" = "Opaque" }
        LOD 150

        Pass
        {
            Tags { "LightMode" = "ForwardBase" }
            CGPROGRAM
            #pragma vertex vert
            #pragma fragment frag
            #pragma multi_compile_fwdbase
            #pragma multi_compile_fog
            #pragma target 3.0
            #pragma shader_feature_local _BLEND
            #include "UnityCG.cginc"
            #include "Lighting.cginc"
            #include "AutoLight.cginc"

            sampler2D _MainTex;
            fixed4 _Color, _ShadeColor;
            float _Tile, _Sharpness, _Threshold, _Softness, _Steps, _Posterize, _Flatten, _Saturation;
        #ifdef _BLEND
            sampler2D _MainTex2;
            fixed4 _Color2;
            float _Tile2, _BlendNoise, _BlendSoft;
        #endif

            struct appdata
            {
                float4 vertex : POSITION;
                float3 normal : NORMAL;
                float2 uv1 : TEXCOORD1;
                fixed4 color : COLOR;
            };

            struct v2f
            {
                float4 pos : SV_POSITION;
                float3 worldPos : TEXCOORD0;
                float3 worldNormal : TEXCOORD1;
                float2 lmuv : TEXCOORD2;
                SHADOW_COORDS(3)
                UNITY_FOG_COORDS(4)
                float blend : TEXCOORD5;
            };

            v2f vert(appdata v)
            {
                v2f o;
                o.pos = UnityObjectToClipPos(v.vertex);
                o.worldPos = mul(unity_ObjectToWorld, v.vertex).xyz;
                o.worldNormal = UnityObjectToWorldNormal(v.normal);
                o.lmuv = v.uv1 * unity_LightmapST.xy + unity_LightmapST.zw;
                o.blend = v.color.r;
                TRANSFER_SHADOW(o);
                UNITY_TRANSFER_FOG(o, o.pos);
                return o;
            }

            fixed3 Tri(sampler2D tex, float tile, float3 p, float3 w)
            {
                fixed3 x = tex2D(tex, p.zy / tile).rgb;
                fixed3 y = tex2D(tex, p.xz / tile).rgb;
                fixed3 z = tex2D(tex, p.xy / tile).rgb;
                return x * w.x + y * w.y + z * w.z;
            }

            // 模様のコントラストを抑えて平坦に（トゥーンらしく）し、彩度と段階をかけて色を掛ける
            fixed3 Look(fixed3 tex, fixed3 color)
            {
                float avg = dot(tex, float3(0.333, 0.333, 0.333));
                tex = lerp(tex, tex * 0.5 + avg * 0.5, _Flatten);
                float gray = dot(tex, float3(0.299, 0.587, 0.114));
                tex = saturate(lerp(gray.xxx, tex, _Saturation));
                if (_Posterize >= 1) tex = floor(tex * _Posterize + 0.5) / _Posterize;
                return tex * color;
            }

        #ifdef _BLEND
            float Hash1(float2 p) { return frac(sin(dot(p, float2(127.1, 311.7))) * 43758.5453); }
            float ValueNoise(float2 p)
            {
                float2 i = floor(p), f = frac(p);
                f = f * f * (3 - 2 * f);
                return lerp(lerp(Hash1(i), Hash1(i + float2(1, 0)), f.x), lerp(Hash1(i + float2(0, 1)), Hash1(i + float2(1, 1)), f.x), f.y);
            }
        #endif

            fixed4 frag(v2f i) : SV_Target
            {
                float3 n = normalize(i.worldNormal);
                float3 w = pow(abs(n), _Sharpness);
                w /= (w.x + w.y + w.z + 1e-5);
                fixed3 albedo = Look(Tri(_MainTex, _Tile, i.worldPos, w), _Color.rgb);
            #ifdef _BLEND
                // 頂点色 R（0 → 1）にノイズを足して混ぜ目を崩す。両端（0 と 1）は崩さず、隣とぴったり合う
                float t = i.blend, k = t * (1 - t) * 4;
                float tt = t + (ValueNoise(i.worldPos.xz / 1.5) - 0.5) * _BlendNoise * k;
                float bw = lerp(t, saturate((tt - 0.5) / _BlendSoft + 0.5), k);
                albedo = lerp(albedo, Look(Tri(_MainTex2, _Tile2, i.worldPos, w), _Color2.rgb), bw);
            #endif

                fixed3 light;
            #ifdef LIGHTMAP_ON
                fixed3 lm = DecodeLightmap(UNITY_SAMPLE_TEX2D(unity_Lightmap, i.lmuv));
                if (_Steps >= 1)
                {
                    float l = max(1e-4, dot(lm, float3(0.299, 0.587, 0.114)));
                    float q = floor(l * _Steps + 0.5) / _Steps;
                    lm *= q / l;
                }
                light = lm;
            #else
                UNITY_LIGHT_ATTENUATION(atten, i, i.worldPos);
                float ndl = dot(n, normalize(_WorldSpaceLightPos0.xyz));
                float lit = smoothstep(_Threshold - _Softness, _Threshold + _Softness, ndl * 0.5 + 0.5) * atten;
                fixed3 ambient = ShadeSH9(float4(n, 1));
                light = lerp(_ShadeColor.rgb * (_LightColor0.rgb * 0.35 + ambient), _LightColor0.rgb + ambient * 0.5, lit);
            #endif
                fixed4 col = fixed4(albedo * light, 1);
                UNITY_APPLY_FOG(i.fogCoord, col);
                return col;
            }
            ENDCG
        }
    }
    // 影を落とす（ShadowCaster）と、ライトマップの焼き込み（Meta）は Legacy の VertexLit から使う
    FallBack "Legacy Shaders/VertexLit"
}
