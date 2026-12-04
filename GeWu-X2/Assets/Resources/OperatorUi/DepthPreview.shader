Shader "OperatorUi/DepthPreview"
{
    Properties
    {
        _MainTex ("Metric depth", 2D) = "black" {}
        _MaximumRange ("Maximum range", Float) = 10
    }
    SubShader
    {
        Tags { "Queue"="Transparent" "RenderType"="Transparent" }
        Cull Off ZWrite Off ZTest [unity_GUIZTestMode]
        Blend SrcAlpha OneMinusSrcAlpha
        Pass
        {
            CGPROGRAM
            #pragma vertex vert
            #pragma fragment frag
            #pragma multi_compile_local _ UNITY_UI_CLIP_RECT
            #include "UnityCG.cginc"
            #include "UnityUI.cginc"
            struct appdata { float4 vertex : POSITION; float2 uv : TEXCOORD0; };
            struct v2f
            {
                float4 vertex : SV_POSITION;
                float2 uv : TEXCOORD0;
                float4 localPosition : TEXCOORD1;
            };
            sampler2D _MainTex;
            float _MaximumRange;
            float4 _ClipRect;
            v2f vert(appdata input)
            {
                v2f output;
                output.vertex = UnityObjectToClipPos(input.vertex);
                output.uv = input.uv;
                output.localPosition = input.vertex;
                return output;
            }
            fixed4 frag(v2f input) : SV_Target
            {
                float depth = tex2D(_MainTex, input.uv).r;
                float normalized = saturate(depth / max(_MaximumRange, 0.01));
                float3 color = lerp(float3(0.12, 0.8, 0.9), float3(0.08, 0.12, 0.35), normalized);
                float alpha = 1;
                #ifdef UNITY_UI_CLIP_RECT
                alpha *= UnityGet2DClipping(input.localPosition.xy, _ClipRect);
                #endif
                return fixed4(depth > 0 ? color : float3(0, 0, 0), alpha);
            }
            ENDCG
        }
    }
}
