Shader "ElderCare/AimdkMetricDepth"
{
    Properties
    {
        _X2SelfDepthMask ("Robot self depth mask", Float) = 0
    }
    SubShader
    {
        Tags { "RenderType" = "Opaque" }
        Pass
        {
            ZWrite On
            ZTest LEqual
            Cull Back

            CGPROGRAM
            #pragma vertex vert
            #pragma fragment frag
            #include "UnityCG.cginc"
            float _X2SelfDepthMask;

            struct appdata
            {
                float4 vertex : POSITION;
            };

            struct v2f
            {
                float4 position : SV_POSITION;
                float viewDepth : TEXCOORD0;
            };

            v2f vert(appdata input)
            {
                v2f output;
                output.position = UnityObjectToClipPos(input.vertex);
                output.viewDepth = -UnityObjectToViewPos(input.vertex).z;
                return output;
            }

            float frag(v2f input) : SV_Target
            {
                // Invalid self pixels still write Z: never reveal an object
                // occluded by the robot. RGB rendering remains unchanged.
                return _X2SelfDepthMask > 0.5 ? 0.0 : max(0.0, input.viewDepth);
            }
            ENDCG
        }
    }
    Fallback Off
}
