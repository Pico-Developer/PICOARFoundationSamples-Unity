Shader "FX/MirrorReflectionURP"
{
    Properties
    {
        _MainTex ("Base (RGB)", 2D) = "white" {}
        [HideInInspector] _ReflectionTex ("", 2D) = "white" {}
        [HideInInspector] _ReflectionTexLeft ("", 2D) = "white" {}
        [HideInInspector] _ReflectionTexRight ("", 2D) = "white" {}
    }

    SubShader
    {
        Tags
        {
            "RenderType" = "Opaque"
            "Queue" = "Geometry"
            "RenderPipeline" = "UniversalPipeline"
        }

        Pass
        {
            Name "MirrorReflection"
            Tags { "LightMode" = "UniversalForward" }

            HLSLPROGRAM
            #pragma vertex vert
            #pragma fragment frag

            #include "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Core.hlsl"

            struct Attributes
            {
                float4 positionOS : POSITION;
                float2 uv : TEXCOORD0;
            };

            struct Varyings
            {
                float4 positionCS : SV_POSITION;
                float2 uv : TEXCOORD0;
                float4 refl : TEXCOORD1;
            };

            TEXTURE2D(_MainTex);
            SAMPLER(sampler_MainTex);
            TEXTURE2D(_ReflectionTex);
            SAMPLER(sampler_ReflectionTex);
            TEXTURE2D(_ReflectionTexLeft);
            SAMPLER(sampler_ReflectionTexLeft);
            TEXTURE2D(_ReflectionTexRight);
            SAMPLER(sampler_ReflectionTexRight);
            float4 _MainTex_ST;

            Varyings vert(Attributes input)
            {
                Varyings output;
                output.positionCS = TransformObjectToHClip(input.positionOS.xyz);
                output.uv = TRANSFORM_TEX(input.uv, _MainTex);
                output.refl = ComputeScreenPos(output.positionCS);
                return output;
            }

            half4 frag(Varyings input) : SV_Target
            {
                half4 baseColor = SAMPLE_TEXTURE2D(_MainTex, sampler_MainTex, input.uv);
                float2 reflectionUV = input.refl.xy / input.refl.w;
                half4 reflection;
                if (unity_StereoEyeIndex == 0)
                {
                    reflection = SAMPLE_TEXTURE2D(
                        _ReflectionTexLeft,
                        sampler_ReflectionTexLeft,
                        reflectionUV);
                }
                else
                {
                    reflection = SAMPLE_TEXTURE2D(
                        _ReflectionTexRight,
                        sampler_ReflectionTexRight,
                        reflectionUV);
                }
                return baseColor * reflection;
            }
            ENDHLSL
        }
    }

    Fallback Off
}
