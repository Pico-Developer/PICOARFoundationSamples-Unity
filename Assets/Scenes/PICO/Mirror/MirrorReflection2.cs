using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.Rendering.Universal;
using UnityEngine.XR;
using System.Collections;
using System.Collections.Generic;

// This is in fact just the Water script from Pro Standard Assets,
// just with refraction stuff removed.

[ExecuteInEditMode] // Make mirror live-update even when not in play mode
public class MirrorReflection2 : MonoBehaviour
{
    public bool m_DisablePixelLights = true;
    public int m_TextureSize = 256;
    public float m_ClipPlaneOffset = 0.07f;

    public LayerMask m_ReflectLayers = -1;

    private Hashtable m_ReflectionCameras = new Hashtable(); // Camera -> Camera table

    private RenderTexture m_ReflectionTexture = null;
    private RenderTexture m_ReflectionTextureLeft = null;
    private RenderTexture m_ReflectionTextureRight = null;
    private int m_OldReflectionTextureSize = 0;

    private sealed class StereoCameras
    {
        public Camera left;
        public Camera right;
    }

    private readonly Dictionary<Camera, StereoCameras> m_StereoCameras = new();

    private static bool s_InsideRendering = false;

    // This is called when it's known that the object will be rendered by some
    // camera. We render reflections and do other updates here.
    // Because the script executes in edit mode, reflections for the scene view
    // camera will just work!
    public void OnWillRenderObject()
    {
        if (GraphicsSettings.currentRenderPipeline != null)
            return;

        RenderMirror(Camera.current);
    }

    void LateUpdate()
    {
        if (GraphicsSettings.currentRenderPipeline == null)
            return;

        RenderMirror(Camera.main);
    }

    void RenderMirror(Camera cam)
    {
        var rend = GetComponent<Renderer>();
        if (!enabled || !rend || !rend.sharedMaterial || !rend.enabled)
            return;

        if (!cam)
            return;

        // Safeguard from recursive reflections.        
        if (s_InsideRendering)
            return;
        s_InsideRendering = true;

        Camera reflectionCamera;
        CreateMirrorObjects(cam, out reflectionCamera);

        // find out the reflection plane: position and normal in world space
        Vector3 pos = transform.position;
        Vector3 normal = transform.up;

        if (cam.stereoEnabled
            && XRSettings.stereoRenderingMode == XRSettings.StereoRenderingMode.MultiPass)
        {
            RenderStereoMirror(cam, rend, pos, normal);
            s_InsideRendering = false;
            return;
        }

        // Optionally disable pixel lights for reflection
        int oldPixelLightCount = QualitySettings.pixelLightCount;
        if (m_DisablePixelLights)
            QualitySettings.pixelLightCount = 0;

        UpdateCameraModes(cam, reflectionCamera);

        // Render reflection
        // Reflect camera around reflection plane
        float d = -Vector3.Dot(normal, pos) - m_ClipPlaneOffset;
        Vector4 reflectionPlane = new Vector4(normal.x, normal.y, normal.z, d);

        Matrix4x4 reflection = Matrix4x4.zero;
        CalculateReflectionMatrix(ref reflection, reflectionPlane);
        Vector3 oldpos = cam.transform.position;
        Vector3 newpos = reflection.MultiplyPoint(oldpos);
        reflectionCamera.worldToCameraMatrix = cam.worldToCameraMatrix * reflection;

        // Setup oblique projection matrix so that near plane is our reflection
        // plane. This way we clip everything below/above it for free.
        Vector4 clipPlane = CameraSpacePlane(reflectionCamera, pos, normal, 1.0f);
        //Matrix4x4 projection = cam.projectionMatrix;
        Matrix4x4 projection = cam.CalculateObliqueMatrix(clipPlane);
        reflectionCamera.projectionMatrix = projection;

        reflectionCamera.cullingMask = ~(1 << 4) & m_ReflectLayers.value; // never render water layer
        reflectionCamera.targetTexture = m_ReflectionTexture;
        GL.invertCulling = true;
        // GL.SetRevertBackfacing(true);
        reflectionCamera.transform.position = newpos;
        Vector3 euler = cam.transform.eulerAngles;
        reflectionCamera.transform.eulerAngles = new Vector3(0, euler.y, euler.z);
        reflectionCamera.Render();
        reflectionCamera.transform.position = oldpos;
        GL.invertCulling = false;
        // GL.SetRevertBackfacing(false);
        Material[] materials = rend.sharedMaterials;
        foreach (Material mat in materials)
        {
            if (mat.HasProperty("_ReflectionTex"))
                mat.SetTexture("_ReflectionTex", m_ReflectionTexture);
        }

        // Restore pixel light count
        if (m_DisablePixelLights)
            QualitySettings.pixelLightCount = oldPixelLightCount;

        s_InsideRendering = false;
    }


    // Cleanup all the objects we possibly have created
    void OnDisable()
    {
        if (m_ReflectionTexture)
        {
            DestroyImmediate(m_ReflectionTexture);
            m_ReflectionTexture = null;
        }
        // foreach (DictionaryEntry kvp in m_ReflectionCameras)
        //     DestroyImmediate(((Camera)kvp.Value).gameObject);
        m_ReflectionCameras.Clear();

        if (m_ReflectionTextureLeft)
        {
            DestroyImmediate(m_ReflectionTextureLeft);
            m_ReflectionTextureLeft = null;
        }

        if (m_ReflectionTextureRight)
        {
            DestroyImmediate(m_ReflectionTextureRight);
            m_ReflectionTextureRight = null;
        }

        foreach (var pair in m_StereoCameras.Values)
        {
            if (pair.left)
                DestroyImmediate(pair.left.gameObject);
            if (pair.right)
                DestroyImmediate(pair.right.gameObject);
        }

        m_StereoCameras.Clear();
    }


    private void UpdateCameraModes(Camera src, Camera dest)
    {
        if (dest == null)
            return;
        // set camera to clear the same way as current camera
        dest.clearFlags = src.clearFlags;
        dest.backgroundColor = src.backgroundColor;
        if (src.clearFlags == CameraClearFlags.Skybox)
        {
            Skybox sky = src.GetComponent(typeof(Skybox)) as Skybox;
            Skybox mysky = dest.GetComponent(typeof(Skybox)) as Skybox;
            if (!sky || !sky.material)
            {
                mysky.enabled = false;
            }
            else
            {
                mysky.enabled = true;
                mysky.material = sky.material;
            }
        }
        // update other values to match current camera.
        // even if we are supplying custom camera&projection matrices,
        // some of values are used elsewhere (e.g. skybox uses far plane)
        dest.farClipPlane = src.farClipPlane;
        dest.nearClipPlane = src.nearClipPlane;
        dest.orthographic = src.orthographic;
        dest.fieldOfView = src.fieldOfView;
        dest.aspect = src.aspect;
        dest.orthographicSize = src.orthographicSize;
    }

    // On-demand create any objects we need
    private void RenderStereoMirror(Camera cam, Renderer rend, Vector3 pos, Vector3 normal)
    {
        CreateStereoMirrorObjects(cam, out var leftCamera, out var rightCamera);

        float d = -Vector3.Dot(normal, pos) - m_ClipPlaneOffset;
        var reflectionPlane = new Vector4(normal.x, normal.y, normal.z, d);

        RenderEye(cam, Camera.StereoscopicEye.Left, leftCamera, m_ReflectionTextureLeft, reflectionPlane);
        RenderEye(cam, Camera.StereoscopicEye.Right, rightCamera, m_ReflectionTextureRight, reflectionPlane);

        foreach (var material in rend.sharedMaterials)
        {
            if (material == null)
                continue;

            if (material.HasProperty("_ReflectionTexLeft"))
                material.SetTexture("_ReflectionTexLeft", m_ReflectionTextureLeft);
            if (material.HasProperty("_ReflectionTexRight"))
                material.SetTexture("_ReflectionTexRight", m_ReflectionTextureRight);
            if (material.HasProperty("_ReflectionTex"))
                material.SetTexture("_ReflectionTex", m_ReflectionTextureLeft);
        }
    }

    private void CreateStereoMirrorObjects(Camera currentCamera, out Camera leftCamera, out Camera rightCamera)
    {
        if (!m_ReflectionTextureLeft
            || !m_ReflectionTextureRight
            || m_OldReflectionTextureSize != m_TextureSize)
        {
            if (m_ReflectionTextureLeft)
                DestroyImmediate(m_ReflectionTextureLeft);
            if (m_ReflectionTextureRight)
                DestroyImmediate(m_ReflectionTextureRight);

            m_ReflectionTextureLeft = new RenderTexture(m_TextureSize, m_TextureSize, 16)
            {
                name = "__MirrorReflectionLeft" + GetEntityId(),
                isPowerOfTwo = true,
                hideFlags = HideFlags.DontSave
            };
            m_ReflectionTextureRight = new RenderTexture(m_TextureSize, m_TextureSize, 16)
            {
                name = "__MirrorReflectionRight" + GetEntityId(),
                isPowerOfTwo = true,
                hideFlags = HideFlags.DontSave
            };
            m_OldReflectionTextureSize = m_TextureSize;
        }

        if (!m_StereoCameras.TryGetValue(currentCamera, out var pair))
        {
            pair = new StereoCameras
            {
                left = CreateStereoCamera("Left", currentCamera),
                right = CreateStereoCamera("Right", currentCamera)
            };
            m_StereoCameras[currentCamera] = pair;
        }

        leftCamera = pair.left;
        rightCamera = pair.right;
    }

    private Camera CreateStereoCamera(string eye, Camera source)
    {
        var go = new GameObject(
            $"Mirror Refl Camera {eye} id{GetEntityId()} for {source.GetEntityId()}",
            typeof(Camera));
        var reflectionCamera = go.GetComponent<Camera>();
        reflectionCamera.enabled = false;
        reflectionCamera.allowHDR = false;
        reflectionCamera.stereoTargetEye = StereoTargetEyeMask.None;
        reflectionCamera.clearFlags = source.clearFlags;
        reflectionCamera.backgroundColor = source.backgroundColor;
        reflectionCamera.useOcclusionCulling = source.useOcclusionCulling;

        if (GraphicsSettings.currentRenderPipeline is UniversalRenderPipelineAsset
            && !go.GetComponent<UniversalAdditionalCameraData>())
        {
            go.AddComponent<UniversalAdditionalCameraData>();
        }

        go.hideFlags = HideFlags.HideAndDontSave;
        return reflectionCamera;
    }

    private void RenderEye(
        Camera source,
        Camera.StereoscopicEye eye,
        Camera reflectionCamera,
        RenderTexture target,
        Vector4 reflectionPlane)
    {
        Matrix4x4 reflection = Matrix4x4.zero;
        CalculateReflectionMatrix(ref reflection, reflectionPlane);

        reflectionCamera.worldToCameraMatrix = source.GetStereoViewMatrix(eye) * reflection;
        reflectionCamera.projectionMatrix = source.GetStereoProjectionMatrix(eye);
        reflectionCamera.cullingMask = ~(1 << 4) & m_ReflectLayers.value;
        reflectionCamera.targetTexture = target;

        GL.invertCulling = true;
        reflectionCamera.Render();
        GL.invertCulling = false;

        reflectionCamera.targetTexture = null;
    }

    private void CreateMirrorObjects(Camera currentCamera, out Camera reflectionCamera)
    {
        reflectionCamera = null;

        // Reflection render texture
        if (!m_ReflectionTexture || m_OldReflectionTextureSize != m_TextureSize)
        {
            if (m_ReflectionTexture)
                DestroyImmediate(m_ReflectionTexture);
            m_ReflectionTexture = new RenderTexture(m_TextureSize, m_TextureSize, 16);
            m_ReflectionTexture.name = "__MirrorReflection" + GetEntityId();
            m_ReflectionTexture.isPowerOfTwo = true;
            m_ReflectionTexture.hideFlags = HideFlags.DontSave;
            m_OldReflectionTextureSize = m_TextureSize;
        }

        // Camera for reflection
        reflectionCamera = m_ReflectionCameras[currentCamera] as Camera;
        if (!reflectionCamera) // catch both not-in-dictionary and in-dictionary-but-deleted-GO
        {
            GameObject go = new GameObject("Mirror Refl Camera id" + GetEntityId() + " for " + currentCamera.GetEntityId(), typeof(Camera), typeof(Skybox));
            reflectionCamera = go.GetComponent<Camera>();
            reflectionCamera.enabled = false;
            reflectionCamera.allowHDR = false;
            if (GraphicsSettings.currentRenderPipeline is UniversalRenderPipelineAsset
                && !go.GetComponent<UniversalAdditionalCameraData>())
            {
                go.AddComponent<UniversalAdditionalCameraData>();
            }
            reflectionCamera.transform.position = transform.position;
            reflectionCamera.transform.rotation = transform.rotation;
            go.hideFlags = HideFlags.HideAndDontSave;
            m_ReflectionCameras[currentCamera] = reflectionCamera;
        }
    }

    // Extended sign: returns -1, 0 or 1 based on sign of a
    private static float sgn(float a)
    {
        if (a > 0.0f) return 1.0f;
        if (a < 0.0f) return -1.0f;
        return 0.0f;
    }

    // Given position/normal of the plane, calculates plane in camera space.
    private Vector4 CameraSpacePlane(Camera cam, Vector3 pos, Vector3 normal, float sideSign)
    {
        Vector3 offsetPos = pos + normal * m_ClipPlaneOffset;
        Matrix4x4 m = cam.worldToCameraMatrix;
        Vector3 cpos = m.MultiplyPoint(offsetPos);
        Vector3 cnormal = m.MultiplyVector(normal).normalized * sideSign;
        return new Vector4(cnormal.x, cnormal.y, cnormal.z, -Vector3.Dot(cpos, cnormal));
    }

    // Calculates reflection matrix around the given plane
    private static void CalculateReflectionMatrix(ref Matrix4x4 reflectionMat, Vector4 plane)
    {
        reflectionMat.m00 = (1F - 2F * plane[0] * plane[0]);
        reflectionMat.m01 = (-2F * plane[0] * plane[1]);
        reflectionMat.m02 = (-2F * plane[0] * plane[2]);
        reflectionMat.m03 = (-2F * plane[3] * plane[0]);

        reflectionMat.m10 = (-2F * plane[1] * plane[0]);
        reflectionMat.m11 = (1F - 2F * plane[1] * plane[1]);
        reflectionMat.m12 = (-2F * plane[1] * plane[2]);
        reflectionMat.m13 = (-2F * plane[3] * plane[1]);

        reflectionMat.m20 = (-2F * plane[2] * plane[0]);
        reflectionMat.m21 = (-2F * plane[2] * plane[1]);
        reflectionMat.m22 = (1F - 2F * plane[2] * plane[2]);
        reflectionMat.m23 = (-2F * plane[3] * plane[2]);

        reflectionMat.m30 = 0F;
        reflectionMat.m31 = 0F;
        reflectionMat.m32 = 0F;
        reflectionMat.m33 = 1F;
    }
}