using UnityEngine;
using UnityEngine.UI;
using UnityEngine.XR.ARFoundation;
using UnityEngine.XR.ARSubsystems;

namespace ImageTrackingSmoothing
{
    /// <summary>
    /// Displays the detected reference image on an independent content plane.
    /// The pose smoother owns the plane's world pose and visibility.
    /// </summary>
    [DisallowMultipleComponent]
    public sealed class TrackedImageReferenceVisual : MonoBehaviour
    {
        [SerializeField] private MeshRenderer m_ImageRenderer;
        [SerializeField] private Texture2D m_FallbackTexture;
        [SerializeField] private Text m_InfoText;
        [SerializeField] private Canvas m_InfoCanvas;

        private static readonly int s_BaseMap = Shader.PropertyToID("_BaseMap");
        private static readonly int s_MainTex = Shader.PropertyToID("_MainTex");
        private ARTrackedImage m_Source;
        private Camera m_WorldSpaceCanvasCamera;
        private MaterialPropertyBlock m_PropertyBlock;
        private Texture m_AppliedTexture;
        private bool m_HasAppliedTexture;
        private TrackingState m_AppliedTrackingState;
        private Vector2 m_AppliedDetectedSize;
        private bool m_HasAppliedInfo;

        internal void Bind(ARTrackedImage source)
        {
            m_Source = source;
            m_HasAppliedTexture = false;
            m_HasAppliedInfo = false;
            Refresh();
        }

        internal void SetWorldSpaceCanvasCamera(Camera camera)
        {
            m_WorldSpaceCanvasCamera = camera;
            ApplyCanvasCamera();
        }

        private void LateUpdate()
        {
            Refresh();
        }

        internal void Refresh()
        {
            // Preserve the last appearance during the existing removal grace.
            if (m_Source == null)
            {
                return;
            }

            Vector2 size = ResolveSize(
                m_Source.size,
                m_Source.referenceImage.size);
            transform.localScale = new Vector3(size.x, 1f, size.y);

            EnsureReferences();
            ApplyCanvasCamera();

            TrackingState trackingState = m_Source.trackingState;
            if (m_ImageRenderer != null)
            {
                m_ImageRenderer.enabled = trackingState != TrackingState.None;
            }

            RefreshInfo(trackingState);
            ApplyTexture();
        }

        private void EnsureReferences()
        {
            if (m_ImageRenderer == null)
            {
                m_ImageRenderer = GetComponentInChildren<MeshRenderer>(true);
            }

            if (m_InfoText == null)
            {
                m_InfoText = GetComponentInChildren<Text>(true);
            }

            if (m_InfoCanvas == null)
            {
                m_InfoCanvas = GetComponentInChildren<Canvas>(true);
            }
        }

        private void ApplyCanvasCamera()
        {
            if (m_InfoCanvas == null || m_WorldSpaceCanvasCamera == null)
            {
                return;
            }

            if (m_InfoCanvas.worldCamera != m_WorldSpaceCanvasCamera)
            {
                m_InfoCanvas.worldCamera = m_WorldSpaceCanvasCamera;
            }
        }

        private void RefreshInfo(TrackingState trackingState)
        {
            if (m_InfoText == null)
            {
                return;
            }

            if (m_HasAppliedInfo
                && m_AppliedTrackingState == trackingState
                && m_AppliedDetectedSize == m_Source.size)
            {
                return;
            }

            m_InfoText.text = string.Format(
                "{0}\ntrackingState: {1}\nGUID: {2}\nReference size: {3} cm\nDetected size: {4} cm",
                m_Source.referenceImage.name,
                trackingState,
                m_Source.referenceImage.guid,
                m_Source.referenceImage.size * 100f,
                m_Source.size * 100f);
            m_AppliedTrackingState = trackingState;
            m_AppliedDetectedSize = m_Source.size;
            m_HasAppliedInfo = true;
        }

        private void ApplyTexture()
        {
            if (m_ImageRenderer == null)
            {
                return;
            }

            Texture texture = m_Source.referenceImage.texture != null
                ? m_Source.referenceImage.texture
                : m_FallbackTexture;
            if (m_HasAppliedTexture && m_AppliedTexture == texture)
            {
                return;
            }

            if (m_PropertyBlock == null)
            {
                m_PropertyBlock = new MaterialPropertyBlock();
            }

            // Keep A/B mode colors, and never instantiate or mutate a material.
            m_ImageRenderer.GetPropertyBlock(m_PropertyBlock);
            m_PropertyBlock.SetTexture(s_BaseMap, texture);
            m_PropertyBlock.SetTexture(s_MainTex, texture);
            m_ImageRenderer.SetPropertyBlock(m_PropertyBlock);
            m_AppliedTexture = texture;
            m_HasAppliedTexture = true;
        }

        internal static Vector2 ResolveSize(
            Vector2 detectedSize,
            Vector2 referenceSize)
        {
            if (HasValidSize(detectedSize))
            {
                return detectedSize;
            }

            return HasValidSize(referenceSize)
                ? referenceSize
                : new Vector2(0.1f, 0.1f);
        }

        private static bool HasValidSize(Vector2 size)
        {
            return size.x > 0f && size.y > 0f
                   && !float.IsNaN(size.x) && !float.IsNaN(size.y)
                   && !float.IsInfinity(size.x)
                   && !float.IsInfinity(size.y);
        }

        internal static void BindContent(
            Transform contentRoot,
            ARTrackedImage source,
            Camera worldSpaceCanvasCamera = null)
        {
            if (contentRoot == null)
            {
                return;
            }

            TrackedImageReferenceVisual visual =
                contentRoot.GetComponentInChildren<TrackedImageReferenceVisual>(
                    true);
            if (visual == null)
            {
                return;
            }

            visual.SetWorldSpaceCanvasCamera(worldSpaceCanvasCamera);
            visual.Bind(source);
        }
    }
}
