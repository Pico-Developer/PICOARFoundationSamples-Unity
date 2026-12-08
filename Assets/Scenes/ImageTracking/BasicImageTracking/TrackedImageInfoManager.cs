using System;
using System.Collections.Generic;
using ImageTrackingSmoothing;
using UnityEngine;
using UnityEngine.UI;
using UnityEngine.XR.ARSubsystems;
using UnityEngine.XR.ARFoundation;

namespace UnityEngine.XR.ARFoundation.Samples
{
    /// This component listens for images detected by the <c>XRImageTrackingSubsystem</c>
    /// and overlays some information as well as the source Texture2D on top of the
    /// detected image.
    /// </summary>
    [RequireComponent(typeof(ARTrackedImageManager))]
    public class TrackedImageInfoManager : MonoBehaviour
    {
        [SerializeField]
        [Tooltip("The camera to set on the world space UI canvas for each instantiated image info.")]
        Camera m_WorldSpaceCanvasCamera;

        /// <summary>
        /// The prefab has a world space UI canvas,
        /// which requires a camera to function properly.
        /// </summary>
        public Camera worldSpaceCanvasCamera
        {
            get { return m_WorldSpaceCanvasCamera; }
            set { m_WorldSpaceCanvasCamera = value; }
        }

        [SerializeField]
        [Tooltip("If an image is detected but no source texture can be found, this texture is used instead.")]
        Texture2D m_DefaultTexture;

        [SerializeField]
        [Tooltip("Optional optimization owner. When it has a binding for a tracked image, the hidden source visual is not refreshed.")]
        TrackedImagePoseOptimizationBootstrap m_OptimizationBootstrap;

        static readonly int s_BaseMap = Shader.PropertyToID("_BaseMap");
        static readonly int s_MainTex = Shader.PropertyToID("_MainTex");
        MaterialPropertyBlock m_PropertyBlock;

        /// <summary>
        /// If an image is detected but no source texture can be found,
        /// this texture is used instead.
        /// </summary>
        public Texture2D defaultTexture
        {
            get { return m_DefaultTexture; }
            set { m_DefaultTexture = value; }
        }

        ARTrackedImageManager m_TrackedImageManager;

        void Awake()
        {
            m_TrackedImageManager = GetComponent<ARTrackedImageManager>();
            if (m_OptimizationBootstrap == null)
            {
                m_OptimizationBootstrap =
                    FindAnyObjectByType<TrackedImagePoseOptimizationBootstrap>();
            }
        }

        void OnEnable()
        {
            m_TrackedImageManager.trackablesChanged.AddListener(OnTrackedImagesChanged);
        }

        void OnDisable()
        {
            m_TrackedImageManager.trackablesChanged.RemoveListener(OnTrackedImagesChanged);
        }

        void UpdateInfo(ARTrackedImage trackedImage)
        {
            // The optimized content root owns the visible image. Do not spend
            // CPU or allocate materials for the hidden source visual.
            if (m_OptimizationBootstrap != null
                && m_OptimizationBootstrap.isActiveAndEnabled
                && m_OptimizationBootstrap.TryGetBinding(
                    trackedImage.trackableId,
                    out _,
                    out _))
            {
                return;
            }

            // Set canvas camera. The world space camera is optional in this sample.
            var canvas = trackedImage.GetComponentInChildren<Canvas>();
            if (canvas != null && worldSpaceCanvasCamera != null)
            {
                canvas.worldCamera = worldSpaceCanvasCamera;
            }

            // Update information about the tracked image
            var text = canvas != null ? canvas.GetComponentInChildren<Text>() : null;
            if (text != null)
            {
                text.text = string.Format(
                    "{0}\ntrackingState: {1}\nGUID: {2}\nReference size: {3} cm\nDetected size: {4} cm",
                    trackedImage.referenceImage.name,
                    trackedImage.trackingState,
                    trackedImage.referenceImage.guid,
                    trackedImage.referenceImage.size * 100f,
                    trackedImage.size * 100f);
            }

            if (trackedImage.transform.childCount == 0)
            {
                return;
            }

            var planeParentGo = trackedImage.transform.GetChild(0).gameObject;
            if (planeParentGo.transform.childCount == 0)
            {
                return;
            }

            var planeGo = planeParentGo.transform.GetChild(0).gameObject;

            // Disable the visual plane if it is not being tracked
            if (trackedImage.trackingState != TrackingState.None)
            {
                planeGo.SetActive(true);

                // The image extents is only valid when the image is being tracked
                trackedImage.transform.localScale = new Vector3(trackedImage.size.x, 1f, trackedImage.size.y);

                // Set the texture without instantiating a material per image.
                var renderer = planeGo.GetComponentInChildren<MeshRenderer>();
                if (renderer != null)
                {
                    Texture texture = trackedImage.referenceImage.texture == null
                        ? defaultTexture
                        : trackedImage.referenceImage.texture;
                    if (m_PropertyBlock == null)
                    {
                        m_PropertyBlock = new MaterialPropertyBlock();
                    }

                    renderer.GetPropertyBlock(m_PropertyBlock);
                    m_PropertyBlock.SetTexture(s_BaseMap, texture);
                    m_PropertyBlock.SetTexture(s_MainTex, texture);
                    renderer.SetPropertyBlock(m_PropertyBlock);
                }
            }
            else
            {
                planeGo.SetActive(false);
            }
        }

        void OnTrackedImagesChanged(ARTrackablesChangedEventArgs<ARTrackedImage> eventArgs)
        {
            foreach (var trackedImage in eventArgs.added)
            {
                // Give the initial image a reasonable default scale
                trackedImage.transform.localScale = new Vector3(0.01f, 1f, 0.01f);

                UpdateInfo(trackedImage);
            }

            foreach (var trackedImage in eventArgs.updated)
                UpdateInfo(trackedImage);
        }
    }
}