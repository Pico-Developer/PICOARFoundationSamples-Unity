using System;
using System.Collections.Generic;
using ByteDance.PICO.XR;
using UnityEngine;
using UnityEngine.XR.ARFoundation;
using UnityEngine.XR.ARSubsystems;

namespace ImageTrackingSmoothing
{
    /// <summary>
    /// Mount this next to an <see cref="ARTrackedImageManager"/> to replace
    /// each tracked image's raw visual with one filtered, timestamp-driven
    /// content root. No application-side binding code is required.
    /// </summary>
    [DisallowMultipleComponent]
    [RequireComponent(typeof(ARTrackedImageManager))]
    [DefaultExecutionOrder(ARUpdateOrder.k_TrackedImageManager - 1)]
    public sealed class TrackedImagePoseOptimizationBootstrap : MonoBehaviour
    {
        private const float k_DefaultRemovalGraceSeconds = 0.2f;

        [SerializeField]
        [Tooltip(
            "Optional content prefab. When empty, the ARTrackedImageManager "
            + "tracked image prefab is used.")]
        private GameObject m_ContentPrefab;

        [SerializeField]
        [Tooltip(
            "Optional stable parent for generated content roots. When empty, "
            + "the component's own transform is used.")]
        private Transform m_ContentRootParent;

        [SerializeField]
        [Tooltip("Log a binding summary when optimized content is created.")]
        private bool m_LogBindings;

        [SerializeField]
        [Tooltip(
            "Image hints forwarded to the PICO runtime and used to select "
            + "fixed-image smoothing.")]
        private PXR_ImageTrackingLibraryHints m_ClientLibraryHints;

        [SerializeField, HideInInspector]
        private PosePredictionSettings m_PredictionSettings =
            PosePredictionSettings.StabilityFirstFiltered;

        private readonly Dictionary<TrackableId, Binding> m_Bindings =
            new Dictionary<TrackableId, Binding>();
        private ARTrackedImageManager m_Manager;
        private bool m_Subscribed;
        private Camera m_WorldSpaceCanvasCamera;
        private const string k_LogTag = "[ImagePosePrediction]";

        internal Func<double> LocalClock { get; set; }

        private sealed class Binding
        {
            internal ARTrackedImage TrackedImage;
            internal Transform Source;
            internal Transform ContentRoot;
            internal TrackedImagePoseSmoother Smoother;
            internal Renderer[] SourceRenderers;
            internal bool[] SourceRendererStates;
            internal Canvas[] SourceCanvases;
            internal bool[] SourceCanvasStates;
            internal bool IsPendingRemoval;
            internal double RemovalTimeSeconds;
        }

        public PosePredictionSettings PredictionSettings =>
            ResolvePredictionSettings();

        /// <summary>
        /// Returns the optimized content root and smoother for a trackable.
        /// This is a read-only integration hook for diagnostics and tooling.
        /// </summary>
        public bool TryGetBinding(
            TrackableId trackableId,
            out Transform contentRoot,
            out TrackedImagePoseSmoother smoother)
        {
            if (m_Bindings.TryGetValue(trackableId, out Binding binding))
            {
                contentRoot = binding.ContentRoot;
                smoother = binding.Smoother;
                return true;
            }

            contentRoot = null;
            smoother = null;
            return false;
        }

        internal int ActiveBindingCount
        {
            get
            {
                int count = 0;
                foreach (Binding binding in m_Bindings.Values)
                {
                    if (!binding.IsPendingRemoval)
                    {
                        count++;
                    }
                }

                return count;
            }
        }

        private void Awake()
        {
            Debug.LogWarning("[ITT_DEBUG] bootstrap Awake");
            m_Manager = GetComponent<ARTrackedImageManager>();

            PXR_SpatialImageTracking.SetTrackingMode(
                PXR_ImageTrackingMode.Tracking);
            PXR_SpatialImageTracking.SetAlignmentMode(
                PXR_ImageTrackingAlignmentMode.AlignedPositionAndScale);
            PXR_SpatialImageTracking.SetAlignmentInvalidPolicy(
                PXR_ImageTrackingAlignmentInvalidPolicy.Hide);
            PXR_SpatialImageTracking.SetLibraryHints(m_ClientLibraryHints);
        }

        private void OnEnable()
        {
            Debug.LogWarning("[ITT_DEBUG] bootstrap OnEnable");
            if (m_Manager == null)
            {
                m_Manager = GetComponent<ARTrackedImageManager>();
            }

            if (m_Manager == null)
            {
                return;
            }

            Subscribe();
            if (m_Manager.subsystem != null)
            {
                BindExistingTrackables();
            }
        }

        private void OnDisable()
        {
            Unsubscribe();
            ClearBindings();
        }

        private void OnDestroy()
        {
            Unsubscribe();
            ClearBindings();
        }

        private void LateUpdate()
        {
            TickPendingRemovals(GetLocalTime());
        }

        internal static GameObject ResolveContentPrefab(
            GameObject explicitPrefab,
            GameObject managerPrefab)
        {
            return explicitPrefab != null
                ? explicitPrefab
                : managerPrefab;
        }

        internal Transform RegisterTrackable(
            TrackableId trackableId,
            Transform source,
            ARTrackedImage trackedImage,
            GameObject contentPrefab)
        {
            if (source == null)
            {
                return null;
            }

            if (m_Bindings.TryGetValue(trackableId, out Binding existing))
            {
                bool wasPendingRemoval = existing.IsPendingRemoval;
                existing.IsPendingRemoval = false;
                existing.RemovalTimeSeconds = 0.0;
                if (existing.Source != source)
                {
                    RestoreSourceVisuals(existing);
                    existing.Source = source;
                    CaptureSourceVisuals(existing);
                    HideSourceVisuals(existing);
                }

                existing.TrackedImage = trackedImage;
                TrackedImageReferenceVisual.BindContent(
                    existing.ContentRoot,
                    trackedImage,
                    ResolveWorldSpaceCanvasCamera());
                existing.Smoother.RebindPreservingPrediction(
                    m_Manager,
                    trackedImage,
                    existing.ContentRoot);
                if (m_LogBindings && wasPendingRemoval)
                {
                    Debug.Log(
                        $"{k_LogTag} reused pending trackable={trackableId} "
                        + $"bindings={ActiveBindingCount}");
                }

                return existing.ContentRoot;
            }

            if (contentPrefab == null)
            {
                Debug.LogWarning(
                    $"{k_LogTag} Trackable {trackableId} has no content "
                    + "prefab; source visuals remain visible.");
                return null;
            }

            Transform parent = m_ContentRootParent != null
                ? m_ContentRootParent
                : transform;
            var rootObject = new GameObject(
                $"Optimized Image Content {trackableId}");
            rootObject.transform.SetParent(parent, false);
            Instantiate(contentPrefab, rootObject.transform);
            TrackedImageReferenceVisual.BindContent(
                rootObject.transform,
                trackedImage,
                ResolveWorldSpaceCanvasCamera());

            TrackedImagePoseSmoother smoother =
                gameObject.AddComponent<TrackedImagePoseSmoother>();
            bool optimizeForStaticImage =
                IsStaticOptimizedReference(trackedImage);
            smoother.Configure(
                ResolvePredictionSettings(optimizeForStaticImage));
            smoother.UsePredictedDisplayTime = true;
            smoother.Bind(m_Manager, trackedImage, rootObject.transform);

            var binding = new Binding
            {
                TrackedImage = trackedImage,
                Source = source,
                ContentRoot = rootObject.transform,
                Smoother = smoother
            };
            CaptureSourceVisuals(binding);
            HideSourceVisuals(binding);
            m_Bindings.Add(trackableId, binding);

            if (m_LogBindings)
            {
                Debug.Log(
                    $"{k_LogTag} optimized trackable={trackableId} "
                    + $"static={optimizeForStaticImage} "
                    + $"bindings={m_Bindings.Count}");
            }

            return rootObject.transform;
        }

        internal bool RemoveTrackable(TrackableId trackableId)
        {
            if (!m_Bindings.TryGetValue(trackableId, out Binding binding))
            {
                return false;
            }

            if (binding.IsPendingRemoval)
            {
                return false;
            }

            binding.IsPendingRemoval = true;
            binding.RemovalTimeSeconds = GetLocalTime();
            return true;
        }

        internal void TickPendingRemovals(double now)
        {
            if (m_Bindings.Count == 0)
            {
                return;
            }

            List<TrackableId> expired = null;
            foreach (KeyValuePair<TrackableId, Binding> pair
                     in m_Bindings)
            {
                Binding binding = pair.Value;
                if (binding.IsPendingRemoval
                    && now - binding.RemovalTimeSeconds
                    > k_DefaultRemovalGraceSeconds)
                {
                    if (expired == null)
                    {
                        expired = new List<TrackableId>();
                    }

                    expired.Add(pair.Key);
                }
            }

            if (expired == null)
            {
                return;
            }

            foreach (TrackableId trackableId in expired)
            {
                Binding binding = m_Bindings[trackableId];
                m_Bindings.Remove(trackableId);
                DestroyBinding(binding);
            }
        }

        private double GetLocalTime()
        {
            return LocalClock == null
                ? Time.realtimeSinceStartupAsDouble
                : LocalClock();
        }

        private PosePredictionSettings ResolvePredictionSettings()
        {
            if (m_PredictionSettings.MaxPredictionHorizonSeconds == 0f
                && m_PredictionSettings.HardMaxPredictionHorizonSeconds == 0f
                && m_PredictionSettings.StaleTimeoutSeconds == 0f)
            {
                m_PredictionSettings =
                    PosePredictionSettings.StabilityFirstFiltered;
            }

            return m_PredictionSettings;
        }

        internal PosePredictionSettings ResolvePredictionSettings(
            bool optimizeForStaticImage)
        {
            return optimizeForStaticImage
                ? PosePredictionSettings.StaticStabilityFiltered
                : ResolvePredictionSettings();
        }

        private bool IsStaticOptimizedReference(
            ARTrackedImage trackedImage)
        {
            if (trackedImage == null)
            {
                return false;
            }

            PXR_ImageTrackingLibraryHints hints = m_ClientLibraryHints;
            if (hints == null)
            {
                return false;
            }

            XRReferenceImage referenceImage =
                trackedImage.referenceImage;
            return hints.TryGetOptimizeForStaticImage(
                       referenceImage.guid,
                       referenceImage.name,
                       out bool optimizeForStaticImage)
                   && optimizeForStaticImage;
        }

        private void Subscribe()
        {
            if (m_Subscribed || m_Manager == null)
            {
                return;
            }

            m_Manager.trackablesChanged.AddListener(OnTrackablesChanged);
            m_Subscribed = true;
        }

        private void Unsubscribe()
        {
            if (!m_Subscribed || m_Manager == null)
            {
                return;
            }

            m_Manager.trackablesChanged.RemoveListener(OnTrackablesChanged);
            m_Subscribed = false;
        }

        private void BindExistingTrackables()
        {
            GameObject prefab = ResolveContentPrefab(
                m_ContentPrefab,
                m_Manager.trackedImagePrefab);
            foreach (ARTrackedImage image in m_Manager.trackables)
            {
                RegisterTrackable(
                    image.trackableId,
                    image.transform,
                    image,
                    prefab);
            }
        }

        private void OnTrackablesChanged(
            ARTrackablesChangedEventArgs<ARTrackedImage> args)
        {
            if (m_Manager == null)
            {
                return;
            }

            GameObject prefab = ResolveContentPrefab(
                m_ContentPrefab,
                m_Manager.trackedImagePrefab);
            foreach (KeyValuePair<TrackableId, ARTrackedImage> removed
                     in args.removed)
            {
                RemoveTrackable(removed.Key);
            }

            foreach (ARTrackedImage image in args.added)
            {
                RegisterTrackable(
                    image.trackableId,
                    image.transform,
                    image,
                    prefab);
            }

            foreach (ARTrackedImage image in args.updated)
            {
                if (!m_Bindings.ContainsKey(image.trackableId))
                {
                    RegisterTrackable(
                        image.trackableId,
                        image.transform,
                        image,
                        prefab);
                }
            }
        }

        private void ClearBindings()
        {
            if (m_Bindings.Count == 0)
            {
                return;
            }

            var bindings = new List<Binding>(m_Bindings.Values);
            m_Bindings.Clear();
            foreach (Binding binding in bindings)
            {
                DestroyBinding(binding);
            }
        }

        private void DestroyBinding(Binding binding)
        {
            RestoreSourceVisuals(binding);
            if (binding.Smoother != null)
            {
                binding.Smoother.Bind(null, null, null);
                Destroy(binding.Smoother);
            }

            if (binding.ContentRoot != null)
            {
                Destroy(binding.ContentRoot.gameObject);
            }
        }

        private static void CaptureSourceVisuals(Binding binding)
        {
            if (binding.Source == null)
            {
                binding.SourceRenderers = System.Array.Empty<Renderer>();
                binding.SourceRendererStates = System.Array.Empty<bool>();
                binding.SourceCanvases = System.Array.Empty<Canvas>();
                binding.SourceCanvasStates = System.Array.Empty<bool>();
                return;
            }

            binding.SourceRenderers =
                binding.Source.GetComponentsInChildren<Renderer>(true);
            binding.SourceRendererStates =
                new bool[binding.SourceRenderers.Length];
            for (int index = 0;
                 index < binding.SourceRenderers.Length;
                 index++)
            {
                binding.SourceRendererStates[index] =
                    binding.SourceRenderers[index] != null
                    && binding.SourceRenderers[index].enabled;
            }

            binding.SourceCanvases =
                binding.Source.GetComponentsInChildren<Canvas>(true);
            binding.SourceCanvasStates =
                new bool[binding.SourceCanvases.Length];
            for (int index = 0;
                 index < binding.SourceCanvases.Length;
                 index++)
            {
                binding.SourceCanvasStates[index] =
                    binding.SourceCanvases[index] != null
                    && binding.SourceCanvases[index].enabled;
            }
        }

        private static void HideSourceVisuals(Binding binding)
        {
            if (binding.SourceRenderers != null)
            {
                for (int index = 0;
                     index < binding.SourceRenderers.Length;
                     index++)
                {
                    if (binding.SourceRenderers[index] != null)
                    {
                        binding.SourceRenderers[index].enabled = false;
                    }
                }
            }

            if (binding.SourceCanvases != null)
            {
                for (int index = 0;
                     index < binding.SourceCanvases.Length;
                     index++)
                {
                    if (binding.SourceCanvases[index] != null)
                    {
                        binding.SourceCanvases[index].enabled = false;
                    }
                }
            }
        }

        private static void RestoreSourceVisuals(Binding binding)
        {
            if (binding.SourceRenderers != null
                && binding.SourceRendererStates != null)
            {
                int count = Mathf.Min(
                    binding.SourceRenderers.Length,
                    binding.SourceRendererStates.Length);
                for (int index = 0; index < count; index++)
                {
                    if (binding.SourceRenderers[index] != null)
                    {
                        binding.SourceRenderers[index].enabled =
                            binding.SourceRendererStates[index];
                    }
                }
            }

            if (binding.SourceCanvases != null
                && binding.SourceCanvasStates != null)
            {
                int count = Mathf.Min(
                    binding.SourceCanvases.Length,
                    binding.SourceCanvasStates.Length);
                for (int index = 0; index < count; index++)
                {
                    if (binding.SourceCanvases[index] != null)
                    {
                        binding.SourceCanvases[index].enabled =
                            binding.SourceCanvasStates[index];
                    }
                }
            }
        }

        private Camera ResolveWorldSpaceCanvasCamera()
        {
            if (m_WorldSpaceCanvasCamera != null)
            {
                return m_WorldSpaceCanvasCamera;
            }

            m_WorldSpaceCanvasCamera = Camera.main;
            return m_WorldSpaceCanvasCamera;
        }
    }
}
