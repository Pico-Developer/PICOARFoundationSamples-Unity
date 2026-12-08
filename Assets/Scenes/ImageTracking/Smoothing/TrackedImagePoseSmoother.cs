using System;
using ByteDance.PICO.XR;
using UnityEngine;
using UnityEngine.XR.ARFoundation;
using UnityEngine.XR.ARSubsystems;

namespace ImageTrackingSmoothing
{
    internal readonly struct TrackedImagePoseFrame
    {
        internal TrackedImagePoseFrame(
            Pose locatedPose,
            ulong entityId,
            long entityTimestampNs,
            bool hasValidPose,
            PXR_ImageTrackingAlignmentMode alignmentMode,
            bool isAligned,
            UnityEngine.EntityId predictionSpaceId)
        {
            LocatedPose = locatedPose;
            EntityId = entityId;
            EntityTimestampNs = entityTimestampNs;
            HasValidPose = hasValidPose;
            AlignmentMode = alignmentMode;
            IsAligned = isAligned;
            PredictionSpaceId = predictionSpaceId;
        }

        internal Pose LocatedPose { get; }

        internal ulong EntityId { get; }

        internal long EntityTimestampNs { get; }

        internal bool HasValidPose { get; }

        internal PXR_ImageTrackingAlignmentMode AlignmentMode { get; }

        internal bool IsAligned { get; }

        internal UnityEngine.EntityId PredictionSpaceId { get; }
    }

    /// <summary>
    /// Drives an independent content root from PICO entity timestamps without
    /// modifying the AR Foundation tracked-image transform.
    /// </summary>
    public sealed class TrackedImagePoseSmoother : MonoBehaviour
    {
        private const float k_DefaultTrackingLossGraceSeconds = 0.2f;
        private const float k_AdaptiveOutputPositionTauSeconds = 0.01f;
        private const float k_AdaptiveOutputRotationTauSeconds = 0.01f;
        private static int s_PredictedDisplayTimeFrame = -1;
        private static double
            s_CachedPredictedDisplayTimeMilliseconds;
        private static bool s_HasCachedPredictedDisplayTime;

        [Tooltip("Manager that owns the source image.")]
        [SerializeField] private ARTrackedImageManager m_Manager;
        [Tooltip("Tracked image to read. Bind only after the manager adds it.")]
        [SerializeField] private ARTrackedImage m_Source;
        [Tooltip("Independent content root. It must not be the source.")]
        [SerializeField] private Transform m_Target;
        [Tooltip("Stable space used to estimate marker motion.")]
        [SerializeField] private Transform m_PredictionSpace;
        [Tooltip("Re-evaluate the current prediction immediately before render.")]
        [SerializeField] private bool m_ApplyOnBeforeRender = true;
        [Tooltip(
            "When available, predict from the entity XrTime to the current "
            + "frame's PICO predicted display time.")]
        [SerializeField] private bool m_UsePredictedDisplayTime;
        [SerializeField] private PosePredictionSettings m_Settings =
            default;

        private TimestampedPosePredictor m_Predictor;
        private ARTrackedImage m_BoundSource;
        private SemanticKey m_SemanticKey;
        private bool m_HasSemanticKey;
        private bool m_IsBeforeRenderSubscribed;
        private PosePredictionResult m_LastResult;
        private bool m_HasLastResult;
        private TrackedImagePoseFrameDiagnostics m_LastFrameDiagnostics;
        private bool m_HasFrameDiagnostics;
        private PosePredictionAppliedSnapshot m_LastAppliedSnapshot;
        private bool m_HasAppliedSnapshot;
        private PosePredictionResetReason m_PendingResetReason;
        private TrackedImagePoseFrameInvalidReason
            m_PendingInvalidFrameReason;
        private SemanticKey m_PendingPreviousSemanticKey;
        private bool m_PendingHasPreviousSemanticKey;
        private PosePredictionSubmitStatus m_LastSubmitStatus =
            PosePredictionSubmitStatus.InvalidInputReset;
        private bool m_HasTrackingLoss;
        private double m_TrackingLossStartTimeSeconds;
        private Pose m_OutputSmoothingPose = Pose.identity;
        private double m_OutputSmoothingTimeSeconds;
        private bool m_HasOutputSmoothingPose;

        internal Func<double> LocalClock { get; set; }

        internal Func<double> PredictedDisplayTimeMillisecondsProvider
        {
            get;
            set;
        }

        internal bool UsePredictedDisplayTime
        {
            get => m_UsePredictedDisplayTime;
            set => m_UsePredictedDisplayTime = value;
        }

        internal bool IsBeforeRenderSubscribed =>
            m_IsBeforeRenderSubscribed;

        private readonly struct SemanticKey
        {
            internal SemanticKey(
                ulong entityId,
                PXR_ImageTrackingAlignmentMode alignmentMode,
                bool isAligned,
                UnityEngine.EntityId predictionSpaceId)
            {
                EntityId = entityId;
                AlignmentMode = alignmentMode;
                IsAligned = isAligned;
                PredictionSpaceId = predictionSpaceId;
            }

            internal ulong EntityId { get; }

            internal PXR_ImageTrackingAlignmentMode AlignmentMode { get; }

            internal bool IsAligned { get; }

            internal UnityEngine.EntityId PredictionSpaceId { get; }

            internal bool Equals(SemanticKey other)
            {
                return EntityId == other.EntityId
                       && AlignmentMode == other.AlignmentMode
                       && IsAligned == other.IsAligned
                       && PredictionSpaceId == other.PredictionSpaceId;
            }
        }

        private void Awake()
        {
            EnsurePredictor();
        }

        private void OnEnable()
        {
            HideTarget();
            ClearPrediction(
                PosePredictionResetReason.BindOrConfigure,
                TrackedImagePoseFrameInvalidReason.None,
                true);
            m_BoundSource = null;
            SubscribeBeforeRender();
        }

        private void OnDisable()
        {
            UnsubscribeBeforeRender();
            HideTarget();
            ClearPrediction(
                PosePredictionResetReason.ExplicitClear,
                TrackedImagePoseFrameInvalidReason.None,
                true);
            m_BoundSource = null;
        }

        private void OnDestroy()
        {
            UnsubscribeBeforeRender();
        }

        private void OnValidate()
        {
            if (m_Settings.MaxPredictionHorizonSeconds == 0f
                && m_Settings.HardMaxPredictionHorizonSeconds == 0f
                && m_Settings.StaleTimeoutSeconds == 0f)
            {
                m_Settings = PosePredictionSettings.Default;
            }

            if (m_Predictor != null)
            {
                m_Predictor.Settings = m_Settings;
            }
        }

        private void LateUpdate()
        {
            EnsurePredictor();
            double now = GetLocalTime();
            if (!TryBuildFrame(
                    out TrackedImagePoseFrame frame,
                    out TrackedImagePoseFrameInvalidReason invalidReason))
            {
                PosePredictionResult invalidResult =
                    SubmitInvalidFrame(invalidReason, now);
                ApplyResult(
                    invalidResult,
                    PosePredictionApplyStage.LateUpdate,
                    now,
                    PosePredictionTiming.Local(
                        PredictedDisplayTimeFallbackReason
                            .NotBeforeRender));
                return;
            }

            SubmitLocatedFrame(frame, now);
            PosePredictionResult result = EvaluateAt(now);
            ApplyResult(
                result,
                PosePredictionApplyStage.LateUpdate,
                now,
                PosePredictionTiming.Local(
                    PredictedDisplayTimeFallbackReason.NotBeforeRender));
        }

        public void Bind(
            ARTrackedImageManager manager,
            ARTrackedImage source,
            Transform target)
        {
            HideTarget();
            m_Manager = manager;
            m_Source = source;
            m_Target = target;
            m_BoundSource = null;
            ClearTrackingLossState();
            ClearPrediction(
                PosePredictionResetReason.BindOrConfigure,
                TrackedImagePoseFrameInvalidReason.None,
                true);
            HideTarget();
        }

        internal void Configure(PosePredictionSettings settings)
        {
            m_Settings = settings.Sanitized();
            EnsurePredictor();
            m_Predictor.Settings = m_Settings;
            ClearTrackingLossState();
            ClearPrediction(
                PosePredictionResetReason.BindOrConfigure,
                TrackedImagePoseFrameInvalidReason.None,
                true);
        }

        public bool TryGetDiagnostics(
            out PosePredictionDiagnostics diagnostics)
        {
            if (m_Predictor == null || !m_Predictor.HasPose)
            {
                diagnostics = default;
                return false;
            }

            diagnostics = m_Predictor.Diagnostics;
            return true;
        }

        public bool TryGetLastResult(
            out PosePredictionResult result)
        {
            result = m_LastResult;
            return m_HasLastResult;
        }

        public bool TryGetLastFrameDiagnostics(
            out TrackedImagePoseFrameDiagnostics diagnostics)
        {
            diagnostics = m_LastFrameDiagnostics;
            return m_HasFrameDiagnostics;
        }

        public bool TryGetLastAppliedSnapshot(
            out PosePredictionAppliedSnapshot snapshot)
        {
            snapshot = m_LastAppliedSnapshot;
            return m_HasAppliedSnapshot;
        }

        public void ClearPrediction()
        {
            ClearTrackingLossState();
            ClearPrediction(
                PosePredictionResetReason.ExplicitClear,
                TrackedImagePoseFrameInvalidReason.None,
                true);
        }

        internal PosePredictionResult SubmitFrame(
            TrackedImagePoseFrame frame,
            double localArrivalTimeSeconds,
            double localRenderTimeSeconds)
        {
            SubmitLocatedFrame(frame, localArrivalTimeSeconds);
            return EvaluateAt(localRenderTimeSeconds);
        }

        internal void SubmitLocatedFrame(
            TrackedImagePoseFrame frame,
            double localArrivalTimeSeconds)
        {
            EnsurePredictor();
            ClearTrackingLossState();
            if (!frame.HasValidPose)
            {
                SemanticKey previousSemanticKey =
                    m_HasSemanticKey ? m_SemanticKey : default;
                m_Predictor.Invalidate();
                m_HasSemanticKey = false;
                m_LastSubmitStatus =
                    PosePredictionSubmitStatus.InvalidInputReset;
                ClearPendingReset();
                RecordFrameDiagnostics(
                    PosePredictionResetReason.InvalidFrame,
                    previousSemanticKey,
                    previousSemanticKey,
                    false,
                    TrackedImagePoseFrameInvalidReason.InvalidPose,
                    m_LastSubmitStatus,
                    false);
                return;
            }

            var semanticKey = new SemanticKey(
                frame.EntityId,
                frame.AlignmentMode,
                frame.IsAligned,
                frame.PredictionSpaceId);
            bool hadSemanticKey = m_HasSemanticKey;
            SemanticKey previousSemanticKeyForFrame =
                m_PendingHasPreviousSemanticKey
                    ? m_PendingPreviousSemanticKey
                    : hadSemanticKey
                        ? m_SemanticKey
                        : semanticKey;
            PosePredictionResetReason resetReason =
                m_PendingResetReason;
            TrackedImagePoseFrameInvalidReason invalidReason =
                m_PendingInvalidFrameReason;
            if (hadSemanticKey
                && !m_SemanticKey.Equals(semanticKey))
            {
                previousSemanticKeyForFrame = m_SemanticKey;
                m_Predictor.Clear();
                resetReason =
                    PosePredictionResetReason.SemanticKeyChanged;
                invalidReason =
                    TrackedImagePoseFrameInvalidReason.None;
            }

            m_SemanticKey = semanticKey;
            m_HasSemanticKey = true;
            m_LastSubmitStatus = m_Predictor.SubmitLocatedPose(
                frame.LocatedPose,
                frame.EntityTimestampNs,
                localArrivalTimeSeconds);
            if (resetReason == PosePredictionResetReason.None)
            {
                resetReason =
                    MapSubmitStatusToResetReason(m_LastSubmitStatus);
            }

            RecordFrameDiagnostics(
                resetReason,
                previousSemanticKeyForFrame,
                semanticKey,
                resetReason
                    == PosePredictionResetReason.SourceRebound,
                invalidReason,
                m_LastSubmitStatus,
                true);
            ClearPendingReset();
        }

        internal PosePredictionResult SubmitInvalidFrame(
            TrackedImagePoseFrameInvalidReason invalidReason,
            double localTimeSeconds)
        {
            EnsurePredictor();
            if (IsTransientTrackingLoss(invalidReason)
                && m_Predictor.HasPose)
            {
                if (!m_HasTrackingLoss)
                {
                    m_HasTrackingLoss = true;
                    m_TrackingLossStartTimeSeconds = localTimeSeconds;
                    if (m_HasLastResult && m_LastResult.HasPose)
                    {
                        m_Predictor.SuspendPredictionAtPose(
                            m_LastResult.Pose);
                    }
                    else
                    {
                        m_Predictor.SuspendPrediction(localTimeSeconds);
                    }
                }

                if (localTimeSeconds - m_TrackingLossStartTimeSeconds
                    <= k_DefaultTrackingLossGraceSeconds)
                {
                    m_LastResult = m_Predictor.Evaluate(localTimeSeconds);
                    m_HasLastResult = m_LastResult.HasPose;
                    return m_LastResult;
                }
            }

            InvalidateAndHide(invalidReason);
            return default;
        }

        private static bool IsTransientTrackingLoss(
            TrackedImagePoseFrameInvalidReason invalidReason)
        {
            return invalidReason
                    == TrackedImagePoseFrameInvalidReason.SourceNotTracking
                || invalidReason
                    == TrackedImagePoseFrameInvalidReason
                        .TrackableNotRegistered
                || invalidReason
                    == TrackedImagePoseFrameInvalidReason
                        .ManagerOrSourceUnavailable;
        }

        internal void RebindPreservingPrediction(
            ARTrackedImageManager manager,
            ARTrackedImage source,
            Transform target)
        {
            m_Manager = manager;
            m_Source = source;
            m_Target = target;
            m_BoundSource = source;
        }

        internal PosePredictionResult EvaluateAt(
            double localRenderTimeSeconds)
        {
            EnsurePredictor();
            m_LastResult =
                m_Predictor.Evaluate(localRenderTimeSeconds);
            m_HasLastResult = m_LastResult.HasPose;
            return m_LastResult;
        }

        internal PosePredictionResult EvaluateAtSourceAge(
            double localRenderTimeSeconds,
            float sourceAgeSeconds)
        {
            EnsurePredictor();
            m_LastResult = m_Predictor.EvaluateForSourceAge(
                localRenderTimeSeconds,
                sourceAgeSeconds);
            m_HasLastResult = m_LastResult.HasPose;
            return m_LastResult;
        }

        internal void ApplyBeforeRender()
        {
            if (!isActiveAndEnabled
                || m_Target == null
                || m_Predictor == null
                || !m_Predictor.HasPose)
            {
                return;
            }

            double now = GetLocalTime();
            PosePredictionTiming timing =
                ResolvePredictedDisplayTiming();
            PosePredictionResult result = timing.UsesPredictedDisplayTime
                ? EvaluateAtSourceAge(
                    now,
                    timing.EntityToDisplayAgeSeconds)
                : EvaluateAt(now);
            ApplyResult(
                result,
                PosePredictionApplyStage.BeforeRender,
                now,
                timing);
        }

        private bool TryBuildFrame(
            out TrackedImagePoseFrame frame,
            out TrackedImagePoseFrameInvalidReason invalidReason)
        {
            frame = default;
            invalidReason = TrackedImagePoseFrameInvalidReason.None;
            ARTrackedImage current = null;
            PXR_TrackedImageMetadata metadata = default;
            bool managerOrSourceAvailable =
                m_Manager != null && m_Source != null;
            bool trackableLookupSucceeded = managerOrSourceAvailable
                && m_Manager.trackables.TryGetTrackable(
                    m_Source.trackableId,
                    out current);
            bool trackableMatchesSource = trackableLookupSucceeded
                && current == m_Source;
            if (!trackableMatchesSource)
            {
                invalidReason = ClassifyFrameBuildFailure(
                    managerOrSourceAvailable,
                    trackableLookupSucceeded,
                    false,
                    false,
                    false,
                    false,
                    false,
                    false);
                return false;
            }

            if (m_BoundSource != m_Source)
            {
                m_BoundSource = m_Source;
                ClearPrediction(
                    PosePredictionResetReason.SourceRebound,
                    TrackedImagePoseFrameInvalidReason.None,
                    true);
            }

            bool subsystemValid = m_Manager.isActiveAndEnabled
                && m_Manager.subsystem != null
                && m_Manager.subsystem.running;
            bool sourceActive = m_Source.isActiveAndEnabled;
            bool sourceTracking =
                m_Source.trackingState == TrackingState.Tracking;
            bool metadataAvailable = subsystemValid
                && sourceActive
                && sourceTracking
                && m_Source.TryGetPicoMetadata(
                    out metadata);
            bool validPose = metadataAvailable
                && metadata.HasValidPose;
            if (!subsystemValid
                || !sourceActive
                || !sourceTracking
                || !metadataAvailable
                || !validPose)
            {
                invalidReason = ClassifyFrameBuildFailure(
                    true,
                    true,
                    true,
                    subsystemValid,
                    sourceActive,
                    sourceTracking,
                    metadataAvailable,
                    validPose);
                return false;
            }

            Transform predictionSpace = ResolvePredictionSpace();
            Pose pose = WorldToPredictionSpace(
                new Pose(
                    m_Source.transform.position,
                    m_Source.transform.rotation),
                predictionSpace);
            frame = new TrackedImagePoseFrame(
                pose,
                metadata.PicoEntityId,
                metadata.EntityLastUpdateTime,
                true,
                metadata.AlignmentMode,
                metadata.IsAligned,
                predictionSpace == null
                    ? EntityId.None
                    : predictionSpace.GetEntityId());
            return true;
        }

        private void ApplyResult(
            PosePredictionResult result,
            PosePredictionApplyStage stage,
            double localTimeSeconds,
            PosePredictionTiming timing)
        {
            if (m_Target == null || !result.HasPose)
            {
                HideTarget();
                return;
            }

            Pose worldPose = PredictionSpaceToWorld(
                result.Pose,
                ResolvePredictionSpace());
            worldPose = SmoothAdaptiveOutput(
                worldPose,
                localTimeSeconds,
                stage);
            m_Target.gameObject.SetActive(true);
            m_Target.SetPositionAndRotation(
                worldPose.position,
                worldPose.rotation);
            m_LastAppliedSnapshot = new PosePredictionAppliedSnapshot(
                new Pose(
                    m_Target.position,
                    m_Target.rotation),
                result.Mode,
                result.PredictionHorizonSeconds,
                localTimeSeconds,
                stage,
                m_Target.gameObject.activeInHierarchy,
                result.SourceEntityTimestampNs,
                timing.TimeSource,
                timing.PredictedDisplayTimeMilliseconds,
                timing.EntityToDisplayAgeSeconds,
                timing.FallbackReason);
            m_HasAppliedSnapshot = true;
        }

        private Pose SmoothAdaptiveOutput(
            Pose desiredPose,
            double localTimeSeconds,
            PosePredictionApplyStage stage)
        {
            if (stage != PosePredictionApplyStage.BeforeRender)
            {
                return desiredPose;
            }

            bool adaptiveMoving = m_Settings.EnableAdaptiveMovingResponse
                                  && m_Predictor != null
                                  && m_Predictor.Diagnostics
                                      .AdaptiveMovingResponseActive;
            if (!m_HasOutputSmoothingPose)
            {
                m_OutputSmoothingPose = desiredPose;
                m_OutputSmoothingTimeSeconds = localTimeSeconds;
                m_HasOutputSmoothingPose = true;
                return desiredPose;
            }

            if (!adaptiveMoving
                || double.IsNaN(localTimeSeconds)
                || double.IsInfinity(localTimeSeconds))
            {
                m_OutputSmoothingPose = desiredPose;
                m_OutputSmoothingTimeSeconds = localTimeSeconds;
                return desiredPose;
            }

            float deltaTimeSeconds = Mathf.Max(
                0f,
                (float)(localTimeSeconds
                        - m_OutputSmoothingTimeSeconds));
            float positionAlpha = ExponentialAlpha(
                deltaTimeSeconds,
                k_AdaptiveOutputPositionTauSeconds);
            float rotationAlpha = ExponentialAlpha(
                deltaTimeSeconds,
                k_AdaptiveOutputRotationTauSeconds);
            m_OutputSmoothingPose.position = Vector3.Lerp(
                m_OutputSmoothingPose.position,
                desiredPose.position,
                positionAlpha);
            m_OutputSmoothingPose.rotation = Quaternion.Slerp(
                m_OutputSmoothingPose.rotation,
                desiredPose.rotation,
                rotationAlpha);
            m_OutputSmoothingTimeSeconds = localTimeSeconds;
            return m_OutputSmoothingPose;
        }

        private static float ExponentialAlpha(float deltaTime, float tau)
        {
            if (deltaTime <= 0f)
            {
                return 0f;
            }

            return tau <= 0f
                ? 1f
                : 1f - Mathf.Exp(-deltaTime / tau);
        }

        private void ClearOutputSmoothing()
        {
            m_OutputSmoothingPose = Pose.identity;
            m_OutputSmoothingTimeSeconds = 0.0;
            m_HasOutputSmoothingPose = false;
        }

        private PosePredictionTiming ResolvePredictedDisplayTiming()
        {
            if (!TryGetPredictedDisplayTimeMilliseconds(
                    out double predictedDisplayTimeMilliseconds))
            {
                return PosePredictionTiming.Local(
                    PredictedDisplayTimeFallbackReason
                        .ProviderUnavailable);
            }

            PosePredictionTiming timing =
                PredictedDisplayTimeResolver.Resolve(
                predictedDisplayTimeMilliseconds,
                m_Predictor.LatestEntityTimestampNs);
            if (!m_UsePredictedDisplayTime)
            {
                return PosePredictionTiming.Local(
                    PredictedDisplayTimeFallbackReason.Disabled,
                    timing.PredictedDisplayTimeMilliseconds,
                    timing.EntityToDisplayAgeSeconds);
            }

            return timing;
        }

        private bool TryGetPredictedDisplayTimeMilliseconds(
            out double predictedDisplayTimeMilliseconds)
        {
            predictedDisplayTimeMilliseconds = 0.0;
            if (PredictedDisplayTimeMillisecondsProvider != null)
            {
                try
                {
                    predictedDisplayTimeMilliseconds =
                        PredictedDisplayTimeMillisecondsProvider();
                    return true;
                }
                catch (Exception)
                {
                    return false;
                }
            }

#if UNITY_ANDROID && !UNITY_EDITOR
            int frame = Time.frameCount;
            if (s_PredictedDisplayTimeFrame == frame)
            {
                predictedDisplayTimeMilliseconds =
                    s_CachedPredictedDisplayTimeMilliseconds;
                return s_HasCachedPredictedDisplayTime;
            }

            bool available;
            try
            {
                available =
                    PXR_Plugin.Pxr_GetPredictedDisplayTime(
                        ref predictedDisplayTimeMilliseconds)
                    == 0;
            }
            catch (DllNotFoundException)
            {
                available = false;
            }
            catch (EntryPointNotFoundException)
            {
                available = false;
            }

            s_PredictedDisplayTimeFrame = frame;
            s_CachedPredictedDisplayTimeMilliseconds =
                predictedDisplayTimeMilliseconds;
            s_HasCachedPredictedDisplayTime = available;
            return available;
#else
            return false;
#endif
        }

        private Transform ResolvePredictionSpace()
        {
            if (m_PredictionSpace != null)
            {
                return m_PredictionSpace;
            }

            return m_Source == null ? null : m_Source.transform.parent;
        }

        private static Pose WorldToPredictionSpace(
            Pose worldPose,
            Transform predictionSpace)
        {
            if (predictionSpace == null)
            {
                return worldPose;
            }

            return new Pose(
                predictionSpace.InverseTransformPoint(worldPose.position),
                Quaternion.Inverse(predictionSpace.rotation)
                * worldPose.rotation);
        }

        private static Pose PredictionSpaceToWorld(
            Pose localPose,
            Transform predictionSpace)
        {
            if (predictionSpace == null)
            {
                return localPose;
            }

            return new Pose(
                predictionSpace.TransformPoint(localPose.position),
                predictionSpace.rotation * localPose.rotation);
        }

        private void InvalidateAndHide(
            TrackedImagePoseFrameInvalidReason invalidReason)
        {
            ClearTrackingLossState();
            ClearPrediction(
                PosePredictionResetReason.InvalidFrame,
                invalidReason,
                false);
            HideTarget();
        }

        private void ClearTrackingLossState()
        {
            m_HasTrackingLoss = false;
            m_TrackingLossStartTimeSeconds = 0.0;
        }

        private void ClearPrediction(
            PosePredictionResetReason reason,
            TrackedImagePoseFrameInvalidReason invalidReason,
            bool carryToNextSubmit)
        {
            EnsurePredictor();
            SemanticKey previousSemanticKey =
                m_HasSemanticKey ? m_SemanticKey : default;
            bool hadSemanticKey = m_HasSemanticKey;
            m_Predictor.Clear();
            ClearOutputSmoothing();
            m_HasSemanticKey = false;
            m_LastResult = default;
            m_HasLastResult = false;
            m_LastSubmitStatus =
                PosePredictionSubmitStatus.InvalidInputReset;
            if (carryToNextSubmit)
            {
                m_PendingResetReason = reason;
                m_PendingInvalidFrameReason = invalidReason;
                m_PendingPreviousSemanticKey = previousSemanticKey;
                m_PendingHasPreviousSemanticKey = hadSemanticKey;
            }
            else
            {
                ClearPendingReset();
            }

            RecordFrameDiagnostics(
                reason,
                previousSemanticKey,
                previousSemanticKey,
                reason == PosePredictionResetReason.SourceRebound,
                invalidReason,
                m_LastSubmitStatus,
                false);
        }

        private void RecordFrameDiagnostics(
            PosePredictionResetReason resetReason,
            SemanticKey previousSemanticKey,
            SemanticKey currentSemanticKey,
            bool sourceRebound,
            TrackedImagePoseFrameInvalidReason invalidFrameReason,
            PosePredictionSubmitStatus lastSubmitStatus,
            bool hasValidPose)
        {
            m_LastFrameDiagnostics =
                new TrackedImagePoseFrameDiagnostics(
                    resetReason,
                    previousSemanticKey.EntityId,
                    currentSemanticKey.EntityId,
                    previousSemanticKey.AlignmentMode,
                    currentSemanticKey.AlignmentMode,
                    previousSemanticKey.IsAligned,
                    currentSemanticKey.IsAligned,
                    previousSemanticKey.PredictionSpaceId,
                    currentSemanticKey.PredictionSpaceId,
                    sourceRebound,
                    invalidFrameReason,
                    lastSubmitStatus,
                    hasValidPose);
            m_HasFrameDiagnostics = true;
        }

        private void ClearPendingReset()
        {
            m_PendingResetReason = PosePredictionResetReason.None;
            m_PendingInvalidFrameReason =
                TrackedImagePoseFrameInvalidReason.None;
            m_PendingPreviousSemanticKey = default;
            m_PendingHasPreviousSemanticKey = false;
        }

        private static PosePredictionResetReason
            MapSubmitStatusToResetReason(
                PosePredictionSubmitStatus status)
        {
            switch (status)
            {
                case PosePredictionSubmitStatus.TimestampUnavailable:
                case PosePredictionSubmitStatus.TimestampRollbackReset:
                case PosePredictionSubmitStatus.InvalidInputReset:
                    return PosePredictionResetReason.TimestampInvalid;
                case PosePredictionSubmitStatus.DiscontinuityReset:
                    return PosePredictionResetReason.DiscontinuityReset;
                default:
                    return PosePredictionResetReason.None;
            }
        }

        internal static TrackedImagePoseFrameInvalidReason
            ClassifyFrameBuildFailure(
                bool managerOrSourceAvailable,
                bool trackableLookupSucceeded,
                bool trackableMatchesSource,
                bool subsystemRunning,
                bool sourceActive,
                bool sourceTracking,
                bool metadataAvailable,
                bool validPose)
        {
            if (!managerOrSourceAvailable)
            {
                return TrackedImagePoseFrameInvalidReason
                    .ManagerOrSourceUnavailable;
            }

            if (!trackableLookupSucceeded
                || !trackableMatchesSource)
            {
                return TrackedImagePoseFrameInvalidReason
                    .TrackableNotRegistered;
            }

            if (!subsystemRunning)
            {
                return TrackedImagePoseFrameInvalidReason
                    .SubsystemNotRunning;
            }

            if (!sourceActive)
            {
                return TrackedImagePoseFrameInvalidReason
                    .SourceNotActive;
            }

            if (!sourceTracking)
            {
                return TrackedImagePoseFrameInvalidReason
                    .SourceNotTracking;
            }

            if (!metadataAvailable)
            {
                return TrackedImagePoseFrameInvalidReason
                    .MetadataUnavailable;
            }

            return validPose
                ? TrackedImagePoseFrameInvalidReason.None
                : TrackedImagePoseFrameInvalidReason.InvalidPose;
        }

        private void EnsurePredictor()
        {
            if (m_Predictor != null)
            {
                return;
            }

            PosePredictionSettings settings = m_Settings;
            if (settings.MaxPredictionHorizonSeconds == 0f
                && settings.HardMaxPredictionHorizonSeconds == 0f
                && settings.StaleTimeoutSeconds == 0f)
            {
                settings = PosePredictionSettings.Default;
                m_Settings = settings;
            }

            m_Predictor = new TimestampedPosePredictor(settings);
        }

        private void HideTarget()
        {
            if (m_Target != null)
            {
                m_Target.gameObject.SetActive(false);
            }
        }

        private double GetLocalTime()
        {
            return LocalClock == null
                ? Time.realtimeSinceStartupAsDouble
                : LocalClock();
        }

        private void SubscribeBeforeRender()
        {
            if (!m_ApplyOnBeforeRender || m_IsBeforeRenderSubscribed)
            {
                return;
            }

            Application.onBeforeRender += ApplyBeforeRender;
            m_IsBeforeRenderSubscribed = true;
        }

        private void UnsubscribeBeforeRender()
        {
            if (!m_IsBeforeRenderSubscribed)
            {
                return;
            }

            Application.onBeforeRender -= ApplyBeforeRender;
            m_IsBeforeRenderSubscribed = false;
        }
    }
}
