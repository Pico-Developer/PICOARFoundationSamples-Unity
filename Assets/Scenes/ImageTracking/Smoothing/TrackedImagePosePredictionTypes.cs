using System;
using ByteDance.PICO.XR;
using UnityEngine;

namespace ImageTrackingSmoothing
{
    public enum PosePredictionMode
    {
        Invalid,
        Measured,
        Predicted,
        Corrected,
        Held
    }

    public enum PosePredictionSubmitStatus
    {
        Initialized,
        NewObservation,
        RepeatedTimestamp,
        TimestampUnavailable,
        TimestampRollbackReset,
        InvalidInputReset,
        DiscontinuityReset
    }

    public enum PosePredictionResetReason
    {
        None,
        SemanticKeyChanged,
        SourceRebound,
        InvalidFrame,
        ExplicitClear,
        BindOrConfigure,
        TimestampInvalid,
        DiscontinuityReset
    }

    public enum TrackedImagePoseFrameInvalidReason
    {
        None,
        ManagerOrSourceUnavailable,
        TrackableNotRegistered,
        SubsystemNotRunning,
        SourceNotActive,
        SourceNotTracking,
        MetadataUnavailable,
        InvalidPose
    }

    public enum PosePredictionApplyStage
    {
        None,
        LateUpdate,
        BeforeRender
    }

    public enum PosePredictionTimeSource
    {
        LocalArrivalAge,
        PredictedDisplayTime
    }

    public enum PredictedDisplayTimeFallbackReason
    {
        None,
        NotBeforeRender,
        Disabled,
        ProviderUnavailable,
        EntityTimestampUnavailable,
        InvalidDisplayTime,
        EntityTimestampInFuture,
        ImplausibleEntityAge
    }

    public enum LinearPredictionModel
    {
        VelocityOnly,
        ConstrainedAccelerationExperimental,
        FilteredExperimental
    }

    public enum AccelerationMotionState
    {
        Disabled,
        WarmingUp,
        Accelerating,
        Cruising,
        Braking,
        Stationary,
        ReversalGuard
    }

    public enum AccelerationClampReason
    {
        None,
        Disabled,
        WarmingUp,
        DeadZone,
        DirectionUnstable,
        Stationary,
        Reversal,
        AccelerationLimit,
        StartupLimit,
        VelocityRatioLimit,
        AbsoluteContributionLimit,
        BrakingStop
    }

    [Serializable]
    public struct PosePredictionSettings
    {
        public LinearPredictionModel LinearPredictionModel;
        public float MaxPredictionHorizonSeconds;
        public float HardMaxPredictionHorizonSeconds;
        public float StaleTimeoutSeconds;
        public float MinObservationIntervalSeconds;
        public float MaxObservationIntervalSeconds;
        public float MaxLinearSpeedMetersPerSecond;
        public float MaxAngularSpeedDegreesPerSecond;
        public float LinearVelocityResponseHz;
        public float AngularVelocityResponseHz;
        public float StationaryLinearSpeedThreshold;
        public float StationaryAngularSpeedDegreesThreshold;
        public float SnapDistanceMeters;
        public float SnapAngleDegrees;
        public float PositionCorrectionTauSeconds;
        public float RotationCorrectionTauSeconds;
        public float MaxLinearAccelerationMetersPerSecondSquared;
        public float AccelerationResponseHz;
        public float AccelerationDeadZoneMetersPerSecondSquared;
        public float AccelerationDirectionConsistencyCosine;
        public float FirstAccelerationContributionMeters;
        public float MaxAccelerationContributionMeters;
        public float MaxAccelerationContributionVelocityRatio;
        public float MaxAccelerationHorizonSeconds;
        public int AccelerationSamplesForFullConfidence;
        public float BrakingCorrectionTauSeconds;
        public float StopCorrectionTauSeconds;
        public float StopReversalCorrectionCapMeters;
        public float KalmanPositionNoiseMeters;
        public float KalmanVelocityNoiseMetersPerSecond;
        public float KalmanProcessNoiseMetersPerSecondSquared;
        public float OneEuroMinCutoffHz;
        public float OneEuroBeta;
        public float OneEuroDerivativeCutoffHz;
        public bool EnableAdaptiveMovingResponse;

        public static PosePredictionSettings Default =>
            new PosePredictionSettings
            {
                LinearPredictionModel = LinearPredictionModel.VelocityOnly,
                MaxPredictionHorizonSeconds = 1f / 30f,
                HardMaxPredictionHorizonSeconds = 0.05f,
                StaleTimeoutSeconds = 0.1f,
                MinObservationIntervalSeconds = 0.01f,
                MaxObservationIntervalSeconds = 0.1f,
                MaxLinearSpeedMetersPerSecond = 2f,
                MaxAngularSpeedDegreesPerSecond = 720f,
                LinearVelocityResponseHz = 10f,
                AngularVelocityResponseHz = 10f,
                StationaryLinearSpeedThreshold = 0.01f,
                StationaryAngularSpeedDegreesThreshold = 1f,
                SnapDistanceMeters = 0.05f,
                SnapAngleDegrees = 20f,
                PositionCorrectionTauSeconds = 0.03f,
                RotationCorrectionTauSeconds = 0.03f,
                AccelerationSamplesForFullConfidence = 1
            };

        public static PosePredictionSettings ExperimentalFiltered
        {
            get
            {
                PosePredictionSettings settings = Default;
                settings.LinearPredictionModel =
                    LinearPredictionModel.FilteredExperimental;
                settings.KalmanPositionNoiseMeters = 0.015f;
                settings.KalmanVelocityNoiseMetersPerSecond = 0.35f;
                settings.KalmanProcessNoiseMetersPerSecondSquared = 15f;
                settings.OneEuroMinCutoffHz = 2f;
                settings.OneEuroBeta = 0.5f;
                settings.OneEuroDerivativeCutoffHz = 1f;
                return settings;
            }
        }

        public static PosePredictionSettings StabilityFirstFiltered
        {
            get
            {
                PosePredictionSettings settings = ExperimentalFiltered;
                settings.MaxPredictionHorizonSeconds = 1f / 60f;
                settings.HardMaxPredictionHorizonSeconds = 1f / 30f;
                settings.MaxLinearSpeedMetersPerSecond = 1.25f;
                settings.MaxAngularSpeedDegreesPerSecond = 360f;
                settings.PositionCorrectionTauSeconds = 0.08f;
                settings.RotationCorrectionTauSeconds = 0.08f;
                settings.KalmanPositionNoiseMeters = 0.025f;
                settings.KalmanVelocityNoiseMetersPerSecond = 0.3f;
                settings.KalmanProcessNoiseMetersPerSecondSquared = 6f;
                settings.OneEuroMinCutoffHz = 1.2f;
                settings.OneEuroBeta = 0.15f;
                settings.OneEuroDerivativeCutoffHz = 1f;
                return settings;
            }
        }

        public static PosePredictionSettings StaticStabilityFiltered
        {
            get
            {
                PosePredictionSettings settings = StabilityFirstFiltered;
                settings.MaxPredictionHorizonSeconds = 0f;
                settings.HardMaxPredictionHorizonSeconds = 0f;
                settings.MaxLinearSpeedMetersPerSecond = 0.75f;
                settings.MaxAngularSpeedDegreesPerSecond = 180f;
                settings.PositionCorrectionTauSeconds = 0.12f;
                settings.RotationCorrectionTauSeconds = 0.12f;
                settings.KalmanPositionNoiseMeters = 0.035f;
                settings.KalmanVelocityNoiseMetersPerSecond = 0.2f;
                settings.KalmanProcessNoiseMetersPerSecondSquared = 2f;
                settings.OneEuroMinCutoffHz = 0.8f;
                settings.OneEuroBeta = 0.05f;
                settings.OneEuroDerivativeCutoffHz = 0.8f;
                settings.EnableAdaptiveMovingResponse = true;
                return settings;
            }
        }

        public static PosePredictionSettings ExperimentalAcceleration
        {
            get
            {
                PosePredictionSettings settings = Default;
                settings.LinearPredictionModel =
                    LinearPredictionModel
                        .ConstrainedAccelerationExperimental;
                settings.MaxLinearAccelerationMetersPerSecondSquared = 8f;
                settings.AccelerationResponseHz = 5f;
                settings.AccelerationDeadZoneMetersPerSecondSquared = 0.3f;
                settings.AccelerationDirectionConsistencyCosine = 0.7f;
                settings.FirstAccelerationContributionMeters = 0.003f;
                settings.MaxAccelerationContributionMeters = 0.01f;
                settings.MaxAccelerationContributionVelocityRatio = 0.5f;
                settings.MaxAccelerationHorizonSeconds = 0.05f;
                settings.AccelerationSamplesForFullConfidence = 3;
                settings.BrakingCorrectionTauSeconds = 0.025f;
                settings.StopCorrectionTauSeconds = 0.015f;
                settings.StopReversalCorrectionCapMeters = 0.005f;
                return settings;
            }
        }

        public PosePredictionSettings Sanitized()
        {
            PosePredictionSettings sanitized = this;
            sanitized.MaxPredictionHorizonSeconds =
                NonNegative(MaxPredictionHorizonSeconds);
            sanitized.HardMaxPredictionHorizonSeconds =
                NonNegative(HardMaxPredictionHorizonSeconds);
            sanitized.StaleTimeoutSeconds =
                NonNegative(StaleTimeoutSeconds);
            sanitized.MinObservationIntervalSeconds =
                NonNegative(MinObservationIntervalSeconds);
            sanitized.MaxObservationIntervalSeconds = Mathf.Max(
                sanitized.MinObservationIntervalSeconds,
                NonNegative(MaxObservationIntervalSeconds));
            sanitized.MaxLinearSpeedMetersPerSecond =
                NonNegative(MaxLinearSpeedMetersPerSecond);
            sanitized.MaxAngularSpeedDegreesPerSecond =
                NonNegative(MaxAngularSpeedDegreesPerSecond);
            sanitized.LinearVelocityResponseHz =
                NonNegative(LinearVelocityResponseHz);
            sanitized.AngularVelocityResponseHz =
                NonNegative(AngularVelocityResponseHz);
            sanitized.StationaryLinearSpeedThreshold =
                NonNegative(StationaryLinearSpeedThreshold);
            sanitized.StationaryAngularSpeedDegreesThreshold =
                NonNegative(StationaryAngularSpeedDegreesThreshold);
            sanitized.SnapDistanceMeters =
                NonNegative(SnapDistanceMeters);
            sanitized.SnapAngleDegrees =
                NonNegative(SnapAngleDegrees);
            sanitized.PositionCorrectionTauSeconds =
                NonNegative(PositionCorrectionTauSeconds);
            sanitized.RotationCorrectionTauSeconds =
                NonNegative(RotationCorrectionTauSeconds);
            sanitized.MaxLinearAccelerationMetersPerSecondSquared =
                NonNegative(
                    MaxLinearAccelerationMetersPerSecondSquared);
            sanitized.AccelerationResponseHz =
                NonNegative(AccelerationResponseHz);
            sanitized.AccelerationDeadZoneMetersPerSecondSquared =
                NonNegative(
                    AccelerationDeadZoneMetersPerSecondSquared);
            sanitized.AccelerationDirectionConsistencyCosine =
                float.IsNaN(AccelerationDirectionConsistencyCosine)
                || float.IsInfinity(
                    AccelerationDirectionConsistencyCosine)
                    ? 0f
                    : Mathf.Clamp(
                        AccelerationDirectionConsistencyCosine,
                        -1f,
                        1f);
            sanitized.FirstAccelerationContributionMeters =
                NonNegative(FirstAccelerationContributionMeters);
            sanitized.MaxAccelerationContributionMeters =
                NonNegative(MaxAccelerationContributionMeters);
            sanitized.MaxAccelerationContributionVelocityRatio =
                NonNegative(MaxAccelerationContributionVelocityRatio);
            sanitized.MaxAccelerationHorizonSeconds =
                NonNegative(MaxAccelerationHorizonSeconds);
            sanitized.AccelerationSamplesForFullConfidence =
                Mathf.Max(1, AccelerationSamplesForFullConfidence);
            sanitized.BrakingCorrectionTauSeconds =
                NonNegative(BrakingCorrectionTauSeconds);
            sanitized.StopCorrectionTauSeconds =
                NonNegative(StopCorrectionTauSeconds);
            sanitized.StopReversalCorrectionCapMeters =
                NonNegative(StopReversalCorrectionCapMeters);
            sanitized.KalmanPositionNoiseMeters =
                NonNegative(KalmanPositionNoiseMeters);
            sanitized.KalmanVelocityNoiseMetersPerSecond =
                NonNegative(KalmanVelocityNoiseMetersPerSecond);
            sanitized.KalmanProcessNoiseMetersPerSecondSquared =
                NonNegative(
                    KalmanProcessNoiseMetersPerSecondSquared);
            sanitized.OneEuroMinCutoffHz =
                NonNegative(OneEuroMinCutoffHz);
            sanitized.OneEuroBeta = NonNegative(OneEuroBeta);
            sanitized.OneEuroDerivativeCutoffHz =
                NonNegative(OneEuroDerivativeCutoffHz);
            return sanitized;
        }

        private static float NonNegative(float value)
        {
            return float.IsNaN(value) || float.IsInfinity(value)
                ? 0f
                : Mathf.Max(0f, value);
        }
    }

    public readonly struct PosePredictionResult
    {
        public PosePredictionResult(
            Pose pose,
            PosePredictionMode mode,
            long sourceEntityTimestampNs,
            float predictionHorizonSeconds,
            float confidence,
            bool hasPose)
        {
            Pose = pose;
            Mode = mode;
            SourceEntityTimestampNs = sourceEntityTimestampNs;
            PredictionHorizonSeconds = predictionHorizonSeconds;
            Confidence = confidence;
            HasPose = hasPose;
        }

        public Pose Pose { get; }

        public PosePredictionMode Mode { get; }

        public long SourceEntityTimestampNs { get; }

        public float PredictionHorizonSeconds { get; }

        public float Confidence { get; }

        public bool HasPose { get; }
    }

    public readonly struct TrackedImagePoseFrameDiagnostics
    {
        public TrackedImagePoseFrameDiagnostics(
            PosePredictionResetReason resetReason,
            ulong previousEntityId,
            ulong currentEntityId,
            PXR_ImageTrackingAlignmentMode previousAlignmentMode,
            PXR_ImageTrackingAlignmentMode currentAlignmentMode,
            bool previousIsAligned,
            bool currentIsAligned,
            EntityId previousPredictionSpaceId,
            EntityId currentPredictionSpaceId,
            bool sourceRebound,
            TrackedImagePoseFrameInvalidReason invalidFrameReason,
            PosePredictionSubmitStatus lastSubmitStatus,
            bool hasValidPose)
        {
            ResetReason = resetReason;
            PreviousEntityId = previousEntityId;
            CurrentEntityId = currentEntityId;
            PreviousAlignmentMode = previousAlignmentMode;
            CurrentAlignmentMode = currentAlignmentMode;
            PreviousIsAligned = previousIsAligned;
            CurrentIsAligned = currentIsAligned;
            PreviousPredictionSpaceId = previousPredictionSpaceId;
            CurrentPredictionSpaceId = currentPredictionSpaceId;
            SourceRebound = sourceRebound;
            InvalidFrameReason = invalidFrameReason;
            LastSubmitStatus = lastSubmitStatus;
            HasValidPose = hasValidPose;
        }

        public PosePredictionResetReason ResetReason { get; }

        public ulong PreviousEntityId { get; }

        public ulong CurrentEntityId { get; }

        public PXR_ImageTrackingAlignmentMode PreviousAlignmentMode { get; }

        public PXR_ImageTrackingAlignmentMode CurrentAlignmentMode { get; }

        public bool PreviousIsAligned { get; }

        public bool CurrentIsAligned { get; }

        public EntityId PreviousPredictionSpaceId { get; }

        public EntityId CurrentPredictionSpaceId { get; }

        public bool SourceRebound { get; }

        public TrackedImagePoseFrameInvalidReason InvalidFrameReason { get; }

        public PosePredictionSubmitStatus LastSubmitStatus { get; }

        public bool HasValidPose { get; }
    }

    public readonly struct PosePredictionAppliedSnapshot
    {
        public PosePredictionAppliedSnapshot(
            Pose pose,
            PosePredictionMode mode,
            float predictionHorizonSeconds,
            double localTimeSeconds,
            PosePredictionApplyStage stage,
            bool targetActive,
            long sourceEntityTimestampNs,
            PosePredictionTimeSource timeSource,
            double predictedDisplayTimeMilliseconds,
            float entityToDisplayAgeSeconds,
            PredictedDisplayTimeFallbackReason
                displayTimeFallbackReason)
        {
            Pose = pose;
            Mode = mode;
            PredictionHorizonSeconds = predictionHorizonSeconds;
            LocalTimeSeconds = localTimeSeconds;
            Stage = stage;
            TargetActive = targetActive;
            SourceEntityTimestampNs = sourceEntityTimestampNs;
            TimeSource = timeSource;
            PredictedDisplayTimeMilliseconds =
                predictedDisplayTimeMilliseconds;
            EntityToDisplayAgeSeconds = entityToDisplayAgeSeconds;
            DisplayTimeFallbackReason = displayTimeFallbackReason;
        }

        public Pose Pose { get; }

        public PosePredictionMode Mode { get; }

        public float PredictionHorizonSeconds { get; }

        public double LocalTimeSeconds { get; }

        public PosePredictionApplyStage Stage { get; }

        public bool TargetActive { get; }

        public long SourceEntityTimestampNs { get; }

        public PosePredictionTimeSource TimeSource { get; }

        public double PredictedDisplayTimeMilliseconds { get; }

        public float EntityToDisplayAgeSeconds { get; }

        public PredictedDisplayTimeFallbackReason
            DisplayTimeFallbackReason { get; }
    }

    internal readonly struct PosePredictionTiming
    {
        internal PosePredictionTiming(
            PosePredictionTimeSource timeSource,
            double predictedDisplayTimeMilliseconds,
            float entityToDisplayAgeSeconds,
            PredictedDisplayTimeFallbackReason fallbackReason)
        {
            TimeSource = timeSource;
            PredictedDisplayTimeMilliseconds =
                predictedDisplayTimeMilliseconds;
            EntityToDisplayAgeSeconds = entityToDisplayAgeSeconds;
            FallbackReason = fallbackReason;
        }

        internal PosePredictionTimeSource TimeSource { get; }

        internal double PredictedDisplayTimeMilliseconds { get; }

        internal float EntityToDisplayAgeSeconds { get; }

        internal PredictedDisplayTimeFallbackReason FallbackReason { get; }

        internal bool UsesPredictedDisplayTime =>
            TimeSource == PosePredictionTimeSource.PredictedDisplayTime;

        internal static PosePredictionTiming Local(
            PredictedDisplayTimeFallbackReason reason,
            double predictedDisplayTimeMilliseconds = 0.0,
            float entityToDisplayAgeSeconds = 0f)
        {
            return new PosePredictionTiming(
                PosePredictionTimeSource.LocalArrivalAge,
                predictedDisplayTimeMilliseconds,
                entityToDisplayAgeSeconds,
                reason);
        }
    }

    internal static class PredictedDisplayTimeResolver
    {
        private const double k_NanosecondsPerMillisecond = 1000000.0;
        private const double k_MillisecondsPerSecond = 1000.0;
        private const double k_FutureToleranceSeconds = 0.005;
        private const double k_MaxPlausibleEntityAgeSeconds = 0.25;

        internal static PosePredictionTiming Resolve(
            double predictedDisplayTimeMilliseconds,
            long entityTimestampNs)
        {
            if (double.IsNaN(predictedDisplayTimeMilliseconds)
                || double.IsInfinity(predictedDisplayTimeMilliseconds)
                || predictedDisplayTimeMilliseconds <= 0.0)
            {
                return PosePredictionTiming.Local(
                    PredictedDisplayTimeFallbackReason.InvalidDisplayTime);
            }

            if (entityTimestampNs == 0L)
            {
                return PosePredictionTiming.Local(
                    PredictedDisplayTimeFallbackReason
                        .EntityTimestampUnavailable,
                    predictedDisplayTimeMilliseconds);
            }

            double entityTimestampMilliseconds =
                entityTimestampNs / k_NanosecondsPerMillisecond;
            double entityToDisplayAgeSeconds =
                (predictedDisplayTimeMilliseconds
                 - entityTimestampMilliseconds)
                / k_MillisecondsPerSecond;
            if (double.IsNaN(entityToDisplayAgeSeconds)
                || double.IsInfinity(entityToDisplayAgeSeconds))
            {
                return PosePredictionTiming.Local(
                    PredictedDisplayTimeFallbackReason.InvalidDisplayTime);
            }

            if (entityToDisplayAgeSeconds
                < -k_FutureToleranceSeconds)
            {
                return PosePredictionTiming.Local(
                    PredictedDisplayTimeFallbackReason
                        .EntityTimestampInFuture,
                    predictedDisplayTimeMilliseconds,
                    (float)entityToDisplayAgeSeconds);
            }

            if (entityToDisplayAgeSeconds
                > k_MaxPlausibleEntityAgeSeconds)
            {
                return PosePredictionTiming.Local(
                    PredictedDisplayTimeFallbackReason
                        .ImplausibleEntityAge,
                    predictedDisplayTimeMilliseconds,
                    (float)entityToDisplayAgeSeconds);
            }

            return new PosePredictionTiming(
                PosePredictionTimeSource.PredictedDisplayTime,
                predictedDisplayTimeMilliseconds,
                Mathf.Max(0f, (float)entityToDisplayAgeSeconds),
                PredictedDisplayTimeFallbackReason.None);
        }
    }

    public readonly struct PosePredictionDiagnostics
    {
        public PosePredictionDiagnostics(
            Vector3 linearVelocity,
            Vector3 angularVelocityRadians,
            int acceptedObservationCount,
            PosePredictionSubmitStatus lastSubmitStatus,
            float lastPositionResidualMeters,
            float lastRotationResidualDegrees,
            LinearPredictionModel linearPredictionModel =
                LinearPredictionModel.VelocityOnly,
            AccelerationMotionState accelerationState =
                AccelerationMotionState.Disabled,
            Vector3 linearAcceleration = default,
            float longitudinalAcceleration = 0f,
            float accelerationConfidence = 0f,
            Vector3 accelerationContribution = default,
            AccelerationClampReason accelerationClampReason =
                AccelerationClampReason.None,
            float lastNextObservationResidualMeters = 0f,
            Vector3 filteredLinearVelocity = default,
            float filterInnovationMeters = 0f,
            float filterInnovationSigma = 0f,
            float activeProcessNoiseMetersPerSecondSquared = 0f,
            bool filterMotionActive = false,
            float kalmanPositionGain = 0f,
            float kalmanVelocityGain = 0f,
            bool adaptiveMovingResponseActive = false)
        {
            LinearVelocity = linearVelocity;
            AngularVelocityRadians = angularVelocityRadians;
            AcceptedObservationCount = acceptedObservationCount;
            LastSubmitStatus = lastSubmitStatus;
            LastPositionResidualMeters = lastPositionResidualMeters;
            LastRotationResidualDegrees = lastRotationResidualDegrees;
            LinearPredictionModel = linearPredictionModel;
            AccelerationState = accelerationState;
            LinearAcceleration = linearAcceleration;
            LongitudinalAcceleration = longitudinalAcceleration;
            AccelerationConfidence = accelerationConfidence;
            AccelerationContribution = accelerationContribution;
            AccelerationClampReason = accelerationClampReason;
            LastNextObservationResidualMeters =
                lastNextObservationResidualMeters;
            FilteredLinearVelocity = filteredLinearVelocity;
            FilterInnovationMeters = filterInnovationMeters;
            FilterInnovationSigma = filterInnovationSigma;
            ActiveProcessNoiseMetersPerSecondSquared =
                activeProcessNoiseMetersPerSecondSquared;
            FilterMotionActive = filterMotionActive;
            KalmanPositionGain = kalmanPositionGain;
            KalmanVelocityGain = kalmanVelocityGain;
            AdaptiveMovingResponseActive =
                adaptiveMovingResponseActive;
        }

        public Vector3 LinearVelocity { get; }

        public Vector3 AngularVelocityRadians { get; }

        public int AcceptedObservationCount { get; }

        public PosePredictionSubmitStatus LastSubmitStatus { get; }

        public float LastPositionResidualMeters { get; }

        public float LastRotationResidualDegrees { get; }

        public LinearPredictionModel LinearPredictionModel { get; }

        public AccelerationMotionState AccelerationState { get; }

        public Vector3 LinearAcceleration { get; }

        public float LongitudinalAcceleration { get; }

        public float AccelerationConfidence { get; }

        public Vector3 AccelerationContribution { get; }

        public AccelerationClampReason AccelerationClampReason { get; }

        public float LastNextObservationResidualMeters { get; }

        public Vector3 FilteredLinearVelocity { get; }

        public float FilterInnovationMeters { get; }

        public float FilterInnovationSigma { get; }

        public float ActiveProcessNoiseMetersPerSecondSquared { get; }

        public bool FilterMotionActive { get; }

        public float KalmanPositionGain { get; }

        public float KalmanVelocityGain { get; }

        public bool AdaptiveMovingResponseActive { get; }
    }
}
