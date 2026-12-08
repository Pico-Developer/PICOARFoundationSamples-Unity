using UnityEngine;

namespace ImageTrackingSmoothing
{
    /// <summary>
    /// Separates per-frame located-pose refreshes from timestamped marker
    /// observations. Motion prediction is added by later implementation tasks.
    /// </summary>
    public sealed class TimestampedPosePredictor
    {
        private const float k_FilterStationaryProcessNoiseRatio = 0.55f;
        private const float k_FilterMotionEnterInnovationSigma = 0.35f;
        private const float k_FilterMotionExitInnovationSigma = 0.15f;
        private const int k_FilterMotionSamplesToEnter = 2;
        private const int k_FilterMotionSamplesToExit = 8;
        private const float k_ReacquisitionCorrectionTauMultiplier = 4f;
        private const float k_ReacquisitionCorrectionMinTauSeconds = 0.12f;
        private const float k_ReacquisitionCorrectionDurationSeconds = 0.3f;
        private const float k_AdaptiveMovingEnterSpeed = 0.25f;
        private const float k_AdaptiveMovingExitSpeed = 0.12f;
        private const float k_AdaptiveMovingDirectionCosine = 0.65f;
        private const int k_AdaptiveMovingEnterSamples = 3;
        private const int k_AdaptiveMovingExitSamples = 6;
        private const int k_AdaptiveMovingReversalExitSamples = 2;
        private const float k_AdaptiveMovingMaxHorizonSeconds = 1f / 60f;
        private const float k_AdaptiveMovingHardHorizonSeconds = 1f / 45f;
        private const float k_AdaptiveMovingMaxLinearSpeed = 1.5f;
        private const float k_AdaptiveMovingMaxAngularSpeedDegrees = 450f;
        private const float k_AdaptiveMovingCorrectionTauSeconds = 0.045f;
        private const float k_AdaptiveMovingReacquisitionTauSeconds = 0.075f;
        private const float k_AdaptiveMovingProcessNoise = 8f;
        private const float k_AdaptiveMovingPositionNoiseMeters = 0.025f;
        private const float k_AdaptiveMovingVelocityNoiseMetersPerSecond = 0.3f;
        private const float k_AdaptiveMovingOneEuroMinCutoffHz = 1.2f;
        private const float k_AdaptiveMovingOneEuroBeta = 0.12f;

        private PosePredictionSettings m_Settings;
        private Pose m_CurrentLocatedPose;
        private Pose m_LatestObservationPose;
        private long m_LatestEntityTimestampNs;
        private double m_LatestObservationArrivalTimeSeconds;
        private Vector3 m_LinearVelocity;
        private Vector3 m_AngularVelocityRadians;
        private Vector3 m_PreviousRawLinearVelocity;
        private float m_PreviousVelocityIntervalSeconds;
        private bool m_HasPreviousRawLinearVelocity;
        private Vector3 m_LinearAcceleration;
        private float m_LongitudinalAcceleration;
        private int m_AccelerationStableSampleCount;
        private float m_AccelerationConfidence;
        private AccelerationMotionState m_AccelerationState;
        private Vector3 m_AccelerationContribution;
        private AccelerationClampReason m_AccelerationClampReason;
        private float m_LastNextObservationResidualMeters;
        private int m_AcceptedObservationCount;
        private PosePredictionSubmitStatus m_LastSubmitStatus;
        private float m_LastPositionResidualMeters;
        private float m_LastRotationResidualDegrees;
        private Vector3 m_FilteredLinearVelocity;
        private Vector3 m_FilteredPosition;
        private Vector3 m_FilterPositionCovariance;
        private Vector3 m_FilterPositionVelocityCovariance;
        private Vector3 m_FilterVelocityCovariance;
        private bool m_HasFilterState;
        private bool m_FilterMotionActive;
        private int m_FilterMotionEnterSampleCount;
        private int m_FilterMotionExitSampleCount;
        private bool m_AdaptiveMovingResponseActive;
        private int m_AdaptiveMovingEnterSampleCount;
        private int m_AdaptiveMovingExitSampleCount;
        private int m_AdaptiveMovingReversalSampleCount;
        private Vector3 m_AdaptiveReversalVelocity;
        private Vector3 m_AdaptivePreviousRawVelocity;
        private bool m_HasAdaptivePreviousRawVelocity;
        private float m_FilterInnovationSigma;
        private float m_FilterInnovationMeters;
        private Vector3 m_KalmanPositionGain;
        private Vector3 m_KalmanVelocityGain;
        private Vector3 m_OneEuroPreviousRawAngularVelocity;
        private Vector3 m_OneEuroFilteredAngularVelocity;
        private Vector3 m_OneEuroAngularVelocityDerivative;
        private bool m_HasOneEuroState;
        private Vector3 m_PositionCorrection;
        private Quaternion m_RotationCorrection = Quaternion.identity;
        private double m_CorrectionStartTimeSeconds;
        private double m_ReacquisitionCorrectionEndTimeSeconds;
        private bool m_HasCorrection;
        private bool m_HasPose;
        private bool m_PredictionAvailable;
        private bool m_IsSuspended;
        private Pose m_SuspendedPose;

        public TimestampedPosePredictor(PosePredictionSettings settings)
        {
            m_Settings = settings.Sanitized();
            m_CurrentLocatedPose = Pose.identity;
            m_LatestObservationPose = Pose.identity;
            m_LastSubmitStatus =
                PosePredictionSubmitStatus.InvalidInputReset;
        }

        public PosePredictionSettings Settings
        {
            get => m_Settings;
            set
            {
                LinearPredictionModel previousModel =
                    m_Settings.LinearPredictionModel;
                m_Settings = value.Sanitized();
                if (previousModel != m_Settings.LinearPredictionModel)
                {
                    ClearAccelerationState();
                }
            }
        }

        public bool HasPose => m_HasPose;

        public int AcceptedObservationCount => m_AcceptedObservationCount;

        internal long LatestEntityTimestampNs =>
            m_LatestEntityTimestampNs;

        public PosePredictionDiagnostics Diagnostics =>
            new PosePredictionDiagnostics(
                m_LinearVelocity,
                m_AngularVelocityRadians,
                m_AcceptedObservationCount,
                m_LastSubmitStatus,
                m_LastPositionResidualMeters,
                m_LastRotationResidualDegrees,
                m_Settings.LinearPredictionModel,
                m_AccelerationState,
                m_LinearAcceleration,
                m_LongitudinalAcceleration,
                m_AccelerationConfidence,
                m_AccelerationContribution,
                m_AccelerationClampReason,
                m_LastNextObservationResidualMeters,
                m_FilteredLinearVelocity,
                m_FilterInnovationMeters,
                m_FilterInnovationSigma,
                ActiveFilterProcessNoiseMetersPerSecondSquared,
                m_FilterMotionActive,
                m_KalmanPositionGain.magnitude,
                m_KalmanVelocityGain.magnitude,
                m_AdaptiveMovingResponseActive);

        public void Clear()
        {
            m_CurrentLocatedPose = Pose.identity;
            m_LatestEntityTimestampNs = 0L;
            m_LatestObservationArrivalTimeSeconds = 0.0;
            m_LinearVelocity = Vector3.zero;
            m_AngularVelocityRadians = Vector3.zero;
            ClearFilterState();
            ClearAccelerationState();
            m_AcceptedObservationCount = 0;
            m_LastSubmitStatus =
                PosePredictionSubmitStatus.InvalidInputReset;
            m_LastPositionResidualMeters = 0f;
            m_LastRotationResidualDegrees = 0f;
            m_PositionCorrection = Vector3.zero;
            m_RotationCorrection = Quaternion.identity;
            m_CorrectionStartTimeSeconds = 0.0;
            m_ReacquisitionCorrectionEndTimeSeconds = 0.0;
            m_HasCorrection = false;
            m_HasPose = false;
            m_PredictionAvailable = false;
            m_IsSuspended = false;
            m_SuspendedPose = Pose.identity;
            ClearAdaptiveMovingResponse();
        }

        public void Invalidate()
        {
            Clear();
        }

        public void SuspendPrediction(double localTimeSeconds)
        {
            if (!m_HasPose
                || double.IsNaN(localTimeSeconds)
                || double.IsInfinity(localTimeSeconds))
            {
                return;
            }

            m_SuspendedPose = Evaluate(localTimeSeconds).Pose;
            m_IsSuspended = true;
        }

        internal void SuspendPredictionAtPose(Pose pose)
        {
            if (!m_HasPose || !IsFinite(pose))
            {
                return;
            }

            m_SuspendedPose = pose;
            m_IsSuspended = true;
        }

        public PosePredictionSubmitStatus SubmitLocatedPose(
            Pose locatedPose,
            long entityTimestampNs,
            double localArrivalTimeSeconds)
        {
            if (!IsFinite(locatedPose)
                || double.IsNaN(localArrivalTimeSeconds)
                || double.IsInfinity(localArrivalTimeSeconds))
            {
                Clear();
                return m_LastSubmitStatus;
            }

            m_HasPose = true;
            bool resumedFromSuspension = m_IsSuspended;
            Pose suspendedPose = m_SuspendedPose;
            m_IsSuspended = false;
            m_SuspendedPose = Pose.identity;

            if (entityTimestampNs == 0L)
            {
                m_CurrentLocatedPose = locatedPose;
                m_LatestEntityTimestampNs = 0L;
                m_LatestObservationArrivalTimeSeconds =
                    localArrivalTimeSeconds;
                m_LinearVelocity = Vector3.zero;
                m_AngularVelocityRadians = Vector3.zero;
                ClearFilterState();
                ClearAccelerationState();
                m_PredictionAvailable = false;
                ClearCorrection();
                m_LastSubmitStatus =
                    PosePredictionSubmitStatus.TimestampUnavailable;
                return m_LastSubmitStatus;
            }

            if (m_LatestEntityTimestampNs == 0L)
            {
                m_CurrentLocatedPose = locatedPose;
                InitializeObservation(
                    entityTimestampNs,
                    localArrivalTimeSeconds);
                m_LastSubmitStatus = PosePredictionSubmitStatus.Initialized;
                return m_LastSubmitStatus;
            }

            if (entityTimestampNs < m_LatestEntityTimestampNs)
            {
                ResetToObservation(
                    locatedPose,
                    entityTimestampNs,
                    localArrivalTimeSeconds);
                m_LastSubmitStatus =
                    PosePredictionSubmitStatus.TimestampRollbackReset;
                return m_LastSubmitStatus;
            }

            if (entityTimestampNs == m_LatestEntityTimestampNs)
            {
                if (m_Settings.LinearPredictionModel
                    != LinearPredictionModel.FilteredExperimental)
                {
                    m_CurrentLocatedPose = locatedPose;
                }

                m_LastSubmitStatus =
                    PosePredictionSubmitStatus.RepeatedTimestamp;
                return m_LastSubmitStatus;
            }

            long intervalNs =
                entityTimestampNs - m_LatestEntityTimestampNs;
            float intervalSeconds = intervalNs * 1e-9f;
            Pose displayedBeforeUpdate = resumedFromSuspension
                ? suspendedPose
                : Evaluate(localArrivalTimeSeconds).Pose;
            Pose previousObservationPose = m_LatestObservationPose;
            UpdateAdaptiveMovingResponse(
                previousObservationPose,
                locatedPose,
                intervalSeconds);
            float positionResidual = Vector3.Distance(
                displayedBeforeUpdate.position,
                locatedPose.position);
            float rotationResidual = Quaternion.Angle(
                displayedBeforeUpdate.rotation,
                locatedPose.rotation);
            m_LastPositionResidualMeters = positionResidual;
            m_LastRotationResidualDegrees = rotationResidual;
            m_LastNextObservationResidualMeters = positionResidual;
            float positionDiscontinuityBudget =
                m_Settings.SnapDistanceMeters
                + EffectiveMaxLinearSpeed
                * intervalSeconds;
            float rotationDiscontinuityBudget =
                m_Settings.SnapAngleDegrees
                + EffectiveMaxAngularSpeedDegrees
                * intervalSeconds;

            bool residualExceedsDiscontinuityBudget =
                positionResidual > positionDiscontinuityBudget
                || rotationResidual > rotationDiscontinuityBudget;
            if (intervalSeconds < m_Settings.MinObservationIntervalSeconds
                || (residualExceedsDiscontinuityBudget
                    && !resumedFromSuspension))
            {
                if (m_Settings.LinearPredictionModel
                    == LinearPredictionModel.FilteredExperimental
                    && intervalSeconds
                    >= m_Settings.MinObservationIntervalSeconds)
                {
                    RebaseFilteredObservationWithCorrection(
                        displayedBeforeUpdate,
                        locatedPose,
                        entityTimestampNs,
                        localArrivalTimeSeconds);
                    m_LastPositionResidualMeters = positionResidual;
                    m_LastRotationResidualDegrees = rotationResidual;
                    m_LastSubmitStatus =
                        PosePredictionSubmitStatus.DiscontinuityReset;
                    return m_LastSubmitStatus;
                }

                ResetToObservation(
                    locatedPose,
                    entityTimestampNs,
                    localArrivalTimeSeconds);
                m_LastPositionResidualMeters = positionResidual;
                m_LastRotationResidualDegrees = rotationResidual;
                m_LastSubmitStatus =
                    PosePredictionSubmitStatus.DiscontinuityReset;
                return m_LastSubmitStatus;
            }

            if (resumedFromSuspension && residualExceedsDiscontinuityBudget)
            {
                RebaseFilteredObservationWithCorrection(
                    displayedBeforeUpdate,
                    locatedPose,
                    entityTimestampNs,
                    localArrivalTimeSeconds);
                m_LastSubmitStatus =
                    PosePredictionSubmitStatus.NewObservation;
                return m_LastSubmitStatus;
            }

            if (intervalSeconds
                > m_Settings.MaxObservationIntervalSeconds)
            {
                if (m_Settings.LinearPredictionModel
                    != LinearPredictionModel.FilteredExperimental)
                {
                    ResetToObservation(
                        locatedPose,
                        entityTimestampNs,
                        localArrivalTimeSeconds);
                    m_LastPositionResidualMeters = positionResidual;
                    m_LastRotationResidualDegrees = rotationResidual;
                    m_LastSubmitStatus =
                        PosePredictionSubmitStatus.DiscontinuityReset;
                    return m_LastSubmitStatus;
                }

                RebaseFilteredObservationWithCorrection(
                    displayedBeforeUpdate,
                    locatedPose,
                    entityTimestampNs,
                    localArrivalTimeSeconds);
                m_LastSubmitStatus =
                    PosePredictionSubmitStatus.NewObservation;
                return m_LastSubmitStatus;
            }

            Pose filteredLocatedPose = locatedPose;
            if (m_Settings.LinearPredictionModel
                == LinearPredictionModel.FilteredExperimental)
            {
                UpdateFilter(
                    previousObservationPose,
                    locatedPose,
                    intervalSeconds);
                filteredLocatedPose.position = m_FilteredPosition;
            }

            m_CurrentLocatedPose = filteredLocatedPose;
            m_LatestObservationPose = locatedPose;
            m_LatestEntityTimestampNs = entityTimestampNs;
            m_LatestObservationArrivalTimeSeconds =
                localArrivalTimeSeconds;
            m_AcceptedObservationCount++;
            if (m_Settings.LinearPredictionModel
                != LinearPredictionModel.FilteredExperimental)
            {
                UpdateVelocities(
                    previousObservationPose,
                    locatedPose,
                    intervalSeconds);
            }
            SetCorrection(
                displayedBeforeUpdate,
                m_CurrentLocatedPose,
                localArrivalTimeSeconds);
            m_LastSubmitStatus =
                PosePredictionSubmitStatus.NewObservation;
            return m_LastSubmitStatus;
        }

        public PosePredictionResult Evaluate(
            double localRenderTimeSeconds)
        {
            return EvaluateInternal(
                localRenderTimeSeconds,
                false,
                0f);
        }

        internal PosePredictionResult EvaluateForSourceAge(
            double localRenderTimeSeconds,
            float sourceAgeSeconds)
        {
            if (float.IsNaN(sourceAgeSeconds)
                || float.IsInfinity(sourceAgeSeconds)
                || sourceAgeSeconds < 0f)
            {
                return Evaluate(localRenderTimeSeconds);
            }

            return EvaluateInternal(
                localRenderTimeSeconds,
                true,
                sourceAgeSeconds);
        }

        private PosePredictionResult EvaluateInternal(
            double localRenderTimeSeconds,
            bool hasSourceAge,
            float sourceAgeSeconds)
        {
            if (!m_HasPose)
            {
                return new PosePredictionResult(
                    Pose.identity,
                    PosePredictionMode.Invalid,
                    0L,
                    0f,
                    0f,
                    false);
            }

            if (double.IsNaN(localRenderTimeSeconds)
                || double.IsInfinity(localRenderTimeSeconds))
            {
                return new PosePredictionResult(
                    m_CurrentLocatedPose,
                    PosePredictionMode.Measured,
                    m_LatestEntityTimestampNs,
                    0f,
                    0f,
                    true);
            }

            if (m_IsSuspended)
            {
                return new PosePredictionResult(
                    m_SuspendedPose,
                    PosePredictionMode.Held,
                    m_LatestEntityTimestampNs,
                    0f,
                    1f,
                    true);
            }

            double localArrivalAgeSeconds =
                localRenderTimeSeconds
                - m_LatestObservationArrivalTimeSeconds;
            double predictionAgeSeconds = hasSourceAge
                ? sourceAgeSeconds
                : localArrivalAgeSeconds;
            bool stale = m_Settings.StaleTimeoutSeconds > 0f
                         && localArrivalAgeSeconds
                         >= m_Settings.StaleTimeoutSeconds;
            if (!m_PredictionAvailable && !m_HasCorrection)
            {
                return new PosePredictionResult(
                    m_CurrentLocatedPose,
                    stale
                        ? PosePredictionMode.Held
                        : PosePredictionMode.Measured,
                    m_LatestEntityTimestampNs,
                    0f,
                    0f,
                    true);
            }

            double effectiveRenderTimeSeconds = localRenderTimeSeconds;
            double effectivePredictionAgeSeconds = predictionAgeSeconds;
            if (stale)
            {
                effectiveRenderTimeSeconds =
                    m_LatestObservationArrivalTimeSeconds
                    + m_Settings.StaleTimeoutSeconds;
                effectivePredictionAgeSeconds =
                    m_Settings.StaleTimeoutSeconds;
            }

            float arrivalAge = (float)Mathf.Max(
                0f,
                (float)effectivePredictionAgeSeconds);
            float horizon = Mathf.Min(
                arrivalAge,
                EffectiveMaxPredictionHorizonSeconds,
                EffectiveHardMaxPredictionHorizonSeconds);
            Pose pose = m_CurrentLocatedPose;
            pose.position += m_LinearVelocity * horizon;
            m_AccelerationContribution =
                ComputeAccelerationContribution(horizon);
            pose.position += m_AccelerationContribution;
            pose.rotation = IntegrateAngularVelocity(
                                m_AngularVelocityRadians,
                                horizon)
                            * pose.rotation;
            ApplyCorrection(
                ref pose,
                effectiveRenderTimeSeconds);
            PosePredictionMode mode;
            if (stale)
            {
                mode = PosePredictionMode.Held;
            }
            else if (m_HasCorrection
                     && HasActiveCorrection(
                         effectiveRenderTimeSeconds))
            {
                mode = PosePredictionMode.Corrected;
            }
            else
            {
                mode = horizon > 0f
                    ? PosePredictionMode.Predicted
                    : PosePredictionMode.Measured;
            }

            return new PosePredictionResult(
                pose,
                mode,
                m_LatestEntityTimestampNs,
                horizon,
                1f,
                true);
        }

        private void InitializeObservation(
            long entityTimestampNs,
            double localArrivalTimeSeconds)
        {
            m_LatestEntityTimestampNs = entityTimestampNs;
            m_LatestObservationPose = m_CurrentLocatedPose;
            m_LatestObservationArrivalTimeSeconds =
                localArrivalTimeSeconds;
            m_AcceptedObservationCount = 1;
            m_PredictionAvailable = false;
            m_LinearVelocity = Vector3.zero;
            m_AngularVelocityRadians = Vector3.zero;
            ClearFilterState();
            ClearAccelerationState();
            ClearAdaptiveMovingResponse();
            m_LastPositionResidualMeters = 0f;
            m_LastRotationResidualDegrees = 0f;
            m_LastNextObservationResidualMeters = 0f;
            ClearCorrection();
        }

        private void UpdateFilter(
            Pose previousObservation,
            Pose currentObservation,
            float intervalSeconds)
        {
            if (intervalSeconds
                < m_Settings.MinObservationIntervalSeconds
                || intervalSeconds
                > m_Settings.MaxObservationIntervalSeconds)
            {
                ClearFilterState();
                m_LinearVelocity = Vector3.zero;
                m_AngularVelocityRadians = Vector3.zero;
                m_PredictionAvailable = false;
                return;
            }

            Vector3 measurement = currentObservation.position;
            if (!m_HasFilterState)
            {
                m_FilteredPosition = measurement;
                m_FilteredLinearVelocity =
                    (currentObservation.position
                     - previousObservation.position)
                    / intervalSeconds;
                m_FilteredLinearVelocity = ClampMagnitude(
                    m_FilteredLinearVelocity,
                    m_Settings.MaxLinearSpeedMetersPerSecond);
                float positionVariance = Mathf.Max(
                    EffectiveKalmanPositionNoiseMeters
                        * EffectiveKalmanPositionNoiseMeters,
                    1e-8f);
                float velocityVariance = Mathf.Max(
                    EffectiveKalmanVelocityNoiseMetersPerSecond
                        * EffectiveKalmanVelocityNoiseMetersPerSecond,
                    1e-8f);
                m_FilterPositionCovariance =
                    Vector3.one * positionVariance;
                m_FilterPositionVelocityCovariance = Vector3.zero;
                m_FilterVelocityCovariance =
                    Vector3.one * velocityVariance;
                m_HasFilterState = true;
                m_FilterInnovationMeters = 0f;
                m_FilterInnovationSigma = 0f;
                m_FilterMotionActive = false;
                m_FilterMotionEnterSampleCount = 0;
                m_FilterMotionExitSampleCount = 0;
                m_KalmanPositionGain = Vector3.zero;
                m_KalmanVelocityGain = Vector3.zero;
            }
            else
            {
                float dt = intervalSeconds;
                float measurementVariance = Mathf.Max(
                    EffectiveKalmanPositionNoiseMeters
                        * EffectiveKalmanPositionNoiseMeters,
                    1e-8f);
                float accelerationVariance = Mathf.Max(
                    ActiveFilterProcessNoiseMetersPerSecondSquared
                    * ActiveFilterProcessNoiseMetersPerSecondSquared,
                    1e-8f);
                FilterPrediction prediction = PredictFilter(
                    dt,
                    accelerationVariance);
                Vector3 innovation = measurement
                                     - prediction.Position;
                m_FilterInnovationMeters = innovation.magnitude;
                Vector3 innovationSigmaPerAxis = Divide(
                    innovation,
                    SquareRoot(
                        prediction.PositionCovariance
                        + Vector3.one * measurementVariance));
                m_FilterInnovationSigma =
                    innovationSigmaPerAxis.magnitude;
                UpdateFilterMotionState(m_FilterInnovationSigma);
                accelerationVariance = Mathf.Max(
                    ActiveFilterProcessNoiseMetersPerSecondSquared
                    * ActiveFilterProcessNoiseMetersPerSecondSquared,
                    1e-8f);
                prediction = PredictFilter(
                    dt,
                    accelerationVariance);
                innovation = measurement - prediction.Position;
                m_KalmanPositionGain =
                    Divide(
                        prediction.PositionCovariance,
                        prediction.PositionCovariance
                        + Vector3.one * measurementVariance);
                m_KalmanVelocityGain =
                    Divide(
                        prediction.PositionVelocityCovariance,
                        prediction.PositionCovariance
                        + Vector3.one * measurementVariance);
                m_FilteredPosition =
                    prediction.Position
                    + Multiply(m_KalmanPositionGain, innovation);
                m_FilteredLinearVelocity =
                    m_FilteredLinearVelocity
                    + Multiply(m_KalmanVelocityGain, innovation);
                Vector3 oldPositionVelocityCovariance =
                    prediction.PositionVelocityCovariance;
                m_FilterPositionCovariance =
                    Vector3.Max(
                        Multiply(
                            Vector3.one - m_KalmanPositionGain,
                            prediction.PositionCovariance),
                        Vector3.one * 1e-8f);
                m_FilterPositionVelocityCovariance =
                    Multiply(
                        Vector3.one - m_KalmanPositionGain,
                        oldPositionVelocityCovariance);
                m_FilterVelocityCovariance =
                    Vector3.Max(
                        prediction.VelocityCovariance
                        - Multiply(
                            m_KalmanVelocityGain,
                            oldPositionVelocityCovariance),
                        Vector3.one * 1e-8f);
            }

            m_FilteredLinearVelocity = ClampMagnitude(
                m_FilteredLinearVelocity,
                EffectiveMaxLinearSpeed);
            m_LinearVelocity = m_FilteredLinearVelocity;
            Vector3 rawAngularVelocity =
                QuaternionDeltaToAngularVelocity(
                    previousObservation.rotation,
                    currentObservation.rotation,
                    intervalSeconds);
            rawAngularVelocity = ClampMagnitude(
                rawAngularVelocity,
                EffectiveMaxAngularSpeedDegrees
                * Mathf.Deg2Rad);
            m_AngularVelocityRadians = FilterAngularVelocity(
                rawAngularVelocity,
                intervalSeconds);
            m_PredictionAvailable =
                m_LinearVelocity.sqrMagnitude > 0f
                || m_AngularVelocityRadians.sqrMagnitude > 0f;
        }

        private Vector3 FilterAngularVelocity(
            Vector3 rawAngularVelocity,
            float intervalSeconds)
        {
            if (!m_HasOneEuroState)
            {
                m_OneEuroPreviousRawAngularVelocity = rawAngularVelocity;
                m_OneEuroFilteredAngularVelocity = rawAngularVelocity;
                m_OneEuroAngularVelocityDerivative = Vector3.zero;
                m_HasOneEuroState = true;
                return rawAngularVelocity;
            }

            Vector3 derivative =
                (rawAngularVelocity
                 - m_OneEuroPreviousRawAngularVelocity)
                / intervalSeconds;
            float derivativeAlpha = LowPassAlpha(
                m_Settings.OneEuroDerivativeCutoffHz,
                intervalSeconds);
            m_OneEuroAngularVelocityDerivative = Vector3.Lerp(
                m_OneEuroAngularVelocityDerivative,
                derivative,
                derivativeAlpha);
            float cutoff = EffectiveOneEuroMinCutoffHz
                           + EffectiveOneEuroBeta
                             * m_OneEuroAngularVelocityDerivative.magnitude;
            float alpha = LowPassAlpha(cutoff, intervalSeconds);
            m_OneEuroFilteredAngularVelocity = Vector3.Lerp(
                m_OneEuroFilteredAngularVelocity,
                rawAngularVelocity,
                alpha);
            m_OneEuroPreviousRawAngularVelocity = rawAngularVelocity;
            return m_OneEuroFilteredAngularVelocity;
        }

        private static float LowPassAlpha(float cutoffHz, float dt)
        {
            if (cutoffHz <= 0f)
            {
                return 1f;
            }

            float tau = 1f / (2f * Mathf.PI * cutoffHz);
            return 1f / (1f + tau / dt);
        }

        private static Vector3 Divide(Vector3 numerator, Vector3 denominator)
        {
            return new Vector3(
                denominator.x > 1e-8f ? numerator.x / denominator.x : 0f,
                denominator.y > 1e-8f ? numerator.y / denominator.y : 0f,
                denominator.z > 1e-8f ? numerator.z / denominator.z : 0f);
        }

        private static Vector3 SquareRoot(Vector3 value)
        {
            return new Vector3(
                Mathf.Sqrt(Mathf.Max(0f, value.x)),
                Mathf.Sqrt(Mathf.Max(0f, value.y)),
                Mathf.Sqrt(Mathf.Max(0f, value.z)));
        }

        private static Vector3 Multiply(Vector3 left, Vector3 right)
        {
            return new Vector3(
                left.x * right.x,
                left.y * right.y,
                left.z * right.z);
        }

        private void ClearFilterState()
        {
            m_FilteredLinearVelocity = Vector3.zero;
            m_FilteredPosition = Vector3.zero;
            m_FilterPositionCovariance = Vector3.zero;
            m_FilterPositionVelocityCovariance = Vector3.zero;
            m_FilterVelocityCovariance = Vector3.zero;
            m_HasFilterState = false;
            m_FilterMotionActive = false;
            m_FilterMotionEnterSampleCount = 0;
            m_FilterMotionExitSampleCount = 0;
            m_FilterInnovationSigma = 0f;
            m_FilterInnovationMeters = 0f;
            m_KalmanPositionGain = Vector3.zero;
            m_KalmanVelocityGain = Vector3.zero;
            m_OneEuroPreviousRawAngularVelocity = Vector3.zero;
            m_OneEuroFilteredAngularVelocity = Vector3.zero;
            m_OneEuroAngularVelocityDerivative = Vector3.zero;
            m_HasOneEuroState = false;
        }

        private float ActiveFilterProcessNoiseMetersPerSecondSquared
        {
            get
            {
                float configured =
                    EffectiveKalmanProcessNoise;
                return m_FilterMotionActive
                    ? configured
                    : configured
                      * k_FilterStationaryProcessNoiseRatio;
            }
        }

        private void UpdateFilterMotionState(float innovationSigma)
        {
            if (m_FilterMotionActive)
            {
                if (innovationSigma
                    <= k_FilterMotionExitInnovationSigma)
                {
                    m_FilterMotionExitSampleCount++;
                }
                else
                {
                    m_FilterMotionExitSampleCount = 0;
                }

                if (m_FilterMotionExitSampleCount
                    >= k_FilterMotionSamplesToExit)
                {
                    m_FilterMotionActive = false;
                    m_FilterMotionExitSampleCount = 0;
                    m_FilterMotionEnterSampleCount = 0;
                }

                return;
            }

            if (innovationSigma >= k_FilterMotionEnterInnovationSigma)
            {
                m_FilterMotionEnterSampleCount++;
            }
            else
            {
                m_FilterMotionEnterSampleCount = 0;
            }

            if (m_FilterMotionEnterSampleCount
                >= k_FilterMotionSamplesToEnter)
            {
                m_FilterMotionActive = true;
                m_FilterMotionEnterSampleCount = 0;
                m_FilterMotionExitSampleCount = 0;
            }
        }

        private FilterPrediction PredictFilter(
            float dt,
            float accelerationVariance)
        {
            float q00 = accelerationVariance
                        * dt * dt * dt * dt * 0.25f;
            float q01 = accelerationVariance
                        * dt * dt * dt * 0.5f;
            float q11 = accelerationVariance * dt * dt;
            return new FilterPrediction(
                m_FilteredPosition + m_FilteredLinearVelocity * dt,
                m_FilterPositionCovariance
                + 2f * dt * m_FilterPositionVelocityCovariance
                + dt * dt * m_FilterVelocityCovariance
                + Vector3.one * q00,
                m_FilterPositionVelocityCovariance
                + dt * m_FilterVelocityCovariance
                + Vector3.one * q01,
                m_FilterVelocityCovariance
                + Vector3.one * q11);
        }

        private readonly struct FilterPrediction
        {
            internal FilterPrediction(
                Vector3 position,
                Vector3 positionCovariance,
                Vector3 positionVelocityCovariance,
                Vector3 velocityCovariance)
            {
                Position = position;
                PositionCovariance = positionCovariance;
                PositionVelocityCovariance =
                    positionVelocityCovariance;
                VelocityCovariance = velocityCovariance;
            }

            internal Vector3 Position { get; }

            internal Vector3 PositionCovariance { get; }

            internal Vector3 PositionVelocityCovariance { get; }

            internal Vector3 VelocityCovariance { get; }
        }

        private void UpdateVelocities(
            Pose previousObservation,
            Pose currentObservation,
            float intervalSeconds)
        {
            if (intervalSeconds < m_Settings.MinObservationIntervalSeconds
                || intervalSeconds
                > m_Settings.MaxObservationIntervalSeconds)
            {
                m_LinearVelocity = Vector3.zero;
                m_AngularVelocityRadians = Vector3.zero;
                ClearAccelerationState();
                m_PredictionAvailable = false;
                return;
            }

            Vector3 rawLinearVelocity =
                (currentObservation.position - previousObservation.position)
                / intervalSeconds;
            rawLinearVelocity = ClampMagnitude(
                rawLinearVelocity,
                m_Settings.MaxLinearSpeedMetersPerSecond);
            UpdateAcceleration(
                rawLinearVelocity,
                intervalSeconds);
            if (rawLinearVelocity.magnitude
                < m_Settings.StationaryLinearSpeedThreshold)
            {
                m_LinearVelocity = Vector3.zero;
            }
            else
            {
                if (Vector3.Dot(
                        m_LinearVelocity,
                        rawLinearVelocity) < 0f)
                {
                    m_LinearVelocity = Vector3.zero;
                }

                float linearAlpha = ResponseAlpha(
                    m_Settings.LinearVelocityResponseHz,
                    intervalSeconds);
                m_LinearVelocity = Vector3.Lerp(
                    m_LinearVelocity,
                    rawLinearVelocity,
                    linearAlpha);
            }

            Vector3 rawAngularVelocity =
                QuaternionDeltaToAngularVelocity(
                    previousObservation.rotation,
                    currentObservation.rotation,
                    intervalSeconds);
            rawAngularVelocity = ClampMagnitude(
                rawAngularVelocity,
                m_Settings.MaxAngularSpeedDegreesPerSecond
                * Mathf.Deg2Rad);
            if (rawAngularVelocity.magnitude
                < m_Settings.StationaryAngularSpeedDegreesThreshold
                  * Mathf.Deg2Rad)
            {
                m_AngularVelocityRadians = Vector3.zero;
            }
            else
            {
                if (Vector3.Dot(
                        m_AngularVelocityRadians,
                        rawAngularVelocity) < 0f)
                {
                    m_AngularVelocityRadians = Vector3.zero;
                }

                float angularAlpha = ResponseAlpha(
                    m_Settings.AngularVelocityResponseHz,
                    intervalSeconds);
                m_AngularVelocityRadians = Vector3.Lerp(
                    m_AngularVelocityRadians,
                    rawAngularVelocity,
                    angularAlpha);
            }

            m_PredictionAvailable =
                m_LinearVelocity.sqrMagnitude > 0f
                || m_AngularVelocityRadians.sqrMagnitude > 0f;
        }

        private void UpdateAcceleration(
            Vector3 rawLinearVelocity,
            float intervalSeconds)
        {
            if (m_Settings.LinearPredictionModel
                != LinearPredictionModel
                    .ConstrainedAccelerationExperimental)
            {
                ClearAccelerationState();
                return;
            }

            float speed = rawLinearVelocity.magnitude;
            if (speed < m_Settings.StationaryLinearSpeedThreshold)
            {
                ClearAccelerationEstimate(
                    AccelerationMotionState.Stationary,
                    AccelerationClampReason.Stationary);
                return;
            }

            if (!m_HasPreviousRawLinearVelocity)
            {
                m_PreviousRawLinearVelocity = rawLinearVelocity;
                m_PreviousVelocityIntervalSeconds = intervalSeconds;
                m_HasPreviousRawLinearVelocity = true;
                m_AccelerationState =
                    AccelerationMotionState.WarmingUp;
                m_AccelerationClampReason =
                    AccelerationClampReason.WarmingUp;
                return;
            }

            float previousSpeed =
                m_PreviousRawLinearVelocity.magnitude;
            float directionConsistency = previousSpeed > 1e-6f
                ? Vector3.Dot(
                    m_PreviousRawLinearVelocity / previousSpeed,
                    rawLinearVelocity / speed)
                : 1f;
            bool reversal = previousSpeed
                                >= m_Settings
                                    .StationaryLinearSpeedThreshold
                            && Vector3.Dot(
                                m_PreviousRawLinearVelocity,
                                rawLinearVelocity) < 0f;
            if (reversal)
            {
                m_PreviousRawLinearVelocity = rawLinearVelocity;
                m_PreviousVelocityIntervalSeconds = intervalSeconds;
                ClearAccelerationEstimate(
                    AccelerationMotionState.ReversalGuard,
                    AccelerationClampReason.Reversal,
                    keepPreviousVelocity: true);
                return;
            }

            if (directionConsistency
                < m_Settings.AccelerationDirectionConsistencyCosine)
            {
                m_PreviousRawLinearVelocity = rawLinearVelocity;
                m_PreviousVelocityIntervalSeconds = intervalSeconds;
                ClearAccelerationEstimate(
                    AccelerationMotionState.WarmingUp,
                    AccelerationClampReason.DirectionUnstable,
                    keepPreviousVelocity: true);
                return;
            }

            float accelerationDt = 0.5f
                * (m_PreviousVelocityIntervalSeconds + intervalSeconds);
            Vector3 rawAcceleration = accelerationDt > 1e-6f
                ? (rawLinearVelocity - m_PreviousRawLinearVelocity)
                  / accelerationDt
                : Vector3.zero;
            Vector3 direction = rawLinearVelocity / speed;
            float rawLongitudinal =
                Vector3.Dot(rawAcceleration, direction);
            float accelerationLimit =
                m_Settings
                    .MaxLinearAccelerationMetersPerSecondSquared;
            float clampedLongitudinal = Mathf.Clamp(
                rawLongitudinal,
                -accelerationLimit,
                accelerationLimit);
            Vector3 targetAcceleration =
                direction * clampedLongitudinal;
            float alpha = ResponseAlpha(
                m_Settings.AccelerationResponseHz,
                accelerationDt);
            m_LinearAcceleration = Vector3.Lerp(
                m_LinearAcceleration,
                targetAcceleration,
                alpha);
            m_LongitudinalAcceleration =
                Vector3.Dot(m_LinearAcceleration, direction);
            m_PreviousRawLinearVelocity = rawLinearVelocity;
            m_PreviousVelocityIntervalSeconds = intervalSeconds;
            m_HasPreviousRawLinearVelocity = true;

            float deadZone =
                m_Settings
                    .AccelerationDeadZoneMetersPerSecondSquared;
            if (Mathf.Abs(m_LongitudinalAcceleration) < deadZone)
            {
                m_LinearAcceleration = Vector3.zero;
                m_LongitudinalAcceleration = 0f;
                m_AccelerationStableSampleCount = 0;
                m_AccelerationConfidence = 0f;
                m_AccelerationState = AccelerationMotionState.Cruising;
                m_AccelerationClampReason =
                    AccelerationClampReason.DeadZone;
                return;
            }

            m_AccelerationStableSampleCount = Mathf.Min(
                m_Settings.AccelerationSamplesForFullConfidence,
                m_AccelerationStableSampleCount + 1);
            m_AccelerationConfidence =
                (float)m_AccelerationStableSampleCount
                / m_Settings.AccelerationSamplesForFullConfidence;
            m_AccelerationState = m_LongitudinalAcceleration > 0f
                ? AccelerationMotionState.Accelerating
                : AccelerationMotionState.Braking;
            m_AccelerationClampReason =
                Mathf.Abs(rawLongitudinal) > accelerationLimit
                    ? AccelerationClampReason.AccelerationLimit
                    : AccelerationClampReason.None;
        }

        private Vector3 ComputeAccelerationContribution(float horizon)
        {
            m_AccelerationClampReason =
                AccelerationClampReason.None;
            if (m_Settings.LinearPredictionModel
                != LinearPredictionModel
                    .ConstrainedAccelerationExperimental)
            {
                m_AccelerationClampReason =
                    AccelerationClampReason.Disabled;
                return Vector3.zero;
            }

            if (m_AccelerationState
                == AccelerationMotionState.WarmingUp)
            {
                m_AccelerationClampReason =
                    AccelerationClampReason.WarmingUp;
                return Vector3.zero;
            }

            if (m_AccelerationState
                    == AccelerationMotionState.Stationary
                || m_AccelerationState
                    == AccelerationMotionState.ReversalGuard)
            {
                m_AccelerationClampReason =
                    m_AccelerationState
                    == AccelerationMotionState.Stationary
                        ? AccelerationClampReason.Stationary
                        : AccelerationClampReason.Reversal;
                return Vector3.zero;
            }

            float accelerationHorizon = Mathf.Min(
                horizon,
                m_Settings.MaxAccelerationHorizonSeconds);
            float speed = m_LinearVelocity.magnitude;
            if (accelerationHorizon <= 0f
                || speed <= 1e-6f
                || Mathf.Abs(m_LongitudinalAcceleration)
                < m_Settings
                    .AccelerationDeadZoneMetersPerSecondSquared)
            {
                m_AccelerationClampReason =
                    AccelerationClampReason.DeadZone;
                return Vector3.zero;
            }

            Vector3 direction = m_LinearVelocity / speed;
            Vector3 contribution;
            if (m_LongitudinalAcceleration < 0f)
            {
                float stopTime =
                    speed / -m_LongitudinalAcceleration;
                float effectiveTime = Mathf.Min(
                    accelerationHorizon,
                    stopTime);
                float brakingDistance =
                    speed * effectiveTime
                    + 0.5f
                    * m_LongitudinalAcceleration
                    * effectiveTime
                    * effectiveTime;
                contribution =
                    direction
                    * (brakingDistance
                       - speed * accelerationHorizon);
                if (effectiveTime < accelerationHorizon)
                {
                    m_AccelerationClampReason =
                        AccelerationClampReason.BrakingStop;
                }
            }
            else
            {
                contribution =
                    0.5f
                    * m_LinearAcceleration
                    * accelerationHorizon
                    * accelerationHorizon
                    * m_AccelerationConfidence;
            }

            float fullConfidenceSampleCount = Mathf.Max(
                1,
                m_Settings.AccelerationSamplesForFullConfidence);
            float confidenceProgress =
                fullConfidenceSampleCount <= 1f
                    ? 1f
                    : Mathf.Clamp01(
                        (m_AccelerationStableSampleCount - 1f)
                        / (fullConfidenceSampleCount - 1f));
            float confidenceLimit = Mathf.Lerp(
                m_Settings.FirstAccelerationContributionMeters,
                m_Settings.MaxAccelerationContributionMeters,
                confidenceProgress);
            float velocityDistance =
                speed * accelerationHorizon;
            float ratioLimit = Mathf.Max(
                m_Settings.FirstAccelerationContributionMeters,
                velocityDistance
                * m_Settings
                    .MaxAccelerationContributionVelocityRatio);
            float contributionLimit = Mathf.Min(
                m_Settings.MaxAccelerationContributionMeters,
                confidenceLimit,
                ratioLimit);
            if (contribution.magnitude > contributionLimit
                && contributionLimit >= 0f)
            {
                contribution = contribution.normalized
                               * contributionLimit;
                m_AccelerationClampReason =
                    contributionLimit
                    == m_Settings
                        .MaxAccelerationContributionMeters
                        ? AccelerationClampReason
                            .AbsoluteContributionLimit
                        : contributionLimit == confidenceLimit
                            ? AccelerationClampReason.StartupLimit
                            : AccelerationClampReason
                                .VelocityRatioLimit;
            }

            return contribution;
        }

        private void ClearAccelerationState()
        {
            m_PreviousRawLinearVelocity = Vector3.zero;
            m_PreviousVelocityIntervalSeconds = 0f;
            m_HasPreviousRawLinearVelocity = false;
            ClearAccelerationEstimate(
                m_Settings.LinearPredictionModel
                == LinearPredictionModel
                    .ConstrainedAccelerationExperimental
                    ? AccelerationMotionState.WarmingUp
                    : AccelerationMotionState.Disabled,
                m_Settings.LinearPredictionModel
                == LinearPredictionModel
                    .ConstrainedAccelerationExperimental
                    ? AccelerationClampReason.WarmingUp
                    : AccelerationClampReason.Disabled);
            m_LastNextObservationResidualMeters = 0f;
        }

        private void ClearAccelerationEstimate(
            AccelerationMotionState state,
            AccelerationClampReason clampReason,
            bool keepPreviousVelocity = false)
        {
            m_LinearAcceleration = Vector3.zero;
            m_LongitudinalAcceleration = 0f;
            m_AccelerationStableSampleCount = 0;
            m_AccelerationConfidence = 0f;
            m_AccelerationContribution = Vector3.zero;
            m_AccelerationState = state;
            m_AccelerationClampReason = clampReason;
            if (!keepPreviousVelocity)
            {
                m_PreviousRawLinearVelocity = Vector3.zero;
                m_PreviousVelocityIntervalSeconds = 0f;
                m_HasPreviousRawLinearVelocity = false;
            }
        }

        private static Vector3 QuaternionDeltaToAngularVelocity(
            Quaternion previous,
            Quaternion current,
            float dtSeconds)
        {
            if (Quaternion.Dot(previous, current) < 0f)
            {
                current = new Quaternion(
                    -current.x,
                    -current.y,
                    -current.z,
                    -current.w);
            }

            Quaternion delta =
                current * Quaternion.Inverse(previous);
            delta = Normalize(delta);
            if (delta.w < 0f)
            {
                delta = new Quaternion(
                    -delta.x,
                    -delta.y,
                    -delta.z,
                    -delta.w);
            }

            float halfAngle = Mathf.Acos(Mathf.Clamp(delta.w, -1f, 1f));
            float sinHalfAngle = Mathf.Sin(halfAngle);
            if (sinHalfAngle < 1e-6f || halfAngle < 1e-6f)
            {
                return Vector3.zero;
            }

            Vector3 axis = new Vector3(delta.x, delta.y, delta.z)
                           / sinHalfAngle;
            return axis * (2f * halfAngle / dtSeconds);
        }

        private static Quaternion IntegrateAngularVelocity(
            Vector3 radiansPerSecond,
            float horizonSeconds)
        {
            float angleRadians =
                radiansPerSecond.magnitude * horizonSeconds;
            if (angleRadians < 1e-7f)
            {
                return Quaternion.identity;
            }

            Vector3 axis = radiansPerSecond.normalized;
            return Quaternion.AngleAxis(
                angleRadians * Mathf.Rad2Deg,
                axis);
        }

        private static Vector3 ClampMagnitude(
            Vector3 value,
            float maxMagnitude)
        {
            float magnitude = value.magnitude;
            return magnitude > maxMagnitude && magnitude > 1e-6f
                ? value * (maxMagnitude / magnitude)
                : value;
        }

        private static float ResponseAlpha(float responseHz, float dt)
        {
            if (responseHz <= 0f)
            {
                return 1f;
            }

            return 1f - Mathf.Exp(-2f * Mathf.PI * responseHz * dt);
        }

        private static Quaternion Normalize(Quaternion value)
        {
            float magnitude = Mathf.Sqrt(
                value.x * value.x
                + value.y * value.y
                + value.z * value.z
                + value.w * value.w);
            if (magnitude < 1e-6f)
            {
                return Quaternion.identity;
            }

            float inverse = 1f / magnitude;
            return new Quaternion(
                value.x * inverse,
                value.y * inverse,
                value.z * inverse,
                value.w * inverse);
        }

        private void SetCorrection(
            Pose displayedPose,
            Pose basePose,
            double localTimeSeconds)
        {
            m_PositionCorrection =
                displayedPose.position - basePose.position;
            if (m_Settings.LinearPredictionModel
                    == LinearPredictionModel
                        .ConstrainedAccelerationExperimental
                && (m_AccelerationState
                        == AccelerationMotionState.Stationary
                    || m_AccelerationState
                        == AccelerationMotionState.ReversalGuard))
            {
                m_PositionCorrection = ClampMagnitude(
                    m_PositionCorrection,
                    m_Settings.StopReversalCorrectionCapMeters);
            }
            m_RotationCorrection = Normalize(
                displayedPose.rotation
                * Quaternion.Inverse(basePose.rotation));
            m_CorrectionStartTimeSeconds = localTimeSeconds;
            m_HasCorrection =
                m_PositionCorrection.sqrMagnitude > 1e-12f
                || Quaternion.Angle(
                    Quaternion.identity,
                    m_RotationCorrection) > 1e-4f;
        }

        private void ApplyCorrection(
            ref Pose pose,
            double localTimeSeconds)
        {
            if (!m_HasCorrection)
            {
                return;
            }

            float elapsed = Mathf.Max(
                0f,
                (float)(localTimeSeconds
                        - m_CorrectionStartTimeSeconds));
            float positionWeight = DecayWeight(
                elapsed,
                PositionCorrectionTau(localTimeSeconds));
            float rotationWeight = DecayWeight(
                elapsed,
                RotationCorrectionTau(localTimeSeconds));
            pose.position += m_PositionCorrection * positionWeight;
            pose.rotation = Quaternion.Slerp(
                                Quaternion.identity,
                                m_RotationCorrection,
                                rotationWeight)
                            * pose.rotation;
        }

        private bool HasActiveCorrection(double localTimeSeconds)
        {
            float elapsed = Mathf.Max(
                0f,
                (float)(localTimeSeconds
                        - m_CorrectionStartTimeSeconds));
            return DecayWeight(
                       elapsed,
                       PositionCorrectionTau(localTimeSeconds)) > 1e-3f
                   || DecayWeight(
                       elapsed,
                       RotationCorrectionTau(localTimeSeconds)) > 1e-3f;
        }

        private float PositionCorrectionTau(double localTimeSeconds)
        {
            float configuredTau =
                EffectivePositionCorrectionTauSeconds;
            if (m_Settings.LinearPredictionModel
                != LinearPredictionModel
                    .ConstrainedAccelerationExperimental)
            {
                return ApplyReacquisitionCorrectionTau(
                    configuredTau,
                    localTimeSeconds);
            }

            if (m_AccelerationState
                == AccelerationMotionState.Braking)
            {
                configuredTau =
                    m_Settings.BrakingCorrectionTauSeconds;
            }
            else if (m_AccelerationState
                         == AccelerationMotionState.Stationary
                     || m_AccelerationState
                         == AccelerationMotionState.ReversalGuard)
            {
                configuredTau =
                    m_Settings.StopCorrectionTauSeconds;
            }

            return ApplyReacquisitionCorrectionTau(
                configuredTau,
                localTimeSeconds);
        }

        private float ApplyReacquisitionCorrectionTau(
            float configuredTau,
            double localTimeSeconds)
        {
            if (configuredTau <= 0f
                || localTimeSeconds
                >= m_ReacquisitionCorrectionEndTimeSeconds)
            {
                return configuredTau;
            }

            if (m_AdaptiveMovingResponseActive)
            {
                return Mathf.Max(
                    configuredTau,
                    k_AdaptiveMovingReacquisitionTauSeconds);
            }

            return Mathf.Max(
                configuredTau,
                Mathf.Max(
                    k_ReacquisitionCorrectionMinTauSeconds,
                    configuredTau
                    * k_ReacquisitionCorrectionTauMultiplier));
        }

        private float RotationCorrectionTau(double localTimeSeconds)
        {
            return ApplyReacquisitionCorrectionTau(
                EffectiveRotationCorrectionTauSeconds,
                localTimeSeconds);
        }

        private float EffectiveMaxPredictionHorizonSeconds =>
            m_AdaptiveMovingResponseActive
                ? Mathf.Max(
                    m_Settings.MaxPredictionHorizonSeconds,
                    k_AdaptiveMovingMaxHorizonSeconds)
                : m_Settings.MaxPredictionHorizonSeconds;

        private float EffectiveHardMaxPredictionHorizonSeconds =>
            m_AdaptiveMovingResponseActive
                ? Mathf.Max(
                    m_Settings.HardMaxPredictionHorizonSeconds,
                    k_AdaptiveMovingHardHorizonSeconds)
                : m_Settings.HardMaxPredictionHorizonSeconds;

        private float EffectiveMaxLinearSpeed =>
            m_AdaptiveMovingResponseActive
                ? Mathf.Max(
                    m_Settings.MaxLinearSpeedMetersPerSecond,
                    k_AdaptiveMovingMaxLinearSpeed)
                : m_Settings.MaxLinearSpeedMetersPerSecond;

        private float EffectiveMaxAngularSpeedDegrees =>
            m_AdaptiveMovingResponseActive
                ? Mathf.Max(
                    m_Settings.MaxAngularSpeedDegreesPerSecond,
                    k_AdaptiveMovingMaxAngularSpeedDegrees)
                : m_Settings.MaxAngularSpeedDegreesPerSecond;

        private float EffectivePositionCorrectionTauSeconds =>
            m_AdaptiveMovingResponseActive
                ? Mathf.Min(
                    m_Settings.PositionCorrectionTauSeconds,
                    k_AdaptiveMovingCorrectionTauSeconds)
                : m_Settings.PositionCorrectionTauSeconds;

        private float EffectiveRotationCorrectionTauSeconds =>
            m_AdaptiveMovingResponseActive
                ? Mathf.Min(
                    m_Settings.RotationCorrectionTauSeconds,
                    k_AdaptiveMovingCorrectionTauSeconds)
                : m_Settings.RotationCorrectionTauSeconds;

        private float EffectiveKalmanProcessNoise =>
            m_AdaptiveMovingResponseActive
                ? Mathf.Max(
                    m_Settings.KalmanProcessNoiseMetersPerSecondSquared,
                    k_AdaptiveMovingProcessNoise)
                : m_Settings.KalmanProcessNoiseMetersPerSecondSquared;

        private float EffectiveKalmanPositionNoiseMeters =>
            m_AdaptiveMovingResponseActive
                ? Mathf.Min(
                    m_Settings.KalmanPositionNoiseMeters,
                    k_AdaptiveMovingPositionNoiseMeters)
                : m_Settings.KalmanPositionNoiseMeters;

        private float EffectiveKalmanVelocityNoiseMetersPerSecond =>
            m_AdaptiveMovingResponseActive
                ? Mathf.Max(
                    m_Settings.KalmanVelocityNoiseMetersPerSecond,
                    k_AdaptiveMovingVelocityNoiseMetersPerSecond)
                : m_Settings.KalmanVelocityNoiseMetersPerSecond;

        private float EffectiveOneEuroMinCutoffHz =>
            m_AdaptiveMovingResponseActive
                ? Mathf.Max(
                    m_Settings.OneEuroMinCutoffHz,
                    k_AdaptiveMovingOneEuroMinCutoffHz)
                : m_Settings.OneEuroMinCutoffHz;

        private float EffectiveOneEuroBeta =>
            m_AdaptiveMovingResponseActive
                ? Mathf.Max(
                    m_Settings.OneEuroBeta,
                    k_AdaptiveMovingOneEuroBeta)
                : m_Settings.OneEuroBeta;

        private void UpdateAdaptiveMovingResponse(
            Pose previousObservation,
            Pose currentObservation,
            float intervalSeconds)
        {
            if (!m_Settings.EnableAdaptiveMovingResponse
                || intervalSeconds <= 1e-6f
                || intervalSeconds > 0.25f)
            {
                return;
            }

            Vector3 rawVelocity =
                (currentObservation.position
                 - previousObservation.position)
                / intervalSeconds;
            float speed = rawVelocity.magnitude;
            float directionConsistency =
                m_HasAdaptivePreviousRawVelocity
                && speed > 1e-6f
                && m_AdaptivePreviousRawVelocity.sqrMagnitude > 1e-12f
                    ? Vector3.Dot(
                        rawVelocity.normalized,
                        m_AdaptivePreviousRawVelocity.normalized)
                    : 1f;
            bool reversal = m_HasAdaptivePreviousRawVelocity
                            && Vector3.Dot(
                                rawVelocity,
                                m_AdaptivePreviousRawVelocity) < 0f;

            if (m_AdaptiveMovingResponseActive)
            {
                if (reversal)
                {
                    m_AdaptiveMovingReversalSampleCount++;
                    m_AdaptiveReversalVelocity = rawVelocity;
                    if (m_AdaptiveMovingReversalSampleCount
                        >= k_AdaptiveMovingReversalExitSamples)
                    {
                        m_AdaptiveMovingResponseActive = false;
                        m_AdaptiveMovingEnterSampleCount = 0;
                        m_AdaptiveMovingExitSampleCount = 0;
                        m_AdaptiveMovingReversalSampleCount = 0;
                        m_AdaptiveReversalVelocity = Vector3.zero;
                    }
                }
                else if (m_AdaptiveMovingReversalSampleCount > 0
                         && speed >= k_AdaptiveMovingEnterSpeed
                         && Vector3.Dot(
                             rawVelocity,
                             m_AdaptiveReversalVelocity) > 0f)
                {
                    m_AdaptiveMovingReversalSampleCount++;
                    m_AdaptiveReversalVelocity = rawVelocity;
                    if (m_AdaptiveMovingReversalSampleCount
                        >= k_AdaptiveMovingReversalExitSamples)
                    {
                        m_AdaptiveMovingResponseActive = false;
                        m_AdaptiveMovingEnterSampleCount = 0;
                        m_AdaptiveMovingExitSampleCount = 0;
                        m_AdaptiveMovingReversalSampleCount = 0;
                        m_AdaptiveReversalVelocity = Vector3.zero;
                    }
                }
                else if (speed <= k_AdaptiveMovingExitSpeed)
                {
                    m_AdaptiveMovingReversalSampleCount = 0;
                    m_AdaptiveReversalVelocity = Vector3.zero;
                    m_AdaptiveMovingExitSampleCount++;
                    if (m_AdaptiveMovingExitSampleCount
                        >= k_AdaptiveMovingExitSamples)
                    {
                        m_AdaptiveMovingResponseActive = false;
                        m_AdaptiveMovingEnterSampleCount = 0;
                        m_AdaptiveMovingExitSampleCount = 0;
                        m_AdaptiveMovingReversalSampleCount = 0;
                        m_AdaptiveReversalVelocity = Vector3.zero;
                    }
                }
                else
                {
                    m_AdaptiveMovingExitSampleCount = 0;
                    m_AdaptiveMovingReversalSampleCount = 0;
                    m_AdaptiveReversalVelocity = Vector3.zero;
                }
            }
            else if (m_HasAdaptivePreviousRawVelocity
                     && speed >= k_AdaptiveMovingEnterSpeed
                     && directionConsistency
                     >= k_AdaptiveMovingDirectionCosine)
            {
                m_AdaptiveMovingEnterSampleCount++;
                if (m_AdaptiveMovingEnterSampleCount
                    >= k_AdaptiveMovingEnterSamples)
                {
                    m_AdaptiveMovingResponseActive = true;
                    m_AdaptiveMovingEnterSampleCount = 0;
                    m_AdaptiveMovingExitSampleCount = 0;
                    m_AdaptiveMovingReversalSampleCount = 0;
                    m_AdaptiveReversalVelocity = Vector3.zero;
                }
            }
            else
            {
                m_AdaptiveMovingEnterSampleCount = 0;
            }

            m_AdaptivePreviousRawVelocity = rawVelocity;
            m_HasAdaptivePreviousRawVelocity = true;
        }

        private void ClearAdaptiveMovingResponse()
        {
            m_AdaptiveMovingResponseActive = false;
            m_AdaptiveMovingEnterSampleCount = 0;
            m_AdaptiveMovingExitSampleCount = 0;
            m_AdaptiveMovingReversalSampleCount = 0;
            m_AdaptiveReversalVelocity = Vector3.zero;
            m_AdaptivePreviousRawVelocity = Vector3.zero;
            m_HasAdaptivePreviousRawVelocity = false;
        }

        private void RebaseFilteredObservationWithCorrection(
            Pose displayedPose,
            Pose locatedPose,
            long entityTimestampNs,
            double localArrivalTimeSeconds)
        {
            ClearFilterState();
            ClearAccelerationState();
            m_LinearVelocity = Vector3.zero;
            m_AngularVelocityRadians = Vector3.zero;
            m_PredictionAvailable = false;
            m_CurrentLocatedPose = locatedPose;
            m_LatestObservationPose = locatedPose;
            m_LatestEntityTimestampNs = entityTimestampNs;
            m_LatestObservationArrivalTimeSeconds =
                localArrivalTimeSeconds;
            m_AcceptedObservationCount++;
            SetCorrection(
                displayedPose,
                locatedPose,
                localArrivalTimeSeconds);
            m_ReacquisitionCorrectionEndTimeSeconds =
                localArrivalTimeSeconds
                + k_ReacquisitionCorrectionDurationSeconds;
        }

        private void ClearCorrection()
        {
            m_PositionCorrection = Vector3.zero;
            m_RotationCorrection = Quaternion.identity;
            m_CorrectionStartTimeSeconds = 0.0;
            m_ReacquisitionCorrectionEndTimeSeconds = 0.0;
            m_HasCorrection = false;
        }

        private static float DecayWeight(float elapsed, float tau)
        {
            return tau <= 0f
                ? 0f
                : Mathf.Exp(-elapsed / tau);
        }

        private void ResetToObservation(
            Pose locatedPose,
            long entityTimestampNs,
            double localArrivalTimeSeconds)
        {
            m_CurrentLocatedPose = locatedPose;
            m_AcceptedObservationCount = 0;
            InitializeObservation(
                entityTimestampNs,
                localArrivalTimeSeconds);
        }

        private static bool IsFinite(Pose pose)
        {
            return IsFinite(pose.position.x)
                   && IsFinite(pose.position.y)
                   && IsFinite(pose.position.z)
                   && IsFinite(pose.rotation.x)
                   && IsFinite(pose.rotation.y)
                   && IsFinite(pose.rotation.z)
                   && IsFinite(pose.rotation.w);
        }

        private static bool IsFinite(float value)
        {
            return !float.IsNaN(value) && !float.IsInfinity(value);
        }
    }
}
