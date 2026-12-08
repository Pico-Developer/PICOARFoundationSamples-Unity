using NUnit.Framework;
using UnityEngine;

namespace ImageTrackingSmoothing.Tests
{
    public sealed class TimestampedPosePredictorMotionTests
    {
        private const long k_Time0 = 100000000L;
        private const long k_Time1 = 133333333L;
        private const long k_Time2 = 166666666L;
        private const double k_Arrival0 = 1.0;
        private const double k_Arrival1 = 1.033333333;
        private const double k_Arrival2 = 1.066666666;

        [Test]
        public void DefaultSettings_KeepVelocityOnlyPredictionModel()
        {
            PosePredictionSettings settings = PosePredictionSettings.Default;

            Assert.That(
                settings.LinearPredictionModel,
                Is.EqualTo(LinearPredictionModel.VelocityOnly));
        }

        [Test]
        public void FilteredSettings_UseTimestampedConstantVelocityDefaults()
        {
            PosePredictionSettings settings =
                PosePredictionSettings.ExperimentalFiltered;

            Assert.That(
                settings.LinearPredictionModel,
                Is.EqualTo(
                    LinearPredictionModel.FilteredExperimental));
            Assert.That(settings.KalmanPositionNoiseMeters, Is.GreaterThan(0f));
            Assert.That(
                settings.KalmanVelocityNoiseMetersPerSecond,
                Is.GreaterThan(0f));
            Assert.That(
                settings.KalmanProcessNoiseMetersPerSecondSquared,
                Is.GreaterThan(0f));
            Assert.That(settings.OneEuroMinCutoffHz, Is.GreaterThan(0f));
            Assert.That(settings.OneEuroBeta, Is.GreaterThan(0f));
            Assert.That(
                settings.OneEuroDerivativeCutoffHz,
                Is.GreaterThan(0f));
        }

        [Test]
        public void
            StabilityFirstSettings_TradePredictionRangeForLowerBandwidth()
        {
            PosePredictionSettings standard =
                PosePredictionSettings.ExperimentalFiltered;
            PosePredictionSettings stable =
                PosePredictionSettings.StabilityFirstFiltered;

            Assert.That(
                stable.LinearPredictionModel,
                Is.EqualTo(LinearPredictionModel.FilteredExperimental));
            Assert.That(
                stable.MaxPredictionHorizonSeconds,
                Is.LessThan(standard.MaxPredictionHorizonSeconds));
            Assert.That(
                stable.MaxLinearSpeedMetersPerSecond,
                Is.LessThan(standard.MaxLinearSpeedMetersPerSecond));
            Assert.That(
                stable.KalmanProcessNoiseMetersPerSecondSquared,
                Is.LessThan(
                    standard.KalmanProcessNoiseMetersPerSecondSquared));
            Assert.That(
                stable.KalmanPositionNoiseMeters,
                Is.GreaterThan(standard.KalmanPositionNoiseMeters));
            Assert.That(
                stable.OneEuroBeta,
                Is.LessThan(standard.OneEuroBeta));
            Assert.That(
                stable.PositionCorrectionTauSeconds,
                Is.GreaterThan(standard.PositionCorrectionTauSeconds));
        }

        [Test]
        public void
            StaticStabilitySettings_DisableTargetMotionExtrapolation()
        {
            PosePredictionSettings moving =
                PosePredictionSettings.StabilityFirstFiltered;
            PosePredictionSettings fixedImage =
                PosePredictionSettings.StaticStabilityFiltered;

            Assert.That(
                fixedImage.LinearPredictionModel,
                Is.EqualTo(LinearPredictionModel.FilteredExperimental));
            Assert.That(fixedImage.MaxPredictionHorizonSeconds, Is.Zero);
            Assert.That(fixedImage.HardMaxPredictionHorizonSeconds, Is.Zero);
            Assert.That(
                fixedImage.KalmanProcessNoiseMetersPerSecondSquared,
                Is.LessThan(
                    moving.KalmanProcessNoiseMetersPerSecondSquared));
            Assert.That(
                fixedImage.KalmanPositionNoiseMeters,
                Is.GreaterThan(moving.KalmanPositionNoiseMeters));
            Assert.That(
                fixedImage.OneEuroBeta,
                Is.LessThan(moving.OneEuroBeta));
            Assert.That(
                fixedImage.PositionCorrectionTauSeconds,
                Is.GreaterThan(moving.PositionCorrectionTauSeconds));
        }

        [Test]
        public void
            StaticAdaptiveResponse_EntersAfterSustainedDirectionalMotion()
        {
            PosePredictionSettings settings =
                PosePredictionSettings.StaticStabilityFiltered;
            var predictor = new TimestampedPosePredictor(settings);
            const long intervalNs = 33333333L;
            const float stepMeters = 0.02f;
            const int observationCount = 6;
            for (int index = 0; index < observationCount; index++)
            {
                predictor.SubmitLocatedPose(
                    new Pose(
                        new Vector3(stepMeters * index, 0f, 0f),
                        Quaternion.identity),
                    k_Time0 + intervalNs * index,
                    k_Arrival0 + index / 30.0);
            }

            PosePredictionResult result = predictor.Evaluate(
                k_Arrival0
                + (observationCount - 1) / 30.0
                + 1.0 / 60.0);

            Assert.That(
                predictor.Diagnostics.AdaptiveMovingResponseActive,
                Is.True);
            Assert.That(
                result.PredictionHorizonSeconds,
                Is.EqualTo(1f / 60f).Within(1e-5f));
            Assert.That(
                predictor.Diagnostics
                    .ActiveProcessNoiseMetersPerSecondSquared,
                Is.GreaterThan(2f));
        }

        [Test]
        public void
            StaticAdaptiveResponse_AlternatingHeadLikeMotionDoesNotEnter()
        {
            PosePredictionSettings settings =
                PosePredictionSettings.StaticStabilityFiltered;
            var predictor = new TimestampedPosePredictor(settings);
            const long intervalNs = 33333333L;
            for (int index = 0; index < 12; index++)
            {
                float position = index % 2 == 0 ? -0.015f : 0.015f;
                predictor.SubmitLocatedPose(
                    new Pose(
                        new Vector3(position, 0f, 0f),
                        Quaternion.identity),
                    k_Time0 + intervalNs * index,
                    k_Arrival0 + index / 30.0);
            }

            PosePredictionResult result = predictor.Evaluate(
                k_Arrival0 + 12.0 / 30.0);

            Assert.That(
                predictor.Diagnostics.AdaptiveMovingResponseActive,
                Is.False);
            Assert.That(result.PredictionHorizonSeconds, Is.Zero);
        }

        [Test]
        public void StaticAdaptiveResponse_StopsAfterSustainedLowSpeed()
        {
            PosePredictionSettings settings =
                PosePredictionSettings.StaticStabilityFiltered;
            var predictor = new TimestampedPosePredictor(settings);
            const long intervalNs = 33333333L;
            long timestamp = k_Time0;
            double arrival = k_Arrival0;
            for (int index = 0; index < 6; index++)
            {
                predictor.SubmitLocatedPose(
                    new Pose(
                        new Vector3(0.02f * index, 0f, 0f),
                        Quaternion.identity),
                    timestamp,
                    arrival);
                timestamp += intervalNs;
                arrival += 1.0 / 30.0;
            }

            Assert.That(
                predictor.Diagnostics.AdaptiveMovingResponseActive,
                Is.True);

            for (int index = 0; index < 7; index++)
            {
                predictor.SubmitLocatedPose(
                    new Pose(
                        new Vector3(0.1f, 0f, 0f),
                        Quaternion.identity),
                    timestamp,
                    arrival);
                timestamp += intervalNs;
                arrival += 1.0 / 30.0;
            }

            Assert.That(
                predictor.Diagnostics.AdaptiveMovingResponseActive,
                Is.False);
            Assert.That(
                predictor.Evaluate(arrival).PredictionHorizonSeconds,
                Is.Zero);
        }

        [Test]
        public void
            StaticAdaptiveResponse_IgnoresOneReversalButExitsOnTwo()
        {
            PosePredictionSettings settings =
                PosePredictionSettings.StaticStabilityFiltered;
            var predictor = new TimestampedPosePredictor(settings);
            const long intervalNs = 33333333L;
            long timestamp = k_Time0;
            double arrival = k_Arrival0;
            float position = 0f;
            for (int index = 0; index < 6; index++)
            {
                predictor.SubmitLocatedPose(
                    new Pose(
                        new Vector3(position, 0f, 0f),
                        Quaternion.identity),
                    timestamp,
                    arrival);
                position += 0.02f;
                timestamp += intervalNs;
                arrival += 1.0 / 30.0;
            }

            Assert.That(
                predictor.Diagnostics.AdaptiveMovingResponseActive,
                Is.True);

            position -= 0.04f;
            predictor.SubmitLocatedPose(
                new Pose(
                    new Vector3(position, 0f, 0f),
                    Quaternion.identity),
                timestamp,
                arrival);
            Assert.That(
                predictor.Diagnostics.AdaptiveMovingResponseActive,
                Is.True);

            timestamp += intervalNs;
            arrival += 1.0 / 30.0;
            position -= 0.02f;
            predictor.SubmitLocatedPose(
                new Pose(
                    new Vector3(position, 0f, 0f),
                    Quaternion.identity),
                timestamp,
                arrival);

            Assert.That(
                predictor.Diagnostics.AdaptiveMovingResponseActive,
                Is.False);
        }

        [Test]
        public void FilteredModel_ReducesStationaryPositionNoise()
        {
            PosePredictionSettings velocitySettings = TestSettings();
            PosePredictionSettings filteredSettings =
                FilteredTestSettings();
            var velocityPredictor =
                new TimestampedPosePredictor(velocitySettings);
            var filteredPredictor =
                new TimestampedPosePredictor(filteredSettings);
            SubmitStationaryNoiseSequence(velocityPredictor);
            SubmitStationaryNoiseSequence(filteredPredictor);

            PosePredictionResult velocityResult =
                velocityPredictor.Evaluate(k_Arrival2);
            PosePredictionResult filteredResult =
                filteredPredictor.Evaluate(k_Arrival2);

            Assert.That(
                Mathf.Abs(filteredResult.Pose.position.x),
                Is.LessThan(Mathf.Abs(velocityResult.Pose.position.x)));
            Assert.That(
                filteredPredictor.Diagnostics.FilterInnovationMeters,
                Is.GreaterThan(0f));
        }

        [Test]
        public void FilteredModel_LowAmplitudeStationaryJitter_DoesNotAccumulateVelocity()
        {
            var predictor =
                new TimestampedPosePredictor(FilteredTestSettings());
            const int sampleCount = 90;
            const long observationIntervalNs = 33333333L;
            float[] jitterMeters =
            {
                0f,
                0.0015f,
                -0.0015f,
                0.001f,
                -0.001f
            };
            for (int sampleIndex = 0;
                 sampleIndex < sampleCount;
                 sampleIndex++)
            {
                SubmitPosition(
                    predictor,
                    jitterMeters[sampleIndex % jitterMeters.Length],
                    k_Time0 + observationIntervalNs * sampleIndex,
                    k_Arrival0 + sampleIndex / 30.0);
            }

            Assert.That(
                predictor.Diagnostics.FilteredLinearVelocity.magnitude,
                Is.LessThan(0.08f),
                "Sub-millimetre stationary jitter must not become a "
                + "persistent predicted velocity.");
            PosePredictionResult result =
                predictor.Evaluate(k_Arrival0 + sampleCount / 30.0
                                   + 1.0 / 90.0);
            float observedJitterAmplitude =
                Mathf.Max(
                    0.0015f,
                    Mathf.Abs(jitterMeters[1]));
            Assert.That(
                Mathf.Abs(result.Pose.position.x),
                Is.LessThan(3f * observedJitterAmplitude),
                "A stationary marker must not drift perceptibly between "
                + "30 Hz observations.");
        }

        [Test]
        public void FilteredModel_LowNoiseCruise_KeepsSteadyVelocity()
        {
            var predictor =
                new TimestampedPosePredictor(FilteredTestSettings());
            const int sampleCount = 120;
            const long observationIntervalNs = 33333333L;
            const float speedMetersPerSecond = 0.12f;
            const float noiseMeters = 0.001f;
            float maximumVelocityError = 0f;
            float minimumFilteredVelocity = float.PositiveInfinity;
            float maximumFilteredVelocity = float.NegativeInfinity;
            int minimumVelocitySampleIndex = -1;
            int maximumVelocitySampleIndex = -1;
            const int steadyStateStartIndex = 60;
            for (int sampleIndex = 0;
                 sampleIndex < sampleCount;
                 sampleIndex++)
            {
                float timeSeconds = sampleIndex / 30f;
                float alternatingNoise =
                    (sampleIndex & 1) == 0
                        ? noiseMeters
                        : -noiseMeters;
                SubmitPosition(
                    predictor,
                    speedMetersPerSecond * timeSeconds
                    + alternatingNoise,
                    k_Time0 + observationIntervalNs * sampleIndex,
                    k_Arrival0 + timeSeconds);
                if (sampleIndex >= steadyStateStartIndex)
                {
                    maximumVelocityError = Mathf.Max(
                        maximumVelocityError,
                        Mathf.Abs(
                            predictor.Diagnostics.FilteredLinearVelocity.x
                            - speedMetersPerSecond));
                    if (predictor.Diagnostics.FilteredLinearVelocity.x
                        < minimumFilteredVelocity)
                    {
                        minimumFilteredVelocity =
                            predictor.Diagnostics.FilteredLinearVelocity.x;
                        minimumVelocitySampleIndex = sampleIndex;
                    }

                    if (predictor.Diagnostics.FilteredLinearVelocity.x
                        > maximumFilteredVelocity)
                    {
                        maximumFilteredVelocity =
                            predictor.Diagnostics.FilteredLinearVelocity.x;
                        maximumVelocitySampleIndex = sampleIndex;
                    }
                }
            }

            float filteredVelocity =
                predictor.Diagnostics.FilteredLinearVelocity.x;
            Assert.That(
                Mathf.Abs(
                    filteredVelocity - speedMetersPerSecond),
                Is.LessThan(0.01f),
                "After cruise warm-up, a 0.12 m/s marker with 1 mm noise "
                + "should keep its observed velocity instead of "
                + "periodically sticking or overshooting.");
            Assert.That(
                maximumVelocityError,
                Is.LessThan(0.035f),
                "The filtered velocity must not spike on alternating "
                + "millimetre-level observation noise. "
                + $"Range=[{minimumFilteredVelocity:F6}, "
                + $"{maximumFilteredVelocity:F6}] at samples "
                + $"{minimumVelocitySampleIndex}, "
                + $"{maximumVelocitySampleIndex}; activeQ="
                + $"{predictor.Diagnostics.ActiveProcessNoiseMetersPerSecondSquared:F3}, "
                + $"innovationSigma="
                + $"{predictor.Diagnostics.FilterInnovationSigma:F3}, "
                + $"velocity={predictor.Diagnostics.FilteredLinearVelocity.x:F6}.");
        }

        [Test]
        public void FilteredModel_AbruptStop_SettlesWithoutResidualDrift()
        {
            var predictor =
                new TimestampedPosePredictor(FilteredTestSettings());
            const long observationIntervalNs = 33333333L;
            const float cruiseSpeedMetersPerSecond = 0.12f;
            float stopPosition = 0.12f * 29f / 30f;
            for (int sampleIndex = 0;
                 sampleIndex < 30;
                 sampleIndex++)
            {
                SubmitPosition(
                    predictor,
                    cruiseSpeedMetersPerSecond * sampleIndex / 30f,
                    k_Time0 + observationIntervalNs * sampleIndex,
                    k_Arrival0 + sampleIndex / 30.0);
            }

            double stopArrival = k_Arrival0 + 30.0 / 30.0;
            SubmitPosition(
                predictor,
                stopPosition,
                k_Time0 + observationIntervalNs * 30L,
                stopArrival);
            SubmitPosition(
                predictor,
                stopPosition,
                k_Time0 + observationIntervalNs * 31L,
                stopArrival + 1.0 / 30.0);
            SubmitPosition(
                predictor,
                stopPosition,
                k_Time0 + observationIntervalNs * 32L,
                stopArrival + 2.0 / 30.0);

            PosePredictionResult result =
                predictor.Evaluate(
                    stopArrival + 2.0 / 30.0 + 1.0 / 90.0);

            Assert.That(
                Mathf.Abs(
                    predictor.Diagnostics.FilteredLinearVelocity.x),
                Is.LessThan(0.03f),
                "The filter must release cruise velocity after an abrupt "
                + "stop.");
            Assert.That(
                Mathf.Abs(result.Pose.position.x - stopPosition),
                Is.LessThan(0.01f),
                "Prediction must not keep pulling the marker after it has "
                + "stopped.");
        }

        [Test]
        public void FilteredModel_PreservesFastTranslationResponse()
        {
            var predictor =
                new TimestampedPosePredictor(FilteredTestSettings());
            SubmitTranslationSequence(predictor);

            PosePredictionResult result =
                predictor.Evaluate(k_Arrival2 + 1.0 / 90.0);

            Assert.That(result.Pose.position.x, Is.GreaterThan(0.03f));
            Assert.That(
                predictor.Diagnostics.FilteredLinearVelocity.x,
                Is.GreaterThan(0.1f));
        }

        [Test]
        public void FilteredModel_RespondsToMotionAfterLongStationarySequence()
        {
            var predictor =
                new TimestampedPosePredictor(FilteredTestSettings());
            const int stationarySampleCount = 30;
            const long observationIntervalNs = 33333333L;
            float position = 0f;
            for (int sampleIndex = 0;
                 sampleIndex < stationarySampleCount;
                 sampleIndex++)
            {
                SubmitPosition(
                    predictor,
                    position,
                    k_Time0 + observationIntervalNs * sampleIndex,
                    k_Arrival0 + sampleIndex / 30.0);
            }

            const long motionStartNs =
                k_Time0
                + observationIntervalNs * stationarySampleCount;
            for (int motionSampleIndex = 1;
                 motionSampleIndex <= 3;
                 motionSampleIndex++)
            {
                position = 0.01f * motionSampleIndex;
                SubmitPosition(
                    predictor,
                    position,
                    motionStartNs
                    + observationIntervalNs * motionSampleIndex,
                    k_Arrival0
                    + (stationarySampleCount + motionSampleIndex)
                      / 30.0);
            }

            Assert.That(
                predictor.Diagnostics.FilteredLinearVelocity.x,
                Is.GreaterThan(0.18f),
                "A 0.3m/s start must be reflected after three "
                + "observations instead of remaining stuck near zero.");
        }

        [Test]
        public void FilteredModel_SecondObservationEstablishesVelocity()
        {
            var predictor =
                new TimestampedPosePredictor(FilteredTestSettings());
            SubmitPosition(predictor, 0f, k_Time0, k_Arrival0);
            SubmitPosition(predictor, 0.03f, k_Time1, k_Arrival1);

            Assert.That(
                predictor.Diagnostics.FilteredLinearVelocity.x,
                Is.GreaterThan(0.5f));
        }

        [Test]
        public void FilteredModel_RepeatedTimestampDoesNotApplyRawPositionJitter()
        {
            var predictor =
                new TimestampedPosePredictor(FilteredTestSettings());
            SubmitPosition(predictor, 0f, k_Time0, k_Arrival0);
            SubmitPosition(predictor, 0.03f, k_Time1, k_Arrival1);
            double renderTime = k_Arrival1 + 1.0 / 90.0;
            PosePredictionResult before = predictor.Evaluate(renderTime);
            Vector3 velocityBefore =
                predictor.Diagnostics.FilteredLinearVelocity;

            PosePredictionSubmitStatus status =
                predictor.SubmitLocatedPose(
                    new Pose(
                        new Vector3(0.05f, 0f, 0f),
                        Quaternion.identity),
                    k_Time1,
                    renderTime);
            PosePredictionResult after = predictor.Evaluate(renderTime);

            Assert.That(
                status,
                Is.EqualTo(PosePredictionSubmitStatus.RepeatedTimestamp));
            Assert.That(
                Vector3.Distance(
                    after.Pose.position,
                    before.Pose.position),
                Is.LessThan(1e-4f));
            Assert.That(
                Vector3.Distance(
                    predictor.Diagnostics.FilteredLinearVelocity,
                    velocityBefore),
                Is.LessThan(1e-6f));
        }

        [Test]
        public void FilteredModel_RepeatedTimestampDoesNotApplyRawRotationJitter()
        {
            var predictor =
                new TimestampedPosePredictor(FilteredTestSettings());
            predictor.SubmitLocatedPose(
                PoseAtYaw(0f),
                k_Time0,
                k_Arrival0);
            predictor.SubmitLocatedPose(
                PoseAtYaw(3f),
                k_Time1,
                k_Arrival1);
            double renderTime = k_Arrival1 + 1.0 / 90.0;
            PosePredictionResult before = predictor.Evaluate(renderTime);

            PosePredictionSubmitStatus status =
                predictor.SubmitLocatedPose(
                    PoseAtYaw(6f),
                    k_Time1,
                    renderTime);
            PosePredictionResult after = predictor.Evaluate(renderTime);

            Assert.That(
                status,
                Is.EqualTo(PosePredictionSubmitStatus.RepeatedTimestamp));
            Assert.That(
                Quaternion.Angle(
                    after.Pose.rotation,
                    before.Pose.rotation),
                Is.LessThan(0.01f));
        }

        [Test]
        public void FilteredModel_NewRotationObservationPreservesDisplayedPose()
        {
            PosePredictionSettings settings = FilteredTestSettings();
            settings.RotationCorrectionTauSeconds = 0.05f;
            var predictor = new TimestampedPosePredictor(settings);
            predictor.SubmitLocatedPose(
                PoseAtYaw(0f),
                k_Time0,
                k_Arrival0);
            predictor.SubmitLocatedPose(
                PoseAtYaw(3f),
                k_Time1,
                k_Arrival1);
            PosePredictionResult before =
                predictor.Evaluate(k_Arrival2);

            predictor.SubmitLocatedPose(
                PoseAtYaw(10f),
                k_Time2,
                k_Arrival2);
            PosePredictionResult after =
                predictor.Evaluate(k_Arrival2);

            Assert.That(
                Quaternion.Angle(
                    before.Pose.rotation,
                    after.Pose.rotation),
                Is.LessThan(0.5f));
        }

        [Test]
        public void FilteredModel_NewObservationAfterModerateGapPreservesPositionContinuity()
        {
            PosePredictionSettings settings = FilteredTestSettings();
            settings.PositionCorrectionTauSeconds = 0.05f;
            var predictor = new TimestampedPosePredictor(settings);
            SubmitPosition(predictor, 0f, k_Time0, k_Arrival0);
            SubmitPosition(predictor, 0.003f, k_Time1, k_Arrival1);
            SubmitPosition(predictor, 0.006f, k_Time2, k_Arrival2);

            long newTimestamp = k_Time2 + 66666667L;
            double newArrival = k_Arrival2 + 2.0 / 30.0;
            PosePredictionResult before = predictor.Evaluate(newArrival);
            predictor.SubmitLocatedPose(
                new Pose(
                    new Vector3(0.04f, 0f, 0f),
                    Quaternion.identity),
                newTimestamp,
                newArrival);
            PosePredictionResult after = predictor.Evaluate(newArrival);

            Assert.That(
                Vector3.Distance(
                    before.Pose.position,
                    after.Pose.position),
                Is.LessThan(0.005f),
                "A plausible observation after a 66 ms gap must not "
                + "release the filtered position correction in one frame.");
        }

        [Test]
        public void FilteredModel_PlausibleLongGapDoesNotHardSnap()
        {
            PosePredictionSettings settings = FilteredTestSettings();
            settings.PositionCorrectionTauSeconds = 0.05f;
            var predictor = new TimestampedPosePredictor(settings);
            SubmitPosition(predictor, 0f, k_Time0, k_Arrival0);
            SubmitPosition(predictor, 0.003f, k_Time1, k_Arrival1);
            SubmitPosition(predictor, 0.006f, k_Time2, k_Arrival2);

            long newTimestamp = k_Time2 + 133333333L;
            double newArrival = k_Arrival2 + 4.0 / 30.0;
            PosePredictionResult before = predictor.Evaluate(newArrival);
            predictor.SubmitLocatedPose(
                new Pose(
                    new Vector3(0.04f, 0f, 0f),
                    Quaternion.identity),
                newTimestamp,
                newArrival);
            PosePredictionResult after = predictor.Evaluate(newArrival);

            Assert.That(
                Vector3.Distance(
                    before.Pose.position,
                    after.Pose.position),
                Is.LessThan(0.005f),
                "A plausible long observation gap may reset velocity, but "
                + "must not hard snap the displayed position.");
            Assert.That(
                predictor.Diagnostics.FilteredLinearVelocity.magnitude,
                Is.LessThan(1e-6f),
                "A long gap must reset the filtered velocity.");
        }

        [Test]
        public void FilteredModel_LongGapReacquisitionDoesNotProduceCatchUpJump()
        {
            PosePredictionSettings settings =
                PosePredictionSettings.ExperimentalFiltered;
            var predictor = new TimestampedPosePredictor(settings);
            const int warmupSampleCount = 30;
            const long observationIntervalNs = 33333333L;
            const float speedMetersPerSecond = 0.8f;
            for (int sampleIndex = 0;
                 sampleIndex < warmupSampleCount;
                 sampleIndex++)
            {
                SubmitPosition(
                    predictor,
                    speedMetersPerSecond * sampleIndex / 30f,
                    k_Time0 + observationIntervalNs * sampleIndex,
                    k_Arrival0 + sampleIndex / 30.0);
            }

            long lastTimestamp =
                k_Time0
                + observationIntervalNs * (warmupSampleCount - 1);
            double lastArrival =
                k_Arrival0 + (warmupSampleCount - 1) / 30.0;
            PosePredictionResult previous =
                predictor.Evaluate(lastArrival);
            const long longGapNs = 133333333L;
            float maximumFrameStep = 0f;
            int maximumFrameIndex = -1;
            for (int frameIndex = 1; frameIndex <= 24; frameIndex++)
            {
                double renderTime = lastArrival + frameIndex / 90.0;
                if (frameIndex == 12)
                {
                    predictor.SubmitLocatedPose(
                        new Pose(
                            new Vector3(
                                speedMetersPerSecond
                                * (warmupSampleCount - 1 + 4) / 30f,
                                0f,
                                0f),
                            Quaternion.identity),
                        lastTimestamp + longGapNs,
                        renderTime);
                }
                else if (frameIndex > 12
                         && (frameIndex - 12) % 3 == 0)
                {
                    int observationIndex =
                        warmupSampleCount - 1
                        + 4
                        + (frameIndex - 12) / 3;
                    predictor.SubmitLocatedPose(
                        new Pose(
                            new Vector3(
                                speedMetersPerSecond
                                * observationIndex / 30f,
                                0f,
                                0f),
                            Quaternion.identity),
                        lastTimestamp
                        + longGapNs
                        + observationIntervalNs
                          * (frameIndex - 12) / 3,
                        renderTime);
                }

                PosePredictionResult current =
                    predictor.Evaluate(renderTime);
                float frameStep = Vector3.Distance(
                    previous.Pose.position,
                    current.Pose.position);
                if (frameStep > maximumFrameStep)
                {
                    maximumFrameStep = frameStep;
                    maximumFrameIndex = frameIndex;
                }

                previous = current;
            }

            Assert.That(
                maximumFrameStep,
                Is.LessThan(0.018f),
                "Long-gap reacquisition must not spend one or two 90 Hz "
                + "frames catching up a large observation jump. "
                + $"Maximum step={maximumFrameStep:F6} m at frame "
                + $"{maximumFrameIndex}; expected below 0.018 m.");
        }

        [Test]
        public void
            FilteredModel_ModerateGapReacquisitionDoesNotProduceCatchUpJump()
        {
            PosePredictionSettings settings =
                PosePredictionSettings.ExperimentalFiltered;
            var predictor = new TimestampedPosePredictor(settings);
            const int warmupSampleCount = 30;
            const long observationIntervalNs = 33333333L;
            const float speedMetersPerSecond = 0.8f;
            for (int sampleIndex = 0;
                 sampleIndex < warmupSampleCount;
                 sampleIndex++)
            {
                SubmitPosition(
                    predictor,
                    speedMetersPerSecond * sampleIndex / 30f,
                    k_Time0 + observationIntervalNs * sampleIndex,
                    k_Arrival0 + sampleIndex / 30.0);
            }

            long lastTimestamp =
                k_Time0
                + observationIntervalNs * (warmupSampleCount - 1);
            double lastArrival =
                k_Arrival0 + (warmupSampleCount - 1) / 30.0;
            PosePredictionResult previous =
                predictor.Evaluate(lastArrival);
            const long moderateGapNs = 66666667L;
            float maximumFrameStep = 0f;
            int maximumFrameIndex = -1;
            for (int frameIndex = 1; frameIndex <= 24; frameIndex++)
            {
                double renderTime = lastArrival + frameIndex / 90.0;
                if (frameIndex == 12)
                {
                    predictor.SubmitLocatedPose(
                        new Pose(
                            new Vector3(
                                speedMetersPerSecond
                                * (warmupSampleCount - 1 + 2) / 30f,
                                0f,
                                0f),
                            Quaternion.identity),
                        lastTimestamp + moderateGapNs,
                        renderTime);
                }
                else if (frameIndex > 12
                         && (frameIndex - 12) % 3 == 0)
                {
                    int observationIndex =
                        warmupSampleCount - 1
                        + 2
                        + (frameIndex - 12) / 3;
                    predictor.SubmitLocatedPose(
                        new Pose(
                            new Vector3(
                                speedMetersPerSecond
                                * observationIndex / 30f,
                                0f,
                                0f),
                            Quaternion.identity),
                        lastTimestamp
                        + moderateGapNs
                        + observationIntervalNs
                          * (frameIndex - 12) / 3,
                        renderTime);
                }

                PosePredictionResult current =
                    predictor.Evaluate(renderTime);
                float frameStep = Vector3.Distance(
                    previous.Pose.position,
                    current.Pose.position);
                if (frameStep > maximumFrameStep)
                {
                    maximumFrameStep = frameStep;
                    maximumFrameIndex = frameIndex;
                }

                previous = current;
            }

            Assert.That(
                maximumFrameStep,
                Is.LessThan(0.018f),
                "Moderate-gap reacquisition must not spend one or two "
                + "90 Hz frames catching up a large observation jump. "
                + $"Maximum step={maximumFrameStep:F6} m at frame "
                + $"{maximumFrameIndex}; expected below 0.018 m.");
        }

        [Test]
        public void
            FilteredModel_LargeResidualRebasesWithoutSingleFrameSnap()
        {
            PosePredictionSettings settings =
                PosePredictionSettings.ExperimentalFiltered;
            var predictor = new TimestampedPosePredictor(settings);
            const long observationIntervalNs = 33333333L;
            predictor.SubmitLocatedPose(
                new Pose(Vector3.zero, Quaternion.identity),
                k_Time0,
                k_Arrival0);
            predictor.SubmitLocatedPose(
                new Pose(
                    new Vector3(0.02f, 0f, 0f),
                    Quaternion.Euler(0f, 2f, 0f)),
                k_Time0 + observationIntervalNs,
                k_Arrival0 + 1.0 / 30.0);
            double nextArrival = k_Arrival0 + 2.0 / 30.0;
            PosePredictionResult before =
                predictor.Evaluate(nextArrival);

            PosePredictionSubmitStatus status =
                predictor.SubmitLocatedPose(
                    new Pose(
                        new Vector3(0.2f, 0f, 0f),
                        Quaternion.Euler(0f, 18f, 0f)),
                    k_Time0 + 2L * observationIntervalNs,
                    nextArrival);
            PosePredictionResult atArrival =
                predictor.Evaluate(nextArrival);
            PosePredictionResult nextRender =
                predictor.Evaluate(nextArrival + 1.0 / 90.0);

            Assert.That(
                status,
                Is.EqualTo(
                    PosePredictionSubmitStatus.DiscontinuityReset));
            Assert.That(
                Vector3.Distance(
                    atArrival.Pose.position,
                    before.Pose.position),
                Is.LessThan(1e-6f),
                "The discontinuity arrival frame must preserve the "
                + "currently displayed pose.");
            Assert.That(
                Vector3.Distance(
                    nextRender.Pose.position,
                    atArrival.Pose.position),
                Is.LessThan(0.018f),
                "The first 90 Hz recovery frame must be bounded.");
            Assert.That(
                Quaternion.Angle(
                    nextRender.Pose.rotation,
                    atArrival.Pose.rotation),
                Is.LessThan(2f),
                "Rotation recovery must use the same slow reacquisition "
                + "window as translation.");
            Assert.That(
                predictor.Diagnostics.FilteredLinearVelocity.magnitude,
                Is.LessThan(1e-6f));
        }

        [Test]
        public void FilteredModel_ReversalConvergesWithoutHoldingOldDirection()
        {
            PosePredictionSettings settings = FilteredTestSettings();
            settings.SnapDistanceMeters = 0.1f;
            settings.KalmanProcessNoiseMetersPerSecondSquared = 8f;
            var predictor = new TimestampedPosePredictor(settings);
            SubmitTranslationSequence(predictor);
            predictor.SubmitLocatedPose(
                new Pose(new Vector3(0.05f, 0f, 0f), Quaternion.identity),
                199999999L,
                k_Arrival2 + 1.0 / 30.0);
            predictor.SubmitLocatedPose(
                new Pose(new Vector3(0.04f, 0f, 0f), Quaternion.identity),
                233333332L,
                k_Arrival2 + 2.0 / 30.0);
            predictor.SubmitLocatedPose(
                new Pose(new Vector3(0.03f, 0f, 0f), Quaternion.identity),
                266666665L,
                k_Arrival2 + 3.0 / 30.0);

            PosePredictionResult result =
                predictor.Evaluate(k_Arrival2 + 3.0 / 30.0 + 1.0 / 90.0);

            Assert.That(
                predictor.Diagnostics.FilteredLinearVelocity.x,
                Is.LessThan(0f));
            Assert.That(result.Pose.position.x, Is.LessThan(0.04f));
        }

        [Test]
        public void FilteredModel_ClampsSpeedAndResetsOnTimestampRollback()
        {
            PosePredictionSettings settings = FilteredTestSettings();
            settings.MaxLinearSpeedMetersPerSecond = 0.5f;
            var predictor = new TimestampedPosePredictor(settings);
            predictor.SubmitLocatedPose(
                new Pose(Vector3.zero, Quaternion.identity),
                k_Time0,
                k_Arrival0);
            predictor.SubmitLocatedPose(
                new Pose(new Vector3(1f, 0f, 0f), Quaternion.identity),
                k_Time1,
                k_Arrival1);

            Assert.That(
                predictor.Diagnostics.FilteredLinearVelocity.magnitude,
                Is.LessThanOrEqualTo(0.50001f));

            PosePredictionSubmitStatus status =
                predictor.SubmitLocatedPose(
                    new Pose(
                        new Vector3(-0.2f, 0.1f, 0.3f),
                        Quaternion.identity),
                    90000000L,
                    k_Arrival1 + 1.0 / 90.0);

            Assert.That(
                status,
                Is.EqualTo(PosePredictionSubmitStatus.TimestampRollbackReset));
            Assert.That(
                predictor.Diagnostics.FilteredLinearVelocity.magnitude,
                Is.LessThan(1e-6f));
        }

        [Test]
        public void ExperimentalSettings_UseBoundedAccelerationDefaults()
        {
            PosePredictionSettings settings =
                PosePredictionSettings.ExperimentalAcceleration;

            Assert.That(
                settings.LinearPredictionModel,
                Is.EqualTo(
                    LinearPredictionModel
                        .ConstrainedAccelerationExperimental));
            Assert.That(
                settings.MaxLinearAccelerationMetersPerSecondSquared,
                Is.EqualTo(8f));
            Assert.That(settings.AccelerationResponseHz, Is.EqualTo(5f));
            Assert.That(
                settings.AccelerationDeadZoneMetersPerSecondSquared,
                Is.EqualTo(0.3f));
            Assert.That(
                settings.FirstAccelerationContributionMeters,
                Is.EqualTo(0.003f));
            Assert.That(
                settings.MaxAccelerationContributionMeters,
                Is.EqualTo(0.01f));
            Assert.That(
                settings.MaxAccelerationContributionVelocityRatio,
                Is.EqualTo(0.5f));
            Assert.That(
                settings.MaxAccelerationHorizonSeconds,
                Is.EqualTo(0.05f));
            Assert.That(
                settings.AccelerationSamplesForFullConfidence,
                Is.EqualTo(3));
        }

        [Test]
        public void AccelerationSettings_SanitizeInvalidValues()
        {
            PosePredictionSettings settings =
                PosePredictionSettings.ExperimentalAcceleration;
            settings.MaxLinearAccelerationMetersPerSecondSquared =
                float.NaN;
            settings.AccelerationResponseHz = float.PositiveInfinity;
            settings.AccelerationDeadZoneMetersPerSecondSquared = -1f;
            settings.AccelerationDirectionConsistencyCosine = 4f;
            settings.FirstAccelerationContributionMeters = -0.1f;
            settings.MaxAccelerationContributionMeters = -0.1f;
            settings.MaxAccelerationContributionVelocityRatio = -1f;
            settings.MaxAccelerationHorizonSeconds = -0.1f;
            settings.AccelerationSamplesForFullConfidence = 0;
            settings.BrakingCorrectionTauSeconds = -1f;
            settings.StopCorrectionTauSeconds = float.NaN;
            settings.StopReversalCorrectionCapMeters =
                float.PositiveInfinity;
            settings.KalmanPositionNoiseMeters = float.NaN;
            settings.KalmanVelocityNoiseMetersPerSecond =
                float.PositiveInfinity;
            settings.KalmanProcessNoiseMetersPerSecondSquared = -1f;
            settings.OneEuroMinCutoffHz = float.NaN;
            settings.OneEuroBeta = -1f;
            settings.OneEuroDerivativeCutoffHz =
                float.PositiveInfinity;

            PosePredictionSettings sanitized = settings.Sanitized();

            Assert.That(
                sanitized.MaxLinearAccelerationMetersPerSecondSquared,
                Is.EqualTo(0f));
            Assert.That(sanitized.AccelerationResponseHz, Is.EqualTo(0f));
            Assert.That(
                sanitized.AccelerationDeadZoneMetersPerSecondSquared,
                Is.EqualTo(0f));
            Assert.That(
                sanitized.AccelerationDirectionConsistencyCosine,
                Is.EqualTo(1f));
            Assert.That(
                sanitized.FirstAccelerationContributionMeters,
                Is.EqualTo(0f));
            Assert.That(
                sanitized.MaxAccelerationContributionMeters,
                Is.EqualTo(0f));
            Assert.That(
                sanitized.MaxAccelerationContributionVelocityRatio,
                Is.EqualTo(0f));
            Assert.That(
                sanitized.MaxAccelerationHorizonSeconds,
                Is.EqualTo(0f));
            Assert.That(
                sanitized.AccelerationSamplesForFullConfidence,
                Is.EqualTo(1));
            Assert.That(
                sanitized.BrakingCorrectionTauSeconds,
                Is.EqualTo(0f));
            Assert.That(
                sanitized.StopCorrectionTauSeconds,
                Is.EqualTo(0f));
            Assert.That(
                sanitized.StopReversalCorrectionCapMeters,
                Is.EqualTo(0f));
            Assert.That(
                sanitized.KalmanPositionNoiseMeters,
                Is.EqualTo(0f));
            Assert.That(
                sanitized.KalmanVelocityNoiseMetersPerSecond,
                Is.EqualTo(0f));
            Assert.That(
                sanitized.KalmanProcessNoiseMetersPerSecondSquared,
                Is.EqualTo(0f));
            Assert.That(sanitized.OneEuroMinCutoffHz, Is.EqualTo(0f));
            Assert.That(sanitized.OneEuroBeta, Is.EqualTo(0f));
            Assert.That(
                sanitized.OneEuroDerivativeCutoffHz,
                Is.EqualTo(0f));
        }

        [Test]
        public void ExplicitVelocityOnly_MatchesDefaultPrediction()
        {
            PosePredictionSettings defaultSettings = TestSettings();
            PosePredictionSettings explicitSettings = TestSettings();
            explicitSettings.LinearPredictionModel =
                LinearPredictionModel.VelocityOnly;
            var defaultPredictor =
                new TimestampedPosePredictor(defaultSettings);
            var explicitPredictor =
                new TimestampedPosePredictor(explicitSettings);
            SubmitTranslationSequence(defaultPredictor);
            SubmitTranslationSequence(explicitPredictor);

            PosePredictionResult defaultResult =
                defaultPredictor.Evaluate(k_Arrival2 + 2.0 / 90.0);
            PosePredictionResult explicitResult =
                explicitPredictor.Evaluate(k_Arrival2 + 2.0 / 90.0);

            Assert.That(
                Vector3.Distance(
                    defaultResult.Pose.position,
                    explicitResult.Pose.position),
                Is.LessThan(1e-7f));
            Assert.That(
                Quaternion.Angle(
                    defaultResult.Pose.rotation,
                    explicitResult.Pose.rotation),
                Is.LessThan(0.001f));
            Assert.That(
                defaultResult.PredictionHorizonSeconds,
                Is.EqualTo(explicitResult.PredictionHorizonSeconds)
                    .Within(1e-7f));
        }

        [Test]
        public void ExperimentalModel_EstimatesLongitudinalAcceleration()
        {
            PosePredictionSettings settings = ExperimentalTestSettings();
            settings.MaxLinearAccelerationMetersPerSecondSquared = 100f;
            var predictor = new TimestampedPosePredictor(settings);
            SubmitPosition(predictor, 0f, k_Time0, k_Arrival0);
            SubmitPosition(predictor, 0.01f, k_Time1, k_Arrival1);
            SubmitPosition(predictor, 0.03f, k_Time2, k_Arrival2);

            PosePredictionDiagnostics diagnostics = predictor.Diagnostics;

            Assert.That(
                diagnostics.LinearPredictionModel,
                Is.EqualTo(
                    LinearPredictionModel
                        .ConstrainedAccelerationExperimental));
            Assert.That(
                diagnostics.AccelerationState,
                Is.EqualTo(AccelerationMotionState.Accelerating));
            Assert.That(
                diagnostics.LongitudinalAcceleration,
                Is.GreaterThan(5f));
            Assert.That(
                diagnostics.LinearAcceleration.x,
                Is.GreaterThan(5f));
            Assert.That(
                diagnostics.AccelerationConfidence,
                Is.GreaterThan(0f));
        }

        [Test]
        public void ExperimentalModel_ConstantVelocityUsesCruisingState()
        {
            TimestampedPosePredictor predictor =
                new TimestampedPosePredictor(ExperimentalTestSettings());
            SubmitPosition(predictor, 0f, k_Time0, k_Arrival0);
            SubmitPosition(predictor, 0.03f, k_Time1, k_Arrival1);
            SubmitPosition(predictor, 0.06f, k_Time2, k_Arrival2);

            PosePredictionDiagnostics diagnostics = predictor.Diagnostics;

            Assert.That(
                diagnostics.AccelerationState,
                Is.EqualTo(AccelerationMotionState.Cruising));
            Assert.That(
                diagnostics.LinearAcceleration.magnitude,
                Is.LessThan(1e-5f));
            Assert.That(
                diagnostics.LongitudinalAcceleration,
                Is.EqualTo(0f).Within(1e-5f));
        }

        [Test]
        public void ExperimentalModel_StationaryNoiseDoesNotActivateAcceleration()
        {
            PosePredictionSettings settings = ExperimentalTestSettings();
            settings.StationaryLinearSpeedThreshold = 0.02f;
            var predictor = new TimestampedPosePredictor(settings);
            SubmitPosition(predictor, 0f, k_Time0, k_Arrival0);
            SubmitPosition(predictor, 0.0001f, k_Time1, k_Arrival1);
            SubmitPosition(predictor, -0.0001f, k_Time2, k_Arrival2);

            PosePredictionDiagnostics diagnostics = predictor.Diagnostics;

            Assert.That(
                diagnostics.AccelerationState,
                Is.EqualTo(AccelerationMotionState.Stationary));
            Assert.That(
                diagnostics.LinearAcceleration,
                Is.EqualTo(Vector3.zero));
            Assert.That(
                diagnostics.AccelerationConfidence,
                Is.EqualTo(0f));
        }

        [Test]
        public void ExperimentalModel_ImprovesConstantAccelerationFuturePose()
        {
            PosePredictionSettings velocitySettings =
                ExperimentalTestSettings();
            velocitySettings.LinearPredictionModel =
                LinearPredictionModel.VelocityOnly;
            PosePredictionSettings accelerationSettings =
                ExperimentalTestSettings();
            accelerationSettings.AccelerationSamplesForFullConfidence = 1;
            var velocityPredictor =
                new TimestampedPosePredictor(velocitySettings);
            var accelerationPredictor =
                new TimestampedPosePredictor(accelerationSettings);
            SubmitAcceleratingSequence(velocityPredictor);
            SubmitAcceleratingSequence(accelerationPredictor);
            const double predictionSeconds = 0.02;
            float expectedPosition = ConstantAccelerationPosition(
                9f,
                (float)(2.0 / 30.0 + predictionSeconds));

            PosePredictionResult velocityResult =
                velocityPredictor.Evaluate(k_Arrival2 + predictionSeconds);
            PosePredictionResult accelerationResult =
                accelerationPredictor.Evaluate(
                    k_Arrival2 + predictionSeconds);

            float velocityError = Mathf.Abs(
                velocityResult.Pose.position.x - expectedPosition);
            float accelerationError = Mathf.Abs(
                accelerationResult.Pose.position.x - expectedPosition);
            Assert.That(accelerationError, Is.LessThan(velocityError));
            Assert.That(
                accelerationPredictor.Diagnostics
                    .AccelerationContribution.x,
                Is.GreaterThan(0f));
        }

        [Test]
        public void ExperimentalModel_AccelerationContributionIsBounded()
        {
            PosePredictionSettings settings = ExperimentalTestSettings();
            settings.MaxLinearAccelerationMetersPerSecondSquared = 1000f;
            settings.AccelerationSamplesForFullConfidence = 1;
            var predictor = new TimestampedPosePredictor(settings);
            SubmitPosition(predictor, 0f, k_Time0, k_Arrival0);
            SubmitPosition(predictor, 0.001f, k_Time1, k_Arrival1);
            SubmitPosition(predictor, 0.08f, k_Time2, k_Arrival2);

            predictor.Evaluate(k_Arrival2 + 0.05);

            Assert.That(
                predictor.Diagnostics.AccelerationContribution.magnitude,
                Is.LessThanOrEqualTo(0.010001f));
        }

        [Test]
        public void
            ConstantTranslation30Hz_EvaluatesDistinctMonotonic90HzPoses()
        {
            TimestampedPosePredictor predictor = CreatePredictor();
            SubmitTranslationSequence(predictor);

            PosePredictionResult frame1 =
                predictor.Evaluate(k_Arrival2 + 1.0 / 90.0);
            PosePredictionResult frame2 =
                predictor.Evaluate(k_Arrival2 + 2.0 / 90.0);

            Assert.That(frame1.Mode, Is.EqualTo(PosePredictionMode.Predicted));
            Assert.That(frame1.Pose.position.x, Is.GreaterThan(0.06f));
            Assert.That(
                frame2.Pose.position.x,
                Is.GreaterThan(frame1.Pose.position.x));
            Assert.That(
                frame2.PredictionHorizonSeconds,
                Is.EqualTo(2f / 90f).Within(1e-5f));
        }

        [Test]
        public void PredictionHorizon_ClampsAtConfiguredMaximum()
        {
            PosePredictionSettings settings = TestSettings();
            settings.MaxPredictionHorizonSeconds = 0.02f;
            settings.HardMaxPredictionHorizonSeconds = 0.05f;
            var predictor = new TimestampedPosePredictor(settings);
            SubmitTranslationSequence(predictor);

            PosePredictionResult result = predictor.Evaluate(k_Arrival2 + 1.0);

            Assert.That(
                result.PredictionHorizonSeconds,
                Is.EqualTo(0.02f).Within(1e-6f));
            Assert.That(result.Pose.position.x, Is.GreaterThan(0.06f));
        }

        [Test]
        public void LinearVelocity_ClampsAtMaximumSpeed()
        {
            PosePredictionSettings settings = TestSettings();
            settings.MaxLinearSpeedMetersPerSecond = 0.5f;
            var predictor = new TimestampedPosePredictor(settings);
            predictor.SubmitLocatedPose(
                new Pose(Vector3.zero, Quaternion.identity),
                k_Time0,
                k_Arrival0);
            predictor.SubmitLocatedPose(
                new Pose(new Vector3(1f, 0f, 0f), Quaternion.identity),
                k_Time1,
                k_Arrival1);

            Assert.That(
                predictor.Diagnostics.LinearVelocity.magnitude,
                Is.LessThanOrEqualTo(0.50001f));
            PosePredictionResult result =
                predictor.Evaluate(k_Arrival1 + 0.02);
            Assert.That(
                result.Pose.position.x,
                Is.LessThanOrEqualTo(1.01001f));
        }

        [Test]
        public void StationaryObservations_ProduceZeroPredictionHorizon()
        {
            TimestampedPosePredictor predictor = CreatePredictor();
            Pose pose = new Pose(
                new Vector3(0.2f, 0.1f, 0.8f),
                Quaternion.Euler(0f, 12f, 0f));
            predictor.SubmitLocatedPose(pose, k_Time0, k_Arrival0);
            predictor.SubmitLocatedPose(pose, k_Time1, k_Arrival1);

            PosePredictionResult result =
                predictor.Evaluate(k_Arrival1 + 0.02);

            Assert.That(result.Mode, Is.EqualTo(PosePredictionMode.Measured));
            Assert.That(result.PredictionHorizonSeconds, Is.EqualTo(0f));
            Assert.That(
                Vector3.Distance(result.Pose.position, pose.position),
                Is.LessThan(1e-6f));
        }

        [Test]
        public void ConstantRotation30Hz_EvaluatesIntermediate90HzRotations()
        {
            TimestampedPosePredictor predictor = CreatePredictor();
            predictor.SubmitLocatedPose(
                PoseAtYaw(0f), k_Time0, k_Arrival0);
            predictor.SubmitLocatedPose(
                PoseAtYaw(3f), k_Time1, k_Arrival1);
            predictor.SubmitLocatedPose(
                PoseAtYaw(6f), k_Time2, k_Arrival2);

            PosePredictionResult frame1 =
                predictor.Evaluate(k_Arrival2 + 1.0 / 90.0);
            PosePredictionResult frame2 =
                predictor.Evaluate(k_Arrival2 + 2.0 / 90.0);
            float angle1 = Quaternion.Angle(
                Quaternion.identity,
                frame1.Pose.rotation);
            float angle2 = Quaternion.Angle(
                Quaternion.identity,
                frame2.Pose.rotation);

            Assert.That(angle1, Is.GreaterThan(6f));
            Assert.That(angle2, Is.GreaterThan(angle1));
        }

        [Test]
        public void QuaternionHemisphereFlip_DoesNotCreateAngularVelocitySpike()
        {
            TimestampedPosePredictor predictor = CreatePredictor();
            Quaternion rotation = Quaternion.Euler(10f, 25f, -4f);
            Quaternion sameRotation = new Quaternion(
                -rotation.x,
                -rotation.y,
                -rotation.z,
                -rotation.w);
            predictor.SubmitLocatedPose(
                new Pose(Vector3.zero, rotation),
                k_Time0,
                k_Arrival0);
            predictor.SubmitLocatedPose(
                new Pose(Vector3.zero, sameRotation),
                k_Time1,
                k_Arrival1);

            Assert.That(
                predictor.Diagnostics.AngularVelocityRadians.magnitude,
                Is.LessThan(1e-4f));
            Assert.That(
                predictor.Evaluate(k_Arrival1 + 0.02)
                    .PredictionHorizonSeconds,
                Is.EqualTo(0f));
        }

        [Test]
        public void AngularVelocity_ClampsAtMaximumSpeed()
        {
            PosePredictionSettings settings = TestSettings();
            settings.MaxAngularSpeedDegreesPerSecond = 90f;
            var predictor = new TimestampedPosePredictor(settings);
            predictor.SubmitLocatedPose(
                PoseAtYaw(0f), k_Time0, k_Arrival0);
            predictor.SubmitLocatedPose(
                PoseAtYaw(90f), k_Time1, k_Arrival1);

            Assert.That(
                predictor.Diagnostics.AngularVelocityRadians.magnitude,
                Is.LessThanOrEqualTo(90f * Mathf.Deg2Rad + 1e-4f));
            float predictedAngle = Quaternion.Angle(
                PoseAtYaw(90f).rotation,
                predictor.Evaluate(k_Arrival1 + 0.02).Pose.rotation);
            Assert.That(predictedAngle, Is.LessThanOrEqualTo(1.801f));
        }

        private static TimestampedPosePredictor CreatePredictor()
        {
            return new TimestampedPosePredictor(TestSettings());
        }

        private static PosePredictionSettings ExperimentalTestSettings()
        {
            PosePredictionSettings settings =
                PosePredictionSettings.ExperimentalAcceleration;
            settings.LinearVelocityResponseHz = 1000f;
            settings.AngularVelocityResponseHz = 1000f;
            settings.AccelerationResponseHz = 1000f;
            settings.StationaryLinearSpeedThreshold = 0.0001f;
            settings.StationaryAngularSpeedDegreesThreshold = 0.001f;
            settings.AccelerationDeadZoneMetersPerSecondSquared = 0.001f;
            settings.SnapDistanceMeters = 10f;
            settings.SnapAngleDegrees = 180f;
            settings.PositionCorrectionTauSeconds = 0f;
            settings.RotationCorrectionTauSeconds = 0f;
            return settings;
        }

        private static PosePredictionSettings FilteredTestSettings()
        {
            PosePredictionSettings settings =
                PosePredictionSettings.ExperimentalFiltered;
            settings.SnapDistanceMeters = 10f;
            settings.SnapAngleDegrees = 180f;
            settings.PositionCorrectionTauSeconds = 0f;
            settings.RotationCorrectionTauSeconds = 0f;
            return settings;
        }

        private static PosePredictionSettings TestSettings()
        {
            PosePredictionSettings settings = PosePredictionSettings.Default;
            settings.LinearVelocityResponseHz = 1000f;
            settings.AngularVelocityResponseHz = 1000f;
            settings.StationaryLinearSpeedThreshold = 0.0001f;
            settings.StationaryAngularSpeedDegreesThreshold = 0.001f;
            settings.SnapDistanceMeters = 10f;
            settings.SnapAngleDegrees = 180f;
            settings.PositionCorrectionTauSeconds = 0f;
            settings.RotationCorrectionTauSeconds = 0f;
            return settings;
        }

        private static void SubmitTranslationSequence(
            TimestampedPosePredictor predictor)
        {
            predictor.SubmitLocatedPose(
                new Pose(Vector3.zero, Quaternion.identity),
                k_Time0,
                k_Arrival0);
            predictor.SubmitLocatedPose(
                new Pose(new Vector3(0.03f, 0f, 0f), Quaternion.identity),
                k_Time1,
                k_Arrival1);
            predictor.SubmitLocatedPose(
                new Pose(new Vector3(0.06f, 0f, 0f), Quaternion.identity),
                k_Time2,
                k_Arrival2);
        }

        private static void SubmitStationaryNoiseSequence(
            TimestampedPosePredictor predictor)
        {
            SubmitPosition(predictor, 0f, k_Time0, k_Arrival0);
            SubmitPosition(predictor, 0.02f, k_Time1, k_Arrival1);
            SubmitPosition(predictor, -0.02f, k_Time2, k_Arrival2);
        }

        private static void SubmitAcceleratingSequence(
            TimestampedPosePredictor predictor)
        {
            SubmitPosition(
                predictor,
                ConstantAccelerationPosition(9f, 0f),
                k_Time0,
                k_Arrival0);
            SubmitPosition(
                predictor,
                ConstantAccelerationPosition(9f, 1f / 30f),
                k_Time1,
                k_Arrival1);
            SubmitPosition(
                predictor,
                ConstantAccelerationPosition(9f, 2f / 30f),
                k_Time2,
                k_Arrival2);
        }

        private static float ConstantAccelerationPosition(
            float acceleration,
            float timeSeconds)
        {
            return 0.5f * acceleration * timeSeconds * timeSeconds;
        }

        private static void SubmitPosition(
            TimestampedPosePredictor predictor,
            float positionX,
            long timestamp,
            double arrival)
        {
            predictor.SubmitLocatedPose(
                new Pose(
                    new Vector3(positionX, 0f, 0f),
                    Quaternion.identity),
                timestamp,
                arrival);
        }

        private static Pose PoseAtYaw(float degrees)
        {
            return new Pose(
                Vector3.zero,
                Quaternion.Euler(0f, degrees, 0f));
        }
    }
}
