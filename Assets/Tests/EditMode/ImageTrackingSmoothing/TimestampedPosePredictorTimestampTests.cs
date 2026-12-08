using NUnit.Framework;
using UnityEngine;

namespace ImageTrackingSmoothing.Tests
{
    public sealed class TimestampedPosePredictorTimestampTests
    {
        [Test]
        public void FirstNonZeroTimestamp_InitializesMeasuredPose()
        {
            var predictor =
                new TimestampedPosePredictor(PosePredictionSettings.Default);
            var pose = new Pose(
                new Vector3(0.25f, -0.1f, 1.2f),
                Quaternion.Euler(0f, 15f, 0f));

            PosePredictionSubmitStatus status =
                predictor.SubmitLocatedPose(pose, 100000000L, 1.0);
            PosePredictionResult result = predictor.Evaluate(1.0);

            Assert.That(
                status,
                Is.EqualTo(PosePredictionSubmitStatus.Initialized));
            Assert.That(predictor.AcceptedObservationCount, Is.EqualTo(1));
            Assert.That(result.HasPose, Is.True);
            Assert.That(result.Mode, Is.EqualTo(PosePredictionMode.Measured));
            Assert.That(result.SourceEntityTimestampNs, Is.EqualTo(100000000L));
            AssertVectorEqual(result.Pose.position, pose.position);
            Assert.That(
                Quaternion.Angle(result.Pose.rotation, pose.rotation),
                Is.LessThan(0.001f));
            Assert.That(result.PredictionHorizonSeconds, Is.EqualTo(0f));
        }

        [Test]
        public void
            RepeatedTimestamp_RefreshesLocatedPoseWithoutAcceptingObservation()
        {
            var predictor =
                new TimestampedPosePredictor(PosePredictionSettings.Default);
            predictor.SubmitLocatedPose(
                new Pose(Vector3.zero, Quaternion.identity),
                100000000L,
                1.0);
            predictor.SubmitLocatedPose(
                new Pose(new Vector3(0.03f, 0f, 0f), Quaternion.identity),
                133333333L,
                1.033333333);
            PosePredictionResult before = predictor.Evaluate(1.044444444);
            Vector3 velocityBefore = predictor.Diagnostics.LinearVelocity;

            PosePredictionSubmitStatus repeatedStatus =
                predictor.SubmitLocatedPose(
                    new Pose(new Vector3(0.04f, 0f, 0f), Quaternion.identity),
                    133333333L,
                    1.044444444);
            PosePredictionResult after = predictor.Evaluate(1.044444444);

            Assert.That(
                repeatedStatus,
                Is.EqualTo(PosePredictionSubmitStatus.RepeatedTimestamp));
            Assert.That(predictor.AcceptedObservationCount, Is.EqualTo(2));
            Assert.That(
                after.Pose.position.x - before.Pose.position.x,
                Is.EqualTo(0.01f).Within(1e-5f));
            AssertVectorEqual(
                predictor.Diagnostics.LinearVelocity,
                velocityBefore);
        }

        [Test]
        public void RepeatedTimestamp_DoesNotChangeEstimatedVelocity()
        {
            var predictor =
                new TimestampedPosePredictor(PosePredictionSettings.Default);
            predictor.SubmitLocatedPose(
                new Pose(Vector3.zero, Quaternion.identity),
                100000000L,
                2.0);
            predictor.SubmitLocatedPose(
                new Pose(new Vector3(0.02f, 0f, 0f), Quaternion.identity),
                133333333L,
                2.033333333);
            Vector3 velocityBefore = predictor.Diagnostics.LinearVelocity;

            predictor.SubmitLocatedPose(
                new Pose(new Vector3(0.021f, 0f, 0f), Quaternion.identity),
                133333333L,
                2.044444444);

            Assert.That(predictor.AcceptedObservationCount, Is.EqualTo(2));
            AssertVectorEqual(
                predictor.Diagnostics.LinearVelocity,
                velocityBefore);
        }

        [Test]
        public void
            RepeatedTimestamp_DoesNotAdvanceAccelerationConfidence()
        {
            PosePredictionSettings settings =
                PosePredictionSettings.ExperimentalAcceleration;
            settings.LinearVelocityResponseHz = 1000f;
            settings.AccelerationResponseHz = 1000f;
            settings.AccelerationDeadZoneMetersPerSecondSquared = 0.001f;
            settings.SnapDistanceMeters = 10f;
            settings.PositionCorrectionTauSeconds = 0f;
            var predictor = new TimestampedPosePredictor(settings);
            predictor.SubmitLocatedPose(
                new Pose(Vector3.zero, Quaternion.identity),
                100000000L,
                1.0);
            predictor.SubmitLocatedPose(
                new Pose(new Vector3(0.01f, 0f, 0f), Quaternion.identity),
                133333333L,
                1.0 + 1.0 / 30.0);
            predictor.SubmitLocatedPose(
                new Pose(new Vector3(0.03f, 0f, 0f), Quaternion.identity),
                166666666L,
                1.0 + 2.0 / 30.0);
            float confidenceBefore =
                predictor.Diagnostics.AccelerationConfidence;

            predictor.SubmitLocatedPose(
                new Pose(new Vector3(0.031f, 0f, 0f), Quaternion.identity),
                166666666L,
                1.0 + 2.0 / 30.0 + 1.0 / 90.0);

            Assert.That(
                predictor.Diagnostics.AccelerationConfidence,
                Is.EqualTo(confidenceBefore).Within(1e-7f));
        }

        [Test]
        public void NewIncreasingTimestamp_AcceptsNewObservation()
        {
            var predictor =
                new TimestampedPosePredictor(PosePredictionSettings.Default);
            predictor.SubmitLocatedPose(
                new Pose(Vector3.zero, Quaternion.identity),
                100000000L,
                3.0);

            PosePredictionSubmitStatus status =
                predictor.SubmitLocatedPose(
                    new Pose(new Vector3(0.01f, 0f, 0f), Quaternion.identity),
                    133333333L,
                    3.033333333);

            Assert.That(
                status,
                Is.EqualTo(PosePredictionSubmitStatus.NewObservation));
            Assert.That(predictor.AcceptedObservationCount, Is.EqualTo(2));
            Assert.That(
                predictor.Evaluate(3.033333333).SourceEntityTimestampNs,
                Is.EqualTo(133333333L));
        }

        [Test]
        public void ZeroTimestamp_DisablesPredictionAndUsesRawPose()
        {
            var predictor =
                new TimestampedPosePredictor(PosePredictionSettings.Default);
            predictor.SubmitLocatedPose(
                new Pose(Vector3.zero, Quaternion.identity),
                100000000L,
                4.0);
            predictor.SubmitLocatedPose(
                new Pose(new Vector3(0.02f, 0f, 0f), Quaternion.identity),
                133333333L,
                4.033333333);
            var raw = new Pose(
                new Vector3(0.5f, 0.1f, -0.2f),
                Quaternion.Euler(3f, 4f, 5f));

            PosePredictionSubmitStatus status =
                predictor.SubmitLocatedPose(raw, 0L, 4.044444444);
            PosePredictionResult zeroResult = predictor.Evaluate(4.077777777);

            Assert.That(
                status,
                Is.EqualTo(PosePredictionSubmitStatus.TimestampUnavailable));
            Assert.That(zeroResult.Mode, Is.EqualTo(PosePredictionMode.Measured));
            Assert.That(zeroResult.SourceEntityTimestampNs, Is.EqualTo(0L));
            Assert.That(zeroResult.PredictionHorizonSeconds, Is.EqualTo(0f));
            AssertVectorEqual(zeroResult.Pose.position, raw.position);
            AssertVectorEqual(
                predictor.Diagnostics.LinearVelocity,
                Vector3.zero);
        }

        [Test]
        public void DecreasingTimestamp_ResetsHistory()
        {
            var predictor =
                new TimestampedPosePredictor(PosePredictionSettings.Default);
            predictor.SubmitLocatedPose(
                new Pose(Vector3.zero, Quaternion.identity),
                100000000L,
                5.0);
            predictor.SubmitLocatedPose(
                new Pose(new Vector3(0.02f, 0f, 0f), Quaternion.identity),
                133333333L,
                5.033333333);
            var resetPose = new Pose(
                new Vector3(-0.3f, 0f, 0f),
                Quaternion.Euler(0f, 30f, 0f));

            PosePredictionSubmitStatus status =
                predictor.SubmitLocatedPose(resetPose, 90000000L, 5.05);
            PosePredictionResult result = predictor.Evaluate(5.08);

            Assert.That(
                status,
                Is.EqualTo(PosePredictionSubmitStatus.TimestampRollbackReset));
            Assert.That(predictor.AcceptedObservationCount, Is.EqualTo(1));
            Assert.That(result.Mode, Is.EqualTo(PosePredictionMode.Measured));
            Assert.That(result.PredictionHorizonSeconds, Is.EqualTo(0f));
            AssertVectorEqual(result.Pose.position, resetPose.position);
            AssertVectorEqual(
                predictor.Diagnostics.LinearVelocity,
                Vector3.zero);
        }

        [Test]
        public void EvaluateAtSameTime_IsIdempotent()
        {
            var predictor =
                new TimestampedPosePredictor(PosePredictionSettings.Default);
            predictor.SubmitLocatedPose(
                new Pose(Vector3.zero, Quaternion.identity),
                100000000L,
                6.0);
            predictor.SubmitLocatedPose(
                new Pose(new Vector3(0.03f, 0f, 0f), Quaternion.identity),
                133333333L,
                6.033333333);

            PosePredictionResult firstEvaluation =
                predictor.Evaluate(6.055555555);
            PosePredictionResult secondEvaluation =
                predictor.Evaluate(6.055555555);

            AssertVectorEqual(
                secondEvaluation.Pose.position,
                firstEvaluation.Pose.position);
            Assert.That(
                Quaternion.Angle(
                    secondEvaluation.Pose.rotation,
                    firstEvaluation.Pose.rotation),
                Is.LessThan(0.001f));
            Assert.That(
                secondEvaluation.PredictionHorizonSeconds,
                Is.EqualTo(firstEvaluation.PredictionHorizonSeconds)
                    .Within(1e-7f));
            Assert.That(predictor.AcceptedObservationCount, Is.EqualTo(2));
        }

        [Test]
        public void
            EvaluateForSourceAge_UsesDisplayAgeWithoutChangingLocalClock()
        {
            PosePredictionSettings settings = PosePredictionSettings.Default;
            settings.LinearVelocityResponseHz = 1000f;
            var predictor = new TimestampedPosePredictor(settings);
            predictor.SubmitLocatedPose(
                new Pose(Vector3.zero, Quaternion.identity),
                100000000L,
                1.0);
            predictor.SubmitLocatedPose(
                new Pose(new Vector3(0.03f, 0f, 0f), Quaternion.identity),
                133333333L,
                1.033333333);

            PosePredictionResult local =
                predictor.Evaluate(1.044444444);
            PosePredictionResult display =
                predictor.EvaluateForSourceAge(1.044444444, 0.03f);

            Assert.That(
                display.PredictionHorizonSeconds,
                Is.EqualTo(0.03f).Within(1e-6f));
            Assert.That(
                display.PredictionHorizonSeconds,
                Is.GreaterThan(local.PredictionHorizonSeconds));
            Assert.That(
                display.Pose.position.x,
                Is.GreaterThan(local.Pose.position.x));
        }

        [Test]
        public void PredictedDisplayTimeResolver_UsesSharedXrTimeDomain()
        {
            PosePredictionTiming timing =
                PredictedDisplayTimeResolver.Resolve(
                    200050.0,
                    200000000000L);

            Assert.That(timing.UsesPredictedDisplayTime, Is.True);
            Assert.That(
                timing.EntityToDisplayAgeSeconds,
                Is.EqualTo(0.05f).Within(1e-6f));
            Assert.That(
                timing.FallbackReason,
                Is.EqualTo(PredictedDisplayTimeFallbackReason.None));
        }

        [TestCase(
            0.0,
            200000000000L,
            PredictedDisplayTimeFallbackReason.InvalidDisplayTime)]
        [TestCase(
            200050.0,
            0L,
            PredictedDisplayTimeFallbackReason.EntityTimestampUnavailable)]
        [TestCase(
            199000.0,
            200000000000L,
            PredictedDisplayTimeFallbackReason.EntityTimestampInFuture)]
        [TestCase(
            200500.0,
            200000000000L,
            PredictedDisplayTimeFallbackReason.ImplausibleEntityAge)]
        public void PredictedDisplayTimeResolver_InvalidInputFallsBack(
            double displayTimeMilliseconds,
            long entityTimestampNs,
            PredictedDisplayTimeFallbackReason expectedReason)
        {
            PosePredictionTiming timing =
                PredictedDisplayTimeResolver.Resolve(
                    displayTimeMilliseconds,
                    entityTimestampNs);

            Assert.That(timing.UsesPredictedDisplayTime, Is.False);
            Assert.That(timing.FallbackReason, Is.EqualTo(expectedReason));
        }

        private static void AssertVectorEqual(
            Vector3 actual,
            Vector3 expected)
        {
            Assert.That(
                Vector3.Distance(actual, expected),
                Is.LessThan(1e-6f));
        }
    }
}
