using System.Reflection;
using NUnit.Framework;
using UnityEngine;

namespace ImageTrackingSmoothing.Tests
{
    public sealed class TimestampedPosePredictorSafetyTests
    {
        private const long k_StepNs = 33333333L;
        private const double k_StepSeconds = 1.0 / 30.0;

        [Test]
        public void NewObservation_PreservesDisplayedPoseAtSameLocalTime()
        {
            TimestampedPosePredictor predictor = CreatePredictor();
            Submit(predictor, 0f, 0f, 0, 1.0);
            Submit(predictor, 0.03f, 3f, 1, 1.0 + k_StepSeconds);
            double nextArrival = 1.0 + 2.0 * k_StepSeconds;
            PosePredictionResult before = predictor.Evaluate(nextArrival);

            PosePredictionSubmitStatus status =
                Submit(predictor, 0.055f, 5f, 2, nextArrival);
            PosePredictionResult after = predictor.Evaluate(nextArrival);

            Assert.That(
                status,
                Is.EqualTo(PosePredictionSubmitStatus.NewObservation));
            Assert.That(
                Vector3.Distance(before.Pose.position, after.Pose.position),
                Is.LessThan(1e-5f));
            Assert.That(
                Quaternion.Angle(before.Pose.rotation, after.Pose.rotation),
                Is.LessThan(0.01f));
        }

        [Test]
        public void SmallResidual_ConvergesOverSubsequentRenderFrames()
        {
            TimestampedPosePredictor predictor = CreatePredictor();
            Submit(predictor, 0f, 0f, 0, 2.0);
            Submit(predictor, 0.03f, 0f, 1, 2.0 + k_StepSeconds);
            double nextArrival = 2.0 + 2.0 * k_StepSeconds;
            Submit(predictor, 0.055f, 0f, 2, nextArrival);

            PosePredictionResult atArrival = predictor.Evaluate(nextArrival);
            PosePredictionResult later =
                predictor.Evaluate(nextArrival + 0.03);
            float expectedBaseLater =
                0.055f
                + predictor.Diagnostics.LinearVelocity.x * 0.03f;
            float initialError = Mathf.Abs(
                atArrival.Pose.position.x - 0.055f);
            float laterError = Mathf.Abs(
                later.Pose.position.x - expectedBaseLater);

            Assert.That(atArrival.Mode, Is.EqualTo(PosePredictionMode.Corrected));
            Assert.That(laterError, Is.LessThan(initialError));
            Assert.That(laterError, Is.GreaterThan(0f));
        }

        [Test]
        public void LargeResidual_SnapsAndClearsVelocity()
        {
            TimestampedPosePredictor predictor = CreatePredictor();
            Submit(predictor, 0f, 0f, 0, 3.0);
            Submit(predictor, 0.02f, 2f, 1, 3.0 + k_StepSeconds);
            double nextArrival = 3.0 + 2.0 * k_StepSeconds;

            PosePredictionSubmitStatus status =
                Submit(predictor, 0.2f, 45f, 2, nextArrival);
            PosePredictionResult result =
                predictor.Evaluate(nextArrival + 0.02);

            Assert.That(
                status,
                Is.EqualTo(PosePredictionSubmitStatus.DiscontinuityReset));
            Assert.That(result.Mode, Is.EqualTo(PosePredictionMode.Measured));
            Assert.That(result.PredictionHorizonSeconds, Is.EqualTo(0f));
            Assert.That(
                predictor.Diagnostics.LinearVelocity.magnitude,
                Is.LessThan(1e-6f));
            Assert.That(
                predictor.Diagnostics.AngularVelocityRadians.magnitude,
                Is.LessThan(1e-6f));
            Assert.That(result.Pose.position.x, Is.EqualTo(0.2f).Within(1e-6f));
        }

        [Test]
        public void
            SecondObservationAtConfiguredMaxLinearSpeed_EstablishesMotion()
        {
            PosePredictionSettings settings = Settings();
            settings.MaxLinearSpeedMetersPerSecond = 2f;
            var predictor = new TimestampedPosePredictor(settings);
            Submit(predictor, 0f, 0f, 0, 3.5);
            float positionAtMaxSpeed = 2f * (float)k_StepSeconds;

            PosePredictionSubmitStatus status = Submit(
                predictor,
                positionAtMaxSpeed,
                0f,
                1,
                3.5 + k_StepSeconds);

            Assert.That(
                status,
                Is.EqualTo(PosePredictionSubmitStatus.NewObservation));
            Assert.That(
                predictor.Diagnostics.LinearVelocity.magnitude,
                Is.EqualTo(2f).Within(0.001f));
        }

        [Test]
        public void
            SecondObservationAtConfiguredMaxAngularSpeed_EstablishesMotion()
        {
            PosePredictionSettings settings = Settings();
            settings.MaxAngularSpeedDegreesPerSecond = 720f;
            var predictor = new TimestampedPosePredictor(settings);
            Submit(predictor, 0f, 0f, 0, 3.75);
            float angleAtMaxSpeed = 720f * (float)k_StepSeconds;

            PosePredictionSubmitStatus status = Submit(
                predictor,
                0f,
                angleAtMaxSpeed,
                1,
                3.75 + k_StepSeconds);

            Assert.That(
                status,
                Is.EqualTo(PosePredictionSubmitStatus.NewObservation));
            Assert.That(
                predictor.Diagnostics.AngularVelocityRadians.magnitude,
                Is.EqualTo(720f * Mathf.Deg2Rad).Within(0.001f));
        }

        [Test]
        public void RotationCorrection_UsesShortestPath()
        {
            TimestampedPosePredictor predictor = CreatePredictor();
            Submit(predictor, 0f, 170f, 0, 4.0);
            Submit(predictor, 0f, 175f, 1, 4.0 + k_StepSeconds);
            double nextArrival = 4.0 + 2.0 * k_StepSeconds;
            PosePredictionResult before = predictor.Evaluate(nextArrival);
            Quaternion equivalentMeasurement =
                Quaternion.Euler(0f, -179f, 0f);
            equivalentMeasurement = new Quaternion(
                -equivalentMeasurement.x,
                -equivalentMeasurement.y,
                -equivalentMeasurement.z,
                -equivalentMeasurement.w);

            predictor.SubmitLocatedPose(
                new Pose(Vector3.zero, equivalentMeasurement),
                TimestampForStep(2),
                nextArrival);
            PosePredictionResult after = predictor.Evaluate(nextArrival);

            Assert.That(
                Quaternion.Angle(before.Pose.rotation, after.Pose.rotation),
                Is.LessThan(0.01f));
            Assert.That(
                predictor.Diagnostics.LastRotationResidualDegrees,
                Is.LessThan(20f));
        }

        [Test]
        public void SuddenStop_ClearsVelocityWithoutOvershootGrowth()
        {
            TimestampedPosePredictor predictor = CreatePredictor();
            Submit(predictor, 0f, 0f, 0, 5.0);
            Submit(predictor, 0.03f, 0f, 1, 5.0 + k_StepSeconds);
            Submit(predictor, 0.06f, 0f, 2, 5.0 + 2.0 * k_StepSeconds);
            double stopArrival = 5.0 + 3.0 * k_StepSeconds;

            Submit(predictor, 0.06f, 0f, 3, stopArrival);
            PosePredictionResult atStop = predictor.Evaluate(stopArrival);
            PosePredictionResult later = predictor.Evaluate(stopArrival + 0.03);

            Assert.That(
                predictor.Diagnostics.LinearVelocity.magnitude,
                Is.LessThan(1e-6f));
            Assert.That(
                later.Pose.position.x,
                Is.LessThanOrEqualTo(atStop.Pose.position.x + 1e-6f));
            Assert.That(
                later.Pose.position.x,
                Is.GreaterThanOrEqualTo(0.06f - 1e-6f));
        }

        [Test]
        public void VelocityReversal_DoesNotContinueOldDirection()
        {
            PosePredictionSettings settings = Settings();
            settings.SnapDistanceMeters = 0.1f;
            var predictor = new TimestampedPosePredictor(settings);
            Submit(predictor, 0f, 0f, 0, 6.0);
            Submit(predictor, 0.03f, 0f, 1, 6.0 + k_StepSeconds);
            Submit(predictor, 0.06f, 0f, 2, 6.0 + 2.0 * k_StepSeconds);
            double reverseArrival = 6.0 + 3.0 * k_StepSeconds;

            Submit(predictor, 0.05f, 0f, 3, reverseArrival);
            PosePredictionResult atReverse =
                predictor.Evaluate(reverseArrival);
            PosePredictionResult later =
                predictor.Evaluate(reverseArrival + 0.02);

            Assert.That(
                predictor.Diagnostics.LinearVelocity.x,
                Is.LessThan(0f));
            Assert.That(
                later.Pose.position.x,
                Is.LessThan(atReverse.Pose.position.x));
        }

        [Test]
        public void ExperimentalBraking_DoesNotIntegratePastZeroSpeed()
        {
            PosePredictionSettings settings =
                ExperimentalSafetySettings();
            settings.AccelerationSamplesForFullConfidence = 1;
            var predictor = new TimestampedPosePredictor(settings);
            Submit(predictor, 0f, 0f, 0, 6.5);
            Submit(predictor, 0.03f, 0f, 1, 6.5 + k_StepSeconds);
            Submit(predictor, 0.045f, 0f, 2, 6.5 + 2 * k_StepSeconds);
            PosePredictionResult atObservation = predictor.Evaluate(
                6.5 + 2 * k_StepSeconds);

            PosePredictionResult later = predictor.Evaluate(
                6.5 + 2 * k_StepSeconds + 0.05);

            Assert.That(
                predictor.Diagnostics.AccelerationState,
                Is.EqualTo(AccelerationMotionState.Braking));
            Assert.That(
                later.Pose.position.x,
                Is.GreaterThanOrEqualTo(
                    0.045f - 1e-6f));
            Assert.That(
                later.Pose.position.x,
                Is.LessThanOrEqualTo(0.061f));
        }

        [Test]
        public void ExperimentalSuddenStop_ClearsAccelerationContribution()
        {
            TimestampedPosePredictor predictor =
                new TimestampedPosePredictor(
                    ExperimentalSafetySettings());
            Submit(predictor, 0f, 0f, 0, 6.75);
            Submit(predictor, 0.01f, 0f, 1, 6.75 + k_StepSeconds);
            Submit(predictor, 0.03f, 0f, 2, 6.75 + 2 * k_StepSeconds);
            predictor.Evaluate(6.75 + 2 * k_StepSeconds + 0.02);
            Assert.That(
                predictor.Diagnostics.AccelerationContribution.magnitude,
                Is.GreaterThan(0f));

            Submit(
                predictor,
                0.03f,
                0f,
                3,
                6.75 + 3 * k_StepSeconds);
            PosePredictionResult stopped = predictor.Evaluate(
                6.75 + 3 * k_StepSeconds + 0.02);

            Assert.That(
                predictor.Diagnostics.AccelerationState,
                Is.EqualTo(AccelerationMotionState.Stationary));
            Assert.That(
                predictor.Diagnostics.AccelerationContribution,
                Is.EqualTo(Vector3.zero));
            Assert.That(
                stopped.Pose.position.x,
                Is.LessThanOrEqualTo(0.03f + 0.005001f));
        }

        [Test]
        public void ExperimentalReversal_ClearsOldDirectionAcceleration()
        {
            TimestampedPosePredictor predictor =
                new TimestampedPosePredictor(
                    ExperimentalSafetySettings());
            Submit(predictor, 0f, 0f, 0, 6.9);
            Submit(predictor, 0.01f, 0f, 1, 6.9 + k_StepSeconds);
            Submit(predictor, 0.03f, 0f, 2, 6.9 + 2 * k_StepSeconds);

            Submit(
                predictor,
                0.02f,
                0f,
                3,
                6.9 + 3 * k_StepSeconds);
            PosePredictionResult atReverse = predictor.Evaluate(
                6.9 + 3 * k_StepSeconds);
            PosePredictionResult later = predictor.Evaluate(
                6.9 + 3 * k_StepSeconds + 0.02);

            Assert.That(
                predictor.Diagnostics.AccelerationState,
                Is.EqualTo(AccelerationMotionState.ReversalGuard));
            Assert.That(
                predictor.Diagnostics.AccelerationContribution,
                Is.EqualTo(Vector3.zero));
            Assert.That(
                later.Pose.position.x,
                Is.LessThan(atReverse.Pose.position.x));
        }

        [Test]
        public void ObservationGapBeyondMaximum_ResetsVelocity()
        {
            TimestampedPosePredictor predictor = CreatePredictor();
            Submit(predictor, 0f, 0f, 0, 7.0);
            Submit(predictor, 0.03f, 0f, 1, 7.0 + k_StepSeconds);
            long lateTimestamp = TimestampForStep(1) + 200000000L;
            var latePose = new Pose(
                new Vector3(0.04f, 0f, 0f),
                Quaternion.identity);

            PosePredictionSubmitStatus status =
                predictor.SubmitLocatedPose(latePose, lateTimestamp, 7.25);
            PosePredictionResult result = predictor.Evaluate(7.27);

            Assert.That(
                status,
                Is.EqualTo(PosePredictionSubmitStatus.DiscontinuityReset));
            Assert.That(result.Mode, Is.EqualTo(PosePredictionMode.Measured));
            Assert.That(result.PredictionHorizonSeconds, Is.EqualTo(0f));
            Assert.That(
                predictor.Diagnostics.LinearVelocity.magnitude,
                Is.LessThan(1e-6f));
        }

        [Test]
        public void StaleTimeout_StopsPredictionAndReturnsHeld()
        {
            TimestampedPosePredictor predictor = CreatePredictor();
            Submit(predictor, 0f, 0f, 0, 8.0);
            Submit(predictor, 0.03f, 0f, 1, 8.0 + k_StepSeconds);
            PosePredictionResult atLimit =
                predictor.Evaluate(8.0 + k_StepSeconds + 0.1);
            PosePredictionResult stale =
                predictor.Evaluate(8.0 + k_StepSeconds + 0.2);

            Assert.That(stale.Mode, Is.EqualTo(PosePredictionMode.Held));
            Assert.That(
                stale.Pose.position.x,
                Is.EqualTo(atLimit.Pose.position.x).Within(1e-5f));
            Assert.That(
                stale.PredictionHorizonSeconds,
                Is.LessThanOrEqualTo(
                    PosePredictionSettings.Default
                        .HardMaxPredictionHorizonSeconds));
        }

        [Test]
        public void
            SuspendPrediction_HoldsLastDisplayedPoseWithoutClearingHistory()
        {
            TimestampedPosePredictor predictor = CreatePredictor();
            Submit(predictor, 0f, 0f, 0, 8.0);
            Submit(predictor, 0.03f, 0f, 1, 8.0 + k_StepSeconds);
            double suspensionTime = 8.0 + 2.0 * k_StepSeconds;
            PosePredictionResult displayed =
                predictor.Evaluate(suspensionTime);
            Vector3 velocity = predictor.Diagnostics.LinearVelocity;
            int acceptedBefore =
                predictor.AcceptedObservationCount;

            MethodInfo suspend = typeof(TimestampedPosePredictor).GetMethod(
                "SuspendPrediction",
                BindingFlags.Instance
                | BindingFlags.Public
                | BindingFlags.NonPublic);
            Assert.That(suspend, Is.Not.Null);
            suspend.Invoke(predictor, new object[] { suspensionTime });

            PosePredictionResult held =
                predictor.Evaluate(suspensionTime + 0.15);

            Assert.That(held.Mode, Is.EqualTo(PosePredictionMode.Held));
            Assert.That(held.PredictionHorizonSeconds, Is.EqualTo(0f));
            Assert.That(
                Vector3.Distance(held.Pose.position, displayed.Pose.position),
                Is.LessThan(1e-6f));
            Assert.That(
                Quaternion.Angle(held.Pose.rotation, displayed.Pose.rotation),
                Is.LessThan(0.001f));
            Assert.That(
                predictor.AcceptedObservationCount,
                Is.EqualTo(acceptedBefore));
            Assert.That(
                Vector3.Distance(
                    predictor.Diagnostics.LinearVelocity,
                    velocity),
                Is.LessThan(1e-6f));
        }

        [Test]
        public void
            SuspensionRecovery_LargeResidual_DoesNotSnapToMeasuredPose()
        {
            TimestampedPosePredictor predictor = CreatePredictor();
            Submit(predictor, 0f, 0f, 0, 8.1);
            Submit(
                predictor,
                0.03f,
                0f,
                1,
                8.1 + k_StepSeconds);
            double suspensionTime = 8.1 + 2.0 * k_StepSeconds;
            predictor.SuspendPrediction(suspensionTime);
            PosePredictionResult held =
                predictor.Evaluate(suspensionTime + 0.1);

            PosePredictionSubmitStatus status =
                Submit(
                    predictor,
                    0.5f,
                    0f,
                    2,
                    suspensionTime + 0.12);
            PosePredictionResult recovered =
                predictor.Evaluate(suspensionTime + 0.12);

            Assert.That(
                status,
                Is.EqualTo(PosePredictionSubmitStatus.NewObservation));
            Assert.That(
                recovered.Mode,
                Is.EqualTo(PosePredictionMode.Corrected));
            Assert.That(
                Vector3.Distance(
                    recovered.Pose.position,
                    held.Pose.position),
                Is.LessThan(
                    Vector3.Distance(
                        recovered.Pose.position,
                        new Vector3(0.5f, 0f, 0f))));
        }

        [Test]
        public void StationaryPoseAfterStaleTimeout_ReturnsHeld()
        {
            TimestampedPosePredictor predictor = CreatePredictor();
            Submit(predictor, 0.2f, 10f, 0, 8.5);
            Submit(
                predictor,
                0.2f,
                10f,
                1,
                8.5 + k_StepSeconds);

            PosePredictionResult stale =
                predictor.Evaluate(8.5 + k_StepSeconds + 0.2);

            Assert.That(stale.Mode, Is.EqualTo(PosePredictionMode.Held));
            Assert.That(stale.PredictionHorizonSeconds, Is.EqualTo(0f));
            Assert.That(
                stale.Pose.position.x,
                Is.EqualTo(0.2f).Within(1e-6f));
        }

        [Test]
        public void Invalidation_ClearPreventsFurtherPrediction()
        {
            TimestampedPosePredictor predictor = CreatePredictor();
            Submit(predictor, 0f, 0f, 0, 9.0);
            Submit(predictor, 0.03f, 0f, 1, 9.0 + k_StepSeconds);

            predictor.Invalidate();
            PosePredictionResult result = predictor.Evaluate(9.1);

            Assert.That(result.HasPose, Is.False);
            Assert.That(result.Mode, Is.EqualTo(PosePredictionMode.Invalid));
            Assert.That(predictor.AcceptedObservationCount, Is.EqualTo(0));
            Assert.That(
                predictor.Diagnostics.LinearVelocity.magnitude,
                Is.LessThan(1e-6f));
        }

        [Test]
        public void Reacquisition_StartsFromMeasuredPose()
        {
            TimestampedPosePredictor predictor = CreatePredictor();
            Submit(predictor, 0f, 0f, 0, 10.0);
            Submit(predictor, 0.03f, 0f, 1, 10.0 + k_StepSeconds);
            predictor.Invalidate();
            var reacquired = new Pose(
                new Vector3(-0.2f, 0.1f, 0.5f),
                Quaternion.Euler(0f, 40f, 0f));

            PosePredictionSubmitStatus status =
                predictor.SubmitLocatedPose(
                    reacquired,
                    500000000L,
                    10.2);
            PosePredictionResult result = predictor.Evaluate(10.25);

            Assert.That(
                status,
                Is.EqualTo(PosePredictionSubmitStatus.Initialized));
            Assert.That(result.Mode, Is.EqualTo(PosePredictionMode.Measured));
            Assert.That(result.PredictionHorizonSeconds, Is.EqualTo(0f));
            Assert.That(
                Vector3.Distance(result.Pose.position, reacquired.position),
                Is.LessThan(1e-6f));
        }

        private static TimestampedPosePredictor CreatePredictor()
        {
            return new TimestampedPosePredictor(Settings());
        }

        private static PosePredictionSettings Settings()
        {
            PosePredictionSettings settings = PosePredictionSettings.Default;
            settings.LinearVelocityResponseHz = 1000f;
            settings.AngularVelocityResponseHz = 1000f;
            settings.StationaryLinearSpeedThreshold = 0.0001f;
            settings.StationaryAngularSpeedDegreesThreshold = 0.001f;
            return settings;
        }

        private static PosePredictionSettings ExperimentalSafetySettings()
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

        private static PosePredictionSubmitStatus Submit(
            TimestampedPosePredictor predictor,
            float positionX,
            float yawDegrees,
            int step,
            double arrivalTime)
        {
            return predictor.SubmitLocatedPose(
                new Pose(
                    new Vector3(positionX, 0f, 0f),
                    Quaternion.Euler(0f, yawDegrees, 0f)),
                TimestampForStep(step),
                arrivalTime);
        }

        private static long TimestampForStep(int step)
        {
            return 100000000L + k_StepNs * step;
        }
    }
}
