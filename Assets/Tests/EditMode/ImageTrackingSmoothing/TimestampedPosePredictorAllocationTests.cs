using System;
using NUnit.Framework;
using UnityEngine;

namespace ImageTrackingSmoothing.Tests
{
    public sealed class TimestampedPosePredictorAllocationTests
    {
        [TestCase(false)]
        [TestCase(true)]
        [TestCase(true, true)]
        public void SubmitAndEvaluate_AfterWarmupAllocateNoManagedMemory(
            bool useAcceleration,
            bool useFiltered = false)
        {
            PosePredictionSettings settings = useFiltered
                ? PosePredictionSettings.ExperimentalFiltered
                : useAcceleration
                    ? PosePredictionSettings.ExperimentalAcceleration
                    : PosePredictionSettings.Default;
            settings.SnapDistanceMeters = 10f;
            settings.SnapAngleDegrees = 180f;
            var predictor = new TimestampedPosePredictor(settings);
            long timestamp = 100000000L;
            double localTime = 1.0;

            for (int index = 0; index < 16; index++)
            {
                SubmitIteration(
                    predictor,
                    index,
                    ref timestamp,
                    ref localTime);
            }

            GC.GetAllocatedBytesForCurrentThread();
            long before = GC.GetAllocatedBytesForCurrentThread();

            for (int index = 16; index < 1016; index++)
            {
                SubmitIteration(
                    predictor,
                    index,
                    ref timestamp,
                    ref localTime);
            }

            long after = GC.GetAllocatedBytesForCurrentThread();

            Assert.That(after - before, Is.EqualTo(0L));
        }

        private static void SubmitIteration(
            TimestampedPosePredictor predictor,
            int index,
            ref long timestamp,
            ref double localTime)
        {
            timestamp += 33333333L;
            localTime += 1.0 / 30.0;
            var pose = new Pose(
                new Vector3(index * 0.001f, 0f, 0f),
                Quaternion.Euler(0f, index * 0.1f, 0f));
            predictor.SubmitLocatedPose(
                pose,
                timestamp,
                localTime);
            predictor.Evaluate(localTime + 1.0 / 90.0);
            predictor.SubmitLocatedPose(
                pose,
                timestamp,
                localTime + 1.0 / 90.0);
            predictor.Evaluate(localTime + 2.0 / 90.0);
        }
    }
}
