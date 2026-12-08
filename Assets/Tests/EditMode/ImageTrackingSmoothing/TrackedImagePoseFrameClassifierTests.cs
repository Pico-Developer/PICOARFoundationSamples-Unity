using NUnit.Framework;

namespace ImageTrackingSmoothing.Tests
{
    public sealed class TrackedImagePoseFrameClassifierTests
    {
        [Test]
        public void ClassifyFrameBuildFailure_AllInputsValid_ReturnsNone()
        {
            TrackedImagePoseFrameInvalidReason reason =
                TrackedImagePoseSmoother.ClassifyFrameBuildFailure(
                    true,
                    true,
                    true,
                    true,
                    true,
                    true,
                    true,
                    true);

            Assert.That(
                reason,
                Is.EqualTo(TrackedImagePoseFrameInvalidReason.None));
        }

        [Test]
        public void
            ClassifyFrameBuildFailure_TrackableNotRegistered_ReturnsRegistrationFailure()
        {
            TrackedImagePoseFrameInvalidReason reason =
                TrackedImagePoseSmoother.ClassifyFrameBuildFailure(
                    true,
                    true,
                    false,
                    true,
                    true,
                    true,
                    true,
                    true);

            Assert.That(
                reason,
                Is.EqualTo(
                    TrackedImagePoseFrameInvalidReason
                        .TrackableNotRegistered));
        }

        [Test]
        public void
            ClassifyFrameBuildFailure_SubsystemStopped_ReturnsSubsystemFailure()
        {
            TrackedImagePoseFrameInvalidReason reason =
                TrackedImagePoseSmoother.ClassifyFrameBuildFailure(
                    true,
                    true,
                    true,
                    false,
                    true,
                    true,
                    true,
                    true);

            Assert.That(
                reason,
                Is.EqualTo(
                    TrackedImagePoseFrameInvalidReason
                        .SubsystemNotRunning));
        }

        [Test]
        public void
            ClassifyFrameBuildFailure_SourceNotTracking_ReturnsTrackingFailure()
        {
            TrackedImagePoseFrameInvalidReason reason =
                TrackedImagePoseSmoother.ClassifyFrameBuildFailure(
                    true,
                    true,
                    true,
                    true,
                    true,
                    false,
                    true,
                    true);

            Assert.That(
                reason,
                Is.EqualTo(
                    TrackedImagePoseFrameInvalidReason.SourceNotTracking));
        }

        [Test]
        public void
            ClassifyFrameBuildFailure_MetadataUnavailable_ReturnsMetadataFailure()
        {
            TrackedImagePoseFrameInvalidReason reason =
                TrackedImagePoseSmoother.ClassifyFrameBuildFailure(
                    true,
                    true,
                    true,
                    true,
                    true,
                    true,
                    false,
                    true);

            Assert.That(
                reason,
                Is.EqualTo(
                    TrackedImagePoseFrameInvalidReason
                        .MetadataUnavailable));
        }

        [Test]
        public void
            ClassifyFrameBuildFailure_InvalidPose_ReturnsPoseFailure()
        {
            TrackedImagePoseFrameInvalidReason reason =
                TrackedImagePoseSmoother.ClassifyFrameBuildFailure(
                    true,
                    true,
                    true,
                    true,
                    true,
                    true,
                    true,
                    false);

            Assert.That(
                reason,
                Is.EqualTo(
                    TrackedImagePoseFrameInvalidReason.InvalidPose));
        }
    }
}
