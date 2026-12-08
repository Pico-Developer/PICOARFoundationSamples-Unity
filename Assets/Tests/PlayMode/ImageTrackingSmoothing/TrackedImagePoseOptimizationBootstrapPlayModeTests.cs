using System.Collections.Generic;
using System.Collections;
using System.Reflection;
using NUnit.Framework;
using UnityEngine;
using UnityEngine.TestTools;
using UnityEngine.XR.ARSubsystems;
using UnityEngine.XR.ARFoundation;

namespace ImageTrackingSmoothing.Tests
{
    public sealed class TrackedImagePoseOptimizationBootstrapPlayModeTests
    {
        private readonly List<GameObject> m_CreatedObjects =
            new List<GameObject>();

        [TearDown]
        public void TearDown()
        {
            foreach (GameObject createdObject in m_CreatedObjects)
            {
                if (createdObject != null)
                {
                    Object.DestroyImmediate(createdObject);
                }
            }

            m_CreatedObjects.Clear();
        }

        [Test]
        public void Defaults_UseStabilityFirstFilteredSettings()
        {
            TrackedImagePoseOptimizationBootstrap bootstrap =
                CreateBootstrap(out _);

            PosePredictionSettings settings =
                bootstrap.PredictionSettings;

            Assert.That(
                settings.LinearPredictionModel,
                Is.EqualTo(LinearPredictionModel.FilteredExperimental));
            Assert.That(
                settings.MaxPredictionHorizonSeconds,
                Is.EqualTo(1f / 60f));
            Assert.That(
                settings.HardMaxPredictionHorizonSeconds,
                Is.EqualTo(1f / 30f));
            Assert.That(
                settings.MaxLinearSpeedMetersPerSecond,
                Is.EqualTo(1.25f));
            Assert.That(settings.KalmanPositionNoiseMeters, Is.EqualTo(0.025f));
            Assert.That(
                settings.KalmanVelocityNoiseMetersPerSecond,
                Is.EqualTo(0.3f));
            Assert.That(
                settings.KalmanProcessNoiseMetersPerSecondSquared,
                Is.EqualTo(6f));
            Assert.That(
                settings.PositionCorrectionTauSeconds,
                Is.EqualTo(0.08f));
            Assert.That(
                settings.RotationCorrectionTauSeconds,
                Is.EqualTo(0.08f));
            Assert.That(settings.OneEuroMinCutoffHz, Is.EqualTo(1.2f));
            Assert.That(settings.OneEuroBeta, Is.EqualTo(0.15f));
        }

        [Test]
        public void SerializedZeroSettings_FallBackToFilteredSettings()
        {
            TrackedImagePoseOptimizationBootstrap bootstrap =
                CreateBootstrap(out _);
            FieldInfo settingsField =
                typeof(TrackedImagePoseOptimizationBootstrap).GetField(
                    "m_PredictionSettings",
                    BindingFlags.Instance | BindingFlags.NonPublic);
            Assert.That(settingsField, Is.Not.Null);
            settingsField.SetValue(bootstrap, default(PosePredictionSettings));

            PosePredictionSettings actual = bootstrap.PredictionSettings;

            Assert.That(
                actual.LinearPredictionModel,
                Is.EqualTo(LinearPredictionModel.FilteredExperimental));
            Assert.That(
                actual.KalmanPositionNoiseMeters,
                Is.EqualTo(0.025f));
        }

        [Test]
        public void StaticHint_SelectsZeroExtrapolationSettings()
        {
            TrackedImagePoseOptimizationBootstrap bootstrap =
                CreateBootstrap(out _);

            PosePredictionSettings moving =
                bootstrap.ResolvePredictionSettings(false);
            PosePredictionSettings fixedImage =
                bootstrap.ResolvePredictionSettings(true);

            Assert.That(
                moving.MaxPredictionHorizonSeconds,
                Is.EqualTo(1f / 60f));
            Assert.That(fixedImage.MaxPredictionHorizonSeconds, Is.Zero);
            Assert.That(fixedImage.HardMaxPredictionHorizonSeconds, Is.Zero);
            Assert.That(
                fixedImage.PositionCorrectionTauSeconds,
                Is.EqualTo(0.12f));
            Assert.That(
                fixedImage.KalmanProcessNoiseMetersPerSecondSquared,
                Is.EqualTo(2f));
        }

        [Test]
        public void ExplicitContentPrefab_TakesPrecedence()
        {
            TrackedImagePoseOptimizationBootstrap bootstrap =
                CreateBootstrap(out _);
            GameObject explicitPrefab = CreateGameObject("ExplicitContent");
            GameObject managerPrefab = CreateGameObject("ManagerContent");

            GameObject selected =
                TrackedImagePoseOptimizationBootstrap.ResolveContentPrefab(
                explicitPrefab,
                managerPrefab);

            Assert.That(selected, Is.SameAs(explicitPrefab));
        }

        [Test]
        public void EmptyExplicitPrefab_FallsBackToManagerPrefab()
        {
            TrackedImagePoseOptimizationBootstrap bootstrap =
                CreateBootstrap(out _);
            GameObject managerPrefab = CreateGameObject("ManagerContent");

            GameObject selected =
                TrackedImagePoseOptimizationBootstrap.ResolveContentPrefab(
                null,
                managerPrefab);

            Assert.That(selected, Is.SameAs(managerPrefab));
        }

        [Test]
        public void BothPrefabsEmpty_DoesNotSelectContent()
        {
            TrackedImagePoseOptimizationBootstrap bootstrap =
                CreateBootstrap(out _);

            GameObject selected =
                TrackedImagePoseOptimizationBootstrap.ResolveContentPrefab(
                null,
                null);

            Assert.That(selected, Is.Null);
        }

        [Test]
        public void RegisterTrackable_CreatesOneFilteredSmootherAndContentRoot()
        {
            TrackedImagePoseOptimizationBootstrap bootstrap =
                CreateBootstrap(out _);
            GameObject contentPrefab = CreateGameObject("ContentPrefab");
            GameObject source = CreateGameObject("Source");
            TrackableId id = new TrackableId(1UL, 2UL);

            Transform root = bootstrap.RegisterTrackable(
                id,
                source.transform,
                null,
                contentPrefab);

            Assert.That(root, Is.Not.Null);
            Assert.That(root.IsChildOf(source.transform), Is.False);
            Assert.That(bootstrap.ActiveBindingCount, Is.EqualTo(1));
            Assert.That(
                bootstrap.GetComponents<TrackedImagePoseSmoother>().Length,
                Is.EqualTo(1));
            Assert.That(root.childCount, Is.EqualTo(1));
            Assert.That(root.GetChild(0).name, Is.EqualTo("ContentPrefab(Clone)"));
        }

        [Test]
        public void RemoveTrackable_WithinGrace_KeepsSourceHidden()
        {
            TrackedImagePoseOptimizationBootstrap bootstrap =
                CreateBootstrap(out _);
            GameObject contentPrefab = CreateGameObject("ContentPrefab");
            GameObject source = CreateGameObject("Source");
            MeshRenderer renderer = source.AddComponent<MeshRenderer>();
            TrackableId id = new TrackableId(3UL, 4UL);

            bootstrap.RegisterTrackable(
                id,
                source.transform,
                null,
                contentPrefab);

            Assert.That(renderer.enabled, Is.False);

            bootstrap.RemoveTrackable(id);

            Assert.That(renderer.enabled, Is.False);
            Assert.That(bootstrap.ActiveBindingCount, Is.Zero);
            Assert.That(
                bootstrap.TryGetBinding(id, out _, out _),
                Is.True);
        }

        [UnityTest]
        public IEnumerator PendingRemoval_AfterGrace_RestoresAndDestroysBinding()
        {
            TrackedImagePoseOptimizationBootstrap bootstrap =
                CreateBootstrap(out _);
            GameObject contentPrefab = CreateGameObject("ContentPrefab");
            GameObject source = CreateGameObject("Source");
            MeshRenderer renderer = source.AddComponent<MeshRenderer>();
            TrackableId id = new TrackableId(31UL, 32UL);
            Transform root = bootstrap.RegisterTrackable(
                id,
                source.transform,
                null,
                contentPrefab);
            TrackedImagePoseSmoother smoother =
                bootstrap.GetComponent<TrackedImagePoseSmoother>();
            bootstrap.LocalClock = () => 0.0;
            bootstrap.RemoveTrackable(id);

            bootstrap.TickPendingRemovals(0.201);
            yield return null;

            Assert.That(renderer.enabled, Is.True);
            Assert.That(root == null, Is.True);
            Assert.That(smoother == null, Is.True);
            Assert.That(
                bootstrap.TryGetBinding(id, out _, out _),
                Is.False);
        }

        [Test]
        public void PendingRemoval_ReaddWithinGrace_ReusesBinding()
        {
            TrackedImagePoseOptimizationBootstrap bootstrap =
                CreateBootstrap(out _);
            GameObject contentPrefab = CreateGameObject("ContentPrefab");
            GameObject firstSource = CreateGameObject("FirstSource");
            GameObject secondSource = CreateGameObject("SecondSource");
            MeshRenderer firstRenderer =
                firstSource.AddComponent<MeshRenderer>();
            MeshRenderer secondRenderer =
                secondSource.AddComponent<MeshRenderer>();
            TrackableId id = new TrackableId(41UL, 42UL);
            Transform firstRoot = bootstrap.RegisterTrackable(
                id,
                firstSource.transform,
                null,
                contentPrefab);
            TrackedImagePoseSmoother firstSmoother =
                bootstrap.GetComponent<TrackedImagePoseSmoother>();
            SubmitFrame(firstSmoother, 42UL, 100L, 0f, 0.0);
            SubmitFrame(
                firstSmoother,
                42UL,
                33333433L,
                0.03f,
                1.0 / 30.0);
            int acceptedBefore =
                GetAcceptedObservationCount(firstSmoother);
            bootstrap.LocalClock = () => 0.0;
            bootstrap.RemoveTrackable(id);

            Transform reboundRoot = bootstrap.RegisterTrackable(
                id,
                secondSource.transform,
                null,
                contentPrefab);
            SubmitFrame(
                firstSmoother,
                42UL,
                66666766L,
                0.06f,
                2.0 / 30.0);

            Assert.That(reboundRoot, Is.SameAs(firstRoot));
            Assert.That(
                bootstrap.GetComponent<TrackedImagePoseSmoother>(),
                Is.SameAs(firstSmoother));
            Assert.That(bootstrap.ActiveBindingCount, Is.EqualTo(1));
            Assert.That(firstRenderer.enabled, Is.True);
            Assert.That(secondRenderer.enabled, Is.False);
            Assert.That(
                GetAcceptedObservationCount(firstSmoother),
                Is.EqualTo(acceptedBefore + 1));
        }

        [Test]
        public void RepeatedRegister_DoesNotCreateDuplicateRoots()
        {
            TrackedImagePoseOptimizationBootstrap bootstrap =
                CreateBootstrap(out _);
            GameObject contentPrefab = CreateGameObject("ContentPrefab");
            GameObject source = CreateGameObject("Source");
            TrackableId id = new TrackableId(5UL, 6UL);
            Transform first = bootstrap.RegisterTrackable(
                id,
                source.transform,
                null,
                contentPrefab);

            Transform second = bootstrap.RegisterTrackable(
                id,
                source.transform,
                null,
                contentPrefab);

            Assert.That(second, Is.SameAs(first));
            Assert.That(bootstrap.ActiveBindingCount, Is.EqualTo(1));
            Assert.That(
                bootstrap.GetComponents<TrackedImagePoseSmoother>().Length,
                Is.EqualTo(1));
        }

        [Test]
        public void SameTrackableRebind_PreservesPredictionHistory()
        {
            TrackedImagePoseOptimizationBootstrap bootstrap =
                CreateBootstrap(out _);
            GameObject contentPrefab = CreateGameObject("ContentPrefab");
            GameObject firstSource = CreateGameObject("FirstSource");
            GameObject secondSource = CreateGameObject("SecondSource");
            TrackableId id = new TrackableId(21UL, 22UL);
            Transform firstRoot = bootstrap.RegisterTrackable(
                id,
                firstSource.transform,
                null,
                contentPrefab);
            TrackedImagePoseSmoother smoother =
                bootstrap.GetComponent<TrackedImagePoseSmoother>();
            SubmitFrame(smoother, 42UL, 100L, 0f, 0.0);
            SubmitFrame(smoother, 42UL, 33333433L, 0.03f, 1.0 / 30.0);
            int acceptedBefore = GetAcceptedObservationCount(smoother);

            Transform reboundRoot = bootstrap.RegisterTrackable(
                id,
                secondSource.transform,
                null,
                contentPrefab);
            SubmitFrame(
                smoother,
                42UL,
                66666766L,
                0.06f,
                2.0 / 30.0);

            Assert.That(reboundRoot, Is.SameAs(firstRoot));
            Assert.That(
                GetAcceptedObservationCount(smoother),
                Is.EqualTo(acceptedBefore + 1));
            Assert.That(
                smoother.TryGetLastFrameDiagnostics(
                    out TrackedImagePoseFrameDiagnostics diagnostics),
                Is.True);
            Assert.That(diagnostics.SourceRebound, Is.False);
            Assert.That(
                diagnostics.ResetReason,
                Is.EqualTo(PosePredictionResetReason.None));
        }

        [Test]
        public void MissingContent_KeepsSourceVisualsVisible()
        {
            TrackedImagePoseOptimizationBootstrap bootstrap =
                CreateBootstrap(out _);
            GameObject source = CreateGameObject("Source");
            MeshRenderer renderer = source.AddComponent<MeshRenderer>();

            LogAssert.Expect(
                LogType.Warning,
                new System.Text.RegularExpressions.Regex(
                    "[ImagePosePrediction] .*content prefab"));

            Transform root = bootstrap.RegisterTrackable(
                new TrackableId(7UL, 8UL),
                source.transform,
                null,
                null);

            Assert.That(root, Is.Null);
            Assert.That(renderer.enabled, Is.True);
            Assert.That(bootstrap.ActiveBindingCount, Is.Zero);
        }

        [Test]
        public void RegisterTrackable_PreservesPrefabLocalScaleUnderScaledParent()
        {
            TrackedImagePoseOptimizationBootstrap bootstrap =
                CreateBootstrap(out _);
            GameObject contentRootParent =
                CreateGameObject("ContentRootParent");
            contentRootParent.transform.localScale =
                new Vector3(0.25f, 0.25f, 0.25f);
            FieldInfo parentField =
                typeof(TrackedImagePoseOptimizationBootstrap).GetField(
                    "m_ContentRootParent",
                    BindingFlags.Instance | BindingFlags.NonPublic);
            Assert.That(parentField, Is.Not.Null);
            parentField.SetValue(bootstrap, contentRootParent.transform);

            GameObject contentPrefab = CreateGameObject("ContentPrefab");
            Vector3 prefabLocalScale = new Vector3(0.4f, 0.5f, 0.6f);
            contentPrefab.transform.localScale = prefabLocalScale;
            GameObject source = CreateGameObject("Source");

            Transform root = bootstrap.RegisterTrackable(
                new TrackableId(11UL, 12UL),
                source.transform,
                null,
                contentPrefab);

            Assert.That(root.parent, Is.SameAs(contentRootParent.transform));
            Assert.That(
                root.GetChild(0).localScale,
                Is.EqualTo(prefabLocalScale));
        }

        [Test]
        public void TryGetBinding_ReturnsRegisteredContentRootAndSmoother()
        {
            TrackedImagePoseOptimizationBootstrap bootstrap =
                CreateBootstrap(out _);
            GameObject contentPrefab = CreateGameObject("ContentPrefab");
            GameObject source = CreateGameObject("Source");
            TrackableId id = new TrackableId(13UL, 14UL);
            Transform expectedRoot = bootstrap.RegisterTrackable(
                id,
                source.transform,
                null,
                contentPrefab);
            TrackedImagePoseSmoother expectedSmoother =
                bootstrap.GetComponent<TrackedImagePoseSmoother>();

            bool resolved = bootstrap.TryGetBinding(
                id,
                out Transform contentRoot,
                out TrackedImagePoseSmoother smoother);

            Assert.That(resolved, Is.True);
            Assert.That(contentRoot, Is.SameAs(expectedRoot));
            Assert.That(smoother, Is.SameAs(expectedSmoother));
        }

        [Test]
        public void RegisterTrackable_DoesNotModifySourcePose()
        {
            TrackedImagePoseOptimizationBootstrap bootstrap =
                CreateBootstrap(out _);
            GameObject contentPrefab = CreateGameObject("ContentPrefab");
            GameObject source = CreateGameObject("Source");
            source.transform.SetPositionAndRotation(
                new Vector3(0.2f, 0.3f, 0.4f),
                Quaternion.Euler(1f, 2f, 3f));
            Vector3 position = source.transform.position;
            Quaternion rotation = source.transform.rotation;

            bootstrap.RegisterTrackable(
                new TrackableId(9UL, 10UL),
                source.transform,
                null,
                contentPrefab);

            Assert.That(source.transform.position, Is.EqualTo(position));
            Assert.That(source.transform.rotation, Is.EqualTo(rotation));
        }

        private TrackedImagePoseOptimizationBootstrap CreateBootstrap(
            out ARTrackedImageManager manager)
        {
            GameObject owner = CreateGameObject("Bootstrap");
            owner.SetActive(false);
            manager = owner.AddComponent<ARTrackedImageManager>();
            manager.enabled = false;
            TrackedImagePoseOptimizationBootstrap bootstrap =
                owner.AddComponent<TrackedImagePoseOptimizationBootstrap>();
            owner.SetActive(true);
            return bootstrap;
        }

        private static void SubmitFrame(
            TrackedImagePoseSmoother smoother,
            ulong entityId,
            long entityTimestampNs,
            float positionX,
            double localTime)
        {
            smoother.SubmitFrame(
                new TrackedImagePoseFrame(
                    new Pose(
                        new Vector3(positionX, 0f, 0f),
                        Quaternion.identity),
                    entityId,
                    entityTimestampNs,
                    true,
                    ByteDance.PICO.XR.PXR_ImageTrackingAlignmentMode.Original,
                    false,
                    EntityId.None),
                localTime,
                localTime);
        }

        private static int GetAcceptedObservationCount(
            TrackedImagePoseSmoother smoother)
        {
            Assert.That(smoother.TryGetDiagnostics(out var diagnostics), Is.True);
            return diagnostics.AcceptedObservationCount;
        }

        private GameObject CreateGameObject(string name)
        {
            var gameObject = new GameObject(name);
            m_CreatedObjects.Add(gameObject);
            return gameObject;
        }
    }
}
