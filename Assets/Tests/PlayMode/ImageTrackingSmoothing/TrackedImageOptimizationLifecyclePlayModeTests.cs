using System.Collections;
using System.Collections.Generic;
using NUnit.Framework;
using UnityEngine;
using UnityEngine.TestTools;
using UnityEngine.XR.ARFoundation;
using UnityEngine.XR.ARSubsystems;

namespace ImageTrackingSmoothing.Tests
{
    public sealed class TrackedImageOptimizationLifecyclePlayModeTests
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
                    Object.Destroy(createdObject);
                }
            }

            m_CreatedObjects.Clear();
        }

        [UnityTest]
        public IEnumerator Disable_RestoresSourceVisuals_ReenableRebindsWithoutDuplicates()
        {
            CreateBootstrap(
                out TrackedImagePoseOptimizationBootstrap bootstrap);
            GameObject contentPrefab = CreateGameObject("ContentPrefab");
            GameObject source = CreateGameObject("Source");
            MeshRenderer sourceRenderer = source.AddComponent<MeshRenderer>();
            var trackableId = new TrackableId(11UL, 12UL);

            Transform firstRoot = bootstrap.RegisterTrackable(
                trackableId,
                source.transform,
                null,
                contentPrefab);

            Assert.That(firstRoot, Is.Not.Null);
            Assert.That(sourceRenderer.enabled, Is.False);
            Assert.That(bootstrap.ActiveBindingCount, Is.EqualTo(1));

            bootstrap.enabled = false;
            yield return null;

            Assert.That(sourceRenderer.enabled, Is.True);
            Assert.That(bootstrap.ActiveBindingCount, Is.Zero);
            Assert.That(
                bootstrap.TryGetBinding(trackableId, out _, out _),
                Is.False);

            bootstrap.enabled = true;
            yield return null;

            Transform reboundRoot = bootstrap.RegisterTrackable(
                trackableId,
                source.transform,
                null,
                contentPrefab);
            yield return null;

            Assert.That(reboundRoot, Is.Not.Null);
            Assert.That(sourceRenderer.enabled, Is.False);
            Assert.That(bootstrap.ActiveBindingCount, Is.EqualTo(1));
            Assert.That(
                CountDirectChildrenWithPrefix(
                    bootstrap.transform,
                    "Optimized Image Content"),
                Is.EqualTo(1));
        }

        [UnityTest]
        public IEnumerator DestroyBootstrap_RestoresSourceVisuals()
        {
            CreateBootstrap(
                out TrackedImagePoseOptimizationBootstrap bootstrap);
            GameObject contentPrefab = CreateGameObject("ContentPrefab");
            GameObject source = CreateGameObject("Source");
            MeshRenderer sourceRenderer = source.AddComponent<MeshRenderer>();

            bootstrap.RegisterTrackable(
                new TrackableId(21UL, 22UL),
                source.transform,
                null,
                contentPrefab);

            Assert.That(sourceRenderer.enabled, Is.False);

            Object.Destroy(bootstrap.gameObject);
            yield return null;

            Assert.That(sourceRenderer.enabled, Is.True);
        }

        private void CreateBootstrap(
            out TrackedImagePoseOptimizationBootstrap bootstrap)
        {
            var owner = CreateGameObject("Bootstrap");
            owner.SetActive(false);
            var manager = owner.AddComponent<ARTrackedImageManager>();
            manager.enabled = false;
            bootstrap = owner.AddComponent<TrackedImagePoseOptimizationBootstrap>();
            owner.SetActive(true);
        }

        private GameObject CreateGameObject(string name)
        {
            var createdObject = new GameObject(name);
            m_CreatedObjects.Add(createdObject);
            return createdObject;
        }

        private static int CountDirectChildrenWithPrefix(
            Transform parent,
            string prefix)
        {
            int count = 0;
            for (int index = 0; index < parent.childCount; index++)
            {
                if (parent.GetChild(index).name.StartsWith(prefix))
                {
                    count++;
                }
            }

            return count;
        }
    }
}
