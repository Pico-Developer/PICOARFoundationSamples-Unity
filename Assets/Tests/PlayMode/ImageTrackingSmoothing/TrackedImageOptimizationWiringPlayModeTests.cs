using System.Collections;
using System.Collections.Generic;
using NUnit.Framework;
using UnityEngine;
using UnityEngine.TestTools;
using UnityEngine.UI;
using UnityEngine.XR.ARFoundation;
using UnityEngine.XR.ARSubsystems;
#if UNITY_EDITOR
using UnityEditor;
#endif

namespace ImageTrackingSmoothing.Tests
{
    public sealed class TrackedImageOptimizationWiringPlayModeTests
    {
        private const string k_StatusPrefix = "Image Tracking Optimization: ";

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
        public IEnumerator Toggle_DisablesBootstrapRestoresVisualsAndUpdatesStatus()
        {
            CreateWiring(
                out TrackedImagePoseOptimizationBootstrap bootstrap,
                out TrackedImageOptimizationController controller,
                out Text statusText,
                out GameObject source,
                out MeshRenderer sourceRenderer,
                out GameObject contentPrefab);
            var trackableId = new TrackableId(31UL, 32UL);

            Transform contentRoot = bootstrap.RegisterTrackable(
                trackableId,
                source.transform,
                null,
                contentPrefab);

            Assert.That(contentRoot, Is.Not.Null);
            Assert.That(sourceRenderer.enabled, Is.False);
            Assert.That(
                statusText.text,
                Is.EqualTo(k_StatusPrefix + "ON"));

            controller.ToggleOptimization();
            yield return null;

            Assert.That(bootstrap.enabled, Is.False);
            Assert.That(sourceRenderer.enabled, Is.True);
            Assert.That(bootstrap.ActiveBindingCount, Is.Zero);
            Assert.That(contentRoot == null, Is.True);
            Assert.That(
                statusText.text,
                Is.EqualTo(k_StatusPrefix + "OFF"));

            controller.ToggleOptimization();
            yield return null;

            Assert.That(bootstrap.enabled, Is.True);
            Assert.That(
                statusText.text,
                Is.EqualTo(k_StatusPrefix + "ON"));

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
        public IEnumerator InjectedPrimaryButton_LongPressTogglesOnlyOnce()
        {
            CreateWiring(
                out TrackedImagePoseOptimizationBootstrap bootstrap,
                out TrackedImageOptimizationController controller,
                out Text statusText,
                out _,
                out _,
                out _);

            controller.PrimaryButtonPressedProvider = () => true;
            yield return null;
            yield return null;
            yield return null;

            Assert.That(bootstrap.enabled, Is.False);
            Assert.That(
                statusText.text,
                Is.EqualTo(k_StatusPrefix + "OFF"));

            controller.PrimaryButtonPressedProvider = () => false;
            yield return null;
            controller.PrimaryButtonPressedProvider = () => true;
            yield return null;

            Assert.That(bootstrap.enabled, Is.True);
            Assert.That(
                statusText.text,
                Is.EqualTo(k_StatusPrefix + "ON"));
        }

        private void CreateWiring(
            out TrackedImagePoseOptimizationBootstrap bootstrap,
            out TrackedImageOptimizationController controller,
            out Text statusText,
            out GameObject source,
            out MeshRenderer sourceRenderer,
            out GameObject contentPrefab)
        {
            var bootstrapOwner = CreateGameObject("Bootstrap");
            bootstrapOwner.SetActive(false);
            var manager = bootstrapOwner.AddComponent<ARTrackedImageManager>();
            manager.enabled = false;
#if UNITY_EDITOR
            contentPrefab = AssetDatabase.LoadAssetAtPath<GameObject>(
                "Assets/Scenes/ImageTracking/Prefabs/ImageInfoPrefab.prefab");
            Assert.That(contentPrefab, Is.Not.Null);
#else
            contentPrefab = CreateGameObject("ContentPrefab");
#endif
            bootstrap =
                bootstrapOwner.AddComponent<TrackedImagePoseOptimizationBootstrap>();
            bootstrapOwner.SetActive(true);

            source = CreateGameObject("Source");
            sourceRenderer = source.AddComponent<MeshRenderer>();

            var canvasOwner = CreateGameObject("StatusCanvas");
            canvasOwner.AddComponent<Canvas>();
            var textOwner = CreateGameObject("StatusText");
            textOwner.transform.SetParent(canvasOwner.transform, false);
            statusText = textOwner.AddComponent<Text>();

            var controllerOwner = CreateGameObject("Controls");
            controller =
                controllerOwner.AddComponent<TrackedImageOptimizationController>();
            controller.Configure(bootstrap, statusText);

            Assert.That(
                controller.gameObject,
                Is.Not.SameAs(bootstrap.gameObject));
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
