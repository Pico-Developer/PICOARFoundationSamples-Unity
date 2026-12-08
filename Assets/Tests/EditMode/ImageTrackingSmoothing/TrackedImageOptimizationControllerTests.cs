using System.Collections.Generic;
using NUnit.Framework;
using UnityEngine;
using UnityEngine.UI;
using UnityEngine.XR.ARFoundation;

namespace ImageTrackingSmoothing.Tests
{
    public sealed class TrackedImageOptimizationControllerTests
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
        public void Configure_WithEnabledBootstrap_ShowsOn()
        {
            CreateController(
                out TrackedImagePoseOptimizationBootstrap bootstrap,
                out TrackedImageOptimizationController controller,
                out Text statusText);

            Assert.That(bootstrap.enabled, Is.True);
            Assert.That(
                statusText.text,
                Is.EqualTo("Image Tracking Optimization: ON"));
            Assert.That(controller.IsOptimizationEnabled, Is.True);
        }

        [Test]
        public void ToggleOptimization_DisablesBootstrapAndShowsOff()
        {
            CreateController(
                out TrackedImagePoseOptimizationBootstrap bootstrap,
                out TrackedImageOptimizationController controller,
                out Text statusText);

            controller.ToggleOptimization();

            Assert.That(bootstrap.enabled, Is.False);
            Assert.That(
                statusText.text,
                Is.EqualTo("Image Tracking Optimization: OFF"));

            controller.ToggleOptimization();

            Assert.That(bootstrap.enabled, Is.True);
            Assert.That(
                statusText.text,
                Is.EqualTo("Image Tracking Optimization: ON"));
        }

        [Test]
        public void RisingEdge_ReturnsTrueOncePerPress()
        {
            CreateController(
                out _,
                out TrackedImageOptimizationController controller,
                out _);

            Assert.That(controller.UpdatePressedState(true), Is.True);
            Assert.That(controller.UpdatePressedState(true), Is.False);
            Assert.That(controller.UpdatePressedState(true), Is.False);
            Assert.That(controller.UpdatePressedState(false), Is.False);
            Assert.That(controller.UpdatePressedState(true), Is.True);
        }

        [Test]
        public void LongPress_DoesNotRepeatUntilRelease()
        {
            CreateController(
                out _,
                out TrackedImageOptimizationController controller,
                out _);

            int edges = 0;
            for (int frame = 0; frame < 120; frame++)
            {
                if (controller.UpdatePressedState(true))
                {
                    edges++;
                }
            }

            Assert.That(edges, Is.EqualTo(1));
        }

        [Test]
        public void MissingBootstrap_DoesNotThrow()
        {
            var owner = new GameObject("ControlsWithoutBootstrap");
            m_CreatedObjects.Add(owner);
            TrackedImageOptimizationController controller =
                owner.AddComponent<TrackedImageOptimizationController>();

            Assert.DoesNotThrow(() => controller.ToggleOptimization());
            Assert.DoesNotThrow(() => controller.SetOptimizationEnabled(true));
            Assert.DoesNotThrow(() => controller.SynchronizeStatusText(true));
            Assert.That(controller.IsOptimizationEnabled, Is.False);
        }

        [Test]
        public void MissingStatusText_DoesNotThrow()
        {
            var bootstrapOwner = new GameObject("BootstrapWithoutStatus");
            m_CreatedObjects.Add(bootstrapOwner);
            var manager =
                bootstrapOwner.AddComponent<ARTrackedImageManager>();
            manager.enabled = false;
            var bootstrap =
                bootstrapOwner.AddComponent<TrackedImagePoseOptimizationBootstrap>();
            var controllerOwner = new GameObject("ControlsWithoutStatus");
            m_CreatedObjects.Add(controllerOwner);
            TrackedImageOptimizationController controller =
                controllerOwner.AddComponent<TrackedImageOptimizationController>();
            controller.Configure(bootstrap, null);

            Assert.DoesNotThrow(() => controller.ToggleOptimization());
            Assert.That(bootstrap.enabled, Is.False);
        }

        [Test]
        public void ExternalBootstrapStateChange_SynchronizesText()
        {
            CreateController(
                out TrackedImagePoseOptimizationBootstrap bootstrap,
                out TrackedImageOptimizationController controller,
                out Text statusText);

            bootstrap.enabled = false;
            controller.SynchronizeStatusText(false);

            Assert.That(
                statusText.text,
                Is.EqualTo("Image Tracking Optimization: OFF"));
        }

        private void CreateController(
            out TrackedImagePoseOptimizationBootstrap bootstrap,
            out TrackedImageOptimizationController controller,
            out Text statusText)
        {
            var bootstrapOwner = new GameObject("Bootstrap");
            m_CreatedObjects.Add(bootstrapOwner);
            var manager =
                bootstrapOwner.AddComponent<ARTrackedImageManager>();
            manager.enabled = false;
            bootstrap =
                bootstrapOwner.AddComponent<TrackedImagePoseOptimizationBootstrap>();

            var canvasOwner = new GameObject("StatusCanvas");
            m_CreatedObjects.Add(canvasOwner);
            canvasOwner.AddComponent<Canvas>();

            var textOwner = new GameObject("StatusText");
            m_CreatedObjects.Add(textOwner);
            textOwner.transform.SetParent(canvasOwner.transform, false);
            statusText = textOwner.AddComponent<Text>();

            var controllerOwner = new GameObject("Controls");
            m_CreatedObjects.Add(controllerOwner);
            controller =
                controllerOwner.AddComponent<TrackedImageOptimizationController>();
            controller.Configure(bootstrap, statusText);
        }
    }
}
