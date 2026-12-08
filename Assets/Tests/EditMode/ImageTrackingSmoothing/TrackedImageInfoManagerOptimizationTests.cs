using System;
using System.Collections.Generic;
using System.Reflection;
using NUnit.Framework;
using UnityEngine;
using UnityEngine.UI;
using UnityEngine.XR.ARFoundation;
using UnityEngine.XR.ARSubsystems;

namespace ImageTrackingSmoothing.Tests
{
    public sealed class TrackedImageInfoManagerOptimizationTests
    {
        private const string k_InfoManagerTypeName =
            "UnityEngine.XR.ARFoundation.Samples.TrackedImageInfoManager, Assembly-CSharp";

        private readonly List<UnityEngine.Object> m_CreatedObjects =
            new List<UnityEngine.Object>();

        [TearDown]
        public void TearDown()
        {
            foreach (UnityEngine.Object createdObject in m_CreatedObjects)
            {
                if (createdObject != null)
                {
                    UnityEngine.Object.DestroyImmediate(createdObject);
                }
            }

            m_CreatedObjects.Clear();
        }

        [Test]
        public void OptimizedTrackable_SkipsHiddenSourceVisualRefresh()
        {
            CreateBootstrap(out TrackedImagePoseOptimizationBootstrap bootstrap);
            GameObject contentPrefab = CreateGameObject("ContentPrefab");
            ARTrackedImage source = CreateSource(
                CreateTexture(),
                out Text infoText,
                out MeshRenderer planeRenderer,
                out Material sharedMaterial);
            Component infoManager = CreateInfoManager(bootstrap);
            bootstrap.RegisterTrackable(
                source.trackableId,
                source.transform,
                source,
                contentPrefab);

            infoText.text = "sentinel";
            Texture2D sentinelTexture = CreateTexture();
            var block = new MaterialPropertyBlock();
            block.SetTexture("_BaseMap", sentinelTexture);
            planeRenderer.SetPropertyBlock(block);

            InvokeUpdateInfo(infoManager, source);

            Assert.That(infoText.text, Is.EqualTo("sentinel"));
            Assert.That(planeRenderer.sharedMaterial, Is.SameAs(sharedMaterial));
            planeRenderer.GetPropertyBlock(block);
            Assert.That(block.GetTexture("_BaseMap"), Is.SameAs(sentinelTexture));
        }

        [Test]
        public void NonOptimizedTrackable_AppliesTextureWithoutMaterialInstance()
        {
            CreateBootstrap(out TrackedImagePoseOptimizationBootstrap bootstrap);
            Texture2D texture = CreateTexture();
            ARTrackedImage source = CreateSource(
                texture,
                out _,
                out MeshRenderer planeRenderer,
                out Material sharedMaterial);
            Component infoManager = CreateInfoManager(bootstrap);

            InvokeUpdateInfo(infoManager, source);

            var block = new MaterialPropertyBlock();
            planeRenderer.GetPropertyBlock(block);
            Assert.That(block.GetTexture("_BaseMap"), Is.SameAs(texture));
            Assert.That(block.GetTexture("_MainTex"), Is.SameAs(texture));
            Assert.That(planeRenderer.sharedMaterial, Is.SameAs(sharedMaterial));
        }

        private void CreateBootstrap(
            out TrackedImagePoseOptimizationBootstrap bootstrap)
        {
            var owner = CreateGameObject("Bootstrap");
            var manager = owner.AddComponent<ARTrackedImageManager>();
            manager.enabled = false;
            bootstrap = owner.AddComponent<TrackedImagePoseOptimizationBootstrap>();
        }

        private Component CreateInfoManager(
            TrackedImagePoseOptimizationBootstrap bootstrap)
        {
            var owner = CreateGameObject("InfoManager");
            var manager = owner.AddComponent<ARTrackedImageManager>();
            manager.enabled = false;
            Type infoManagerType = Type.GetType(k_InfoManagerTypeName);
            Assert.That(infoManagerType, Is.Not.Null);
            Component infoManager = owner.AddComponent(infoManagerType);
            infoManagerType.GetField(
                    "m_OptimizationBootstrap",
                    BindingFlags.Instance | BindingFlags.NonPublic)
                .SetValue(infoManager, bootstrap);
            return infoManager;
        }

        private ARTrackedImage CreateSource(
            Texture2D texture,
            out Text infoText,
            out MeshRenderer planeRenderer,
            out Material sharedMaterial)
        {
            GameObject root = CreateGameObject("TrackedImage");
            ARTrackedImage source = root.AddComponent<ARTrackedImage>();
            var reference = new XRReferenceImage(
                default, default, new Vector2(0.1f, 0.1f), "test-image", texture);
            typeof(ARTrackedImage).GetProperty("referenceImage")
                .SetValue(source, reference);
            var data = new XRTrackedImage(
                new TrackableId(1UL, 2UL),
                Guid.Empty,
                Pose.identity,
                new Vector2(0.1f, 0.1f),
                TrackingState.Tracking,
                IntPtr.Zero);
            typeof(ARTrackable<XRTrackedImage, ARTrackedImage>).GetMethod(
                    "SetSessionRelativeData",
                    BindingFlags.Instance | BindingFlags.NonPublic)
                .Invoke(source, new object[] { data });

            GameObject planeParent = CreateGameObject("PlaneParent");
            planeParent.transform.SetParent(root.transform, false);
            GameObject plane = CreateGameObject("Plane");
            plane.transform.SetParent(planeParent.transform, false);
            planeRenderer = plane.AddComponent<MeshRenderer>();
            Shader shader = Shader.Find("Standard") ?? Shader.Find("UI/Default");
            Assert.That(shader, Is.Not.Null);
            sharedMaterial = new Material(shader);
            m_CreatedObjects.Add(sharedMaterial);
            planeRenderer.sharedMaterial = sharedMaterial;

            GameObject canvasOwner = CreateGameObject("Canvas");
            canvasOwner.transform.SetParent(root.transform, false);
            canvasOwner.AddComponent<Canvas>();
            GameObject textOwner = CreateGameObject("Text");
            textOwner.transform.SetParent(canvasOwner.transform, false);
            infoText = textOwner.AddComponent<Text>();
            return source;
        }

        private void InvokeUpdateInfo(
            Component infoManager,
            ARTrackedImage trackedImage)
        {
            MethodInfo updateInfo = infoManager.GetType().GetMethod(
                "UpdateInfo",
                BindingFlags.Instance | BindingFlags.NonPublic);
            Assert.That(updateInfo, Is.Not.Null);
            updateInfo.Invoke(infoManager, new object[] { trackedImage });
        }

        private Texture2D CreateTexture()
        {
            var texture = new Texture2D(2, 2);
            m_CreatedObjects.Add(texture);
            return texture;
        }

        private GameObject CreateGameObject(string name)
        {
            var createdObject = new GameObject(name);
            m_CreatedObjects.Add(createdObject);
            return createdObject;
        }
    }
}
