using System;
using System.Collections.Generic;
using System.Reflection;
using NUnit.Framework;
using UnityEngine;
using UnityEngine.UI;
using UnityEngine.XR.ARFoundation;
using UnityEngine.XR.ARSubsystems;
#if UNITY_EDITOR
using UnityEditor;
#endif

namespace ImageTrackingSmoothing.Tests
{
    public sealed class TrackedImageReferenceVisualPlayModeTests
    {
        private readonly List<UnityEngine.Object> m_CreatedObjects =
            new List<UnityEngine.Object>();

        [TearDown]
        public void TearDown()
        {
            foreach (UnityEngine.Object item in m_CreatedObjects)
            {
                if (item != null)
                {
                    UnityEngine.Object.DestroyImmediate(item);
                }
            }

            m_CreatedObjects.Clear();
        }

        [Test]
        public void ReferenceVisual_UsesDetectedTextureAndSizeWithoutChangingSource()
        {
            Texture2D texture = CreateTexture();
            ARTrackedImage source = CreateSource(
                texture,
                new Vector2(0.3f, 0.2f),
                new Vector2(0.4f, 0.25f));
            source.transform.SetPositionAndRotation(
                new Vector3(1f, 2f, 3f), Quaternion.Euler(10f, 20f, 30f));
            source.transform.localScale = new Vector3(0.3f, 1f, 0.2f);
            Pose sourcePose = new Pose(
                source.transform.position, source.transform.rotation);
            Vector3 sourceScale = source.transform.localScale;
            TrackedImageReferenceVisual visual = CreateVisual(out var renderer);
            Material material = CreateMaterial();
            renderer.sharedMaterial = material;
            Texture originalTexture = material.mainTexture;
            var block = new MaterialPropertyBlock();
            block.SetColor("_BaseColor", Color.green);
            renderer.SetPropertyBlock(block);

            visual.Bind(source);

            renderer.GetPropertyBlock(block);
            Assert.That(block.GetTexture("_BaseMap"), Is.SameAs(texture));
            Assert.That(block.GetTexture("_MainTex"), Is.SameAs(texture));
            Assert.That(block.GetColor("_BaseColor"), Is.EqualTo(Color.green));
            Assert.That(
                visual.transform.localScale,
                Is.EqualTo(new Vector3(0.3f, 1f, 0.2f)));
            Assert.That(renderer.sharedMaterial, Is.SameAs(material));
            Assert.That(material.mainTexture, Is.SameAs(originalTexture));
            Assert.That(source.transform.position, Is.EqualTo(sourcePose.position));
            Assert.That(source.transform.rotation, Is.EqualTo(sourcePose.rotation));
            Assert.That(source.transform.localScale, Is.EqualTo(sourceScale));
        }

        [Test]
        public void TwoReferences_SharingMaterialKeepIndependentTextures()
        {
            Texture2D firstTexture = CreateTexture();
            Texture2D secondTexture = CreateTexture();
            ARTrackedImage first = CreateSource(
                firstTexture, new Vector2(0.3f, 0.3f), Vector2.zero);
            ARTrackedImage second = CreateSource(
                secondTexture, new Vector2(0.4f, 0.4f), Vector2.zero);
            TrackedImageReferenceVisual firstVisual =
                CreateVisual(out var firstRenderer);
            TrackedImageReferenceVisual secondVisual =
                CreateVisual(out var secondRenderer);
            Material material = CreateMaterial();
            firstRenderer.sharedMaterial = material;
            secondRenderer.sharedMaterial = material;

            firstVisual.Bind(first);
            secondVisual.Bind(second);

            var block = new MaterialPropertyBlock();
            firstRenderer.GetPropertyBlock(block);
            Assert.That(block.GetTexture("_BaseMap"), Is.SameAs(firstTexture));
            secondRenderer.GetPropertyBlock(block);
            Assert.That(block.GetTexture("_BaseMap"), Is.SameAs(secondTexture));
        }

        [Test]
        public void Rebind_RefreshesTextureAndSizeAndMissingSourceKeepsAppearance()
        {
            Texture2D texture = CreateTexture();
            TrackedImageReferenceVisual visual = CreateVisual(out var renderer);
            visual.Bind(CreateSource(
                CreateTexture(), new Vector2(0.3f, 0.3f), Vector2.zero));
            ARTrackedImage replacement = CreateSource(
                texture, new Vector2(0.4f, 0.2f), Vector2.zero);

            visual.Bind(replacement);
            UnityEngine.Object.DestroyImmediate(replacement.gameObject);
            visual.Refresh();

            var block = new MaterialPropertyBlock();
            renderer.GetPropertyBlock(block);
            Assert.That(block.GetTexture("_BaseMap"), Is.SameAs(texture));
            Assert.That(
                visual.transform.localScale,
                Is.EqualTo(new Vector3(0.4f, 1f, 0.2f)));
        }

        [Test]
        public void MissingTextureAndDetectedSize_UseConfiguredFallbacks()
        {
            Texture2D fallback = CreateTexture();
            TrackedImageReferenceVisual visual = CreateVisual(out var renderer);
            typeof(TrackedImageReferenceVisual).GetField(
                    "m_FallbackTexture", BindingFlags.Instance | BindingFlags.NonPublic)
                .SetValue(visual, fallback);

            visual.Bind(CreateSource(
                null, Vector2.zero, new Vector2(0.5f, 0.25f)));

            var block = new MaterialPropertyBlock();
            renderer.GetPropertyBlock(block);
            Assert.That(block.GetTexture("_BaseMap"), Is.SameAs(fallback));
            Assert.That(
                visual.transform.localScale,
                Is.EqualTo(new Vector3(0.5f, 1f, 0.25f)));
            Assert.That(
                TrackedImageReferenceVisual.ResolveSize(
                    new Vector2(float.NaN, 0f), Vector2.zero),
                Is.EqualTo(new Vector2(0.1f, 0.1f)));
        }

        [Test]
        public void InfoUi_ShowsReferenceAssociationAndSizes()
        {
            ARTrackedImage source = CreateSource(
                CreateTexture(), new Vector2(0.3f, 0.2f), new Vector2(0.4f, 0.25f));
            TrackedImageReferenceVisual visual = CreateVisualWithInfoUi(
                out Text infoText,
                out Canvas infoCanvas,
                out _);
            var cameraOwner = new GameObject("WorldSpaceCanvasCamera");
            m_CreatedObjects.Add(cameraOwner);
            Camera camera = cameraOwner.AddComponent<Camera>();

            visual.SetWorldSpaceCanvasCamera(camera);
            visual.Bind(source);

            Assert.That(infoText.text, Does.Contain("test-image"));
            Assert.That(infoText.text, Does.Contain("Reference size:"));
            Assert.That(infoText.text, Does.Contain("40"));
            Assert.That(infoText.text, Does.Contain("Detected size:"));
            Assert.That(infoText.text, Does.Contain("30"));
            Assert.That(infoCanvas.worldCamera, Is.SameAs(camera));
        }

        [Test]
        public void InfoUi_WithNullWorldSpaceCamera_DoesNotThrow()
        {
            ARTrackedImage source = CreateSource(
                CreateTexture(), new Vector2(0.3f, 0.2f), new Vector2(0.4f, 0.25f));
            TrackedImageReferenceVisual visual = CreateVisualWithInfoUi(
                out _,
                out Canvas infoCanvas,
                out _);

            visual.SetWorldSpaceCanvasCamera(null);

            Assert.DoesNotThrow(() => visual.Bind(source));
            Assert.That(infoCanvas.worldCamera, Is.Null);
        }

        [Test]
        public void NotTracking_HidesPlaneVisual()
        {
            ARTrackedImage source = CreateSource(
                CreateTexture(),
                new Vector2(0.3f, 0.2f),
                new Vector2(0.4f, 0.25f),
                TrackingState.None);
            TrackedImageReferenceVisual visual = CreateVisual(out var renderer);

            visual.Bind(source);

            Assert.That(renderer.enabled, Is.False);
        }

#if UNITY_EDITOR
        [Test]
        public void TargetImageInfoPrefab_BindsReferenceAndInfoUi()
        {
            GameObject owner = CreateGameObject();
            owner.SetActive(false);
            ARTrackedImageManager manager = owner.AddComponent<ARTrackedImageManager>();
            manager.enabled = false;
            TrackedImagePoseOptimizationBootstrap bootstrap =
                owner.AddComponent<TrackedImagePoseOptimizationBootstrap>();
            owner.SetActive(true);
            GameObject prefab = AssetDatabase.LoadAssetAtPath<GameObject>(
                "Assets/Scenes/ImageTracking/Prefabs/ImageInfoPrefab.prefab");
            Assert.That(prefab, Is.Not.Null);
            Texture2D texture = CreateTexture();
            ARTrackedImage source = CreateSource(
                texture, new Vector2(0.3f, 0.2f), Vector2.zero);

            Transform root = bootstrap.RegisterTrackable(
                source.trackableId, source.transform, source, prefab);

            Assert.That(root.IsChildOf(source.transform), Is.False);
            Assert.That(
                bootstrap.TryGetBinding(
                    source.trackableId,
                    out _,
                    out TrackedImagePoseSmoother smoother),
                Is.True);
            Assert.That(smoother, Is.Not.Null);

            MeshRenderer renderer =
                root.GetComponentInChildren<MeshRenderer>(true);
            var block = new MaterialPropertyBlock();
            renderer.GetPropertyBlock(block);
            Assert.That(block.GetTexture("_BaseMap"), Is.SameAs(texture));
            Assert.That(renderer.bounds.size.x, Is.EqualTo(0.3f).Within(1e-5f));
            Assert.That(renderer.bounds.size.z, Is.EqualTo(0.2f).Within(1e-5f));

            Text infoText = root.GetComponentInChildren<Text>(true);
            Assert.That(infoText, Is.Not.Null);
            Assert.That(infoText.text, Does.Contain("test-image"));
            Assert.That(source.transform.localScale, Is.EqualTo(Vector3.one));
        }
#endif

        private GameObject CreateGameObject()
        {
            var owner = new GameObject("ReferenceVisualTest");
            m_CreatedObjects.Add(owner);
            return owner;
        }

        private Texture2D CreateTexture()
        {
            var texture = new Texture2D(2, 2);
            m_CreatedObjects.Add(texture);
            return texture;
        }

        private Material CreateMaterial()
        {
            Shader shader = Shader.Find("Standard");
            Assert.That(shader, Is.Not.Null);
            var material = new Material(shader);
            m_CreatedObjects.Add(material);
            return material;
        }

        private TrackedImageReferenceVisual CreateVisual(out MeshRenderer renderer)
        {
            GameObject owner = CreateGameObject();
            renderer = owner.AddComponent<MeshRenderer>();
            return owner.AddComponent<TrackedImageReferenceVisual>();
        }

        private TrackedImageReferenceVisual CreateVisualWithInfoUi(
            out Text infoText,
            out Canvas infoCanvas,
            out MeshRenderer renderer)
        {
            GameObject owner = CreateGameObject();
            renderer = owner.AddComponent<MeshRenderer>();
            GameObject canvasOwner = CreateGameObject();
            canvasOwner.name = "InfoCanvas";
            canvasOwner.transform.SetParent(owner.transform, false);
            infoCanvas = canvasOwner.AddComponent<Canvas>();
            infoCanvas.renderMode = RenderMode.WorldSpace;
            GameObject textOwner = CreateGameObject();
            textOwner.name = "InfoText";
            textOwner.transform.SetParent(canvasOwner.transform, false);
            infoText = textOwner.AddComponent<Text>();
            return owner.AddComponent<TrackedImageReferenceVisual>();
        }

        private ARTrackedImage CreateSource(
            Texture2D texture,
            Vector2 detectedSize,
            Vector2 referenceSize,
            TrackingState trackingState = TrackingState.Tracking)
        {
            ARTrackedImage source = CreateGameObject().AddComponent<ARTrackedImage>();
            var reference = new XRReferenceImage(
                default, default, referenceSize, "test-image", texture);
            typeof(ARTrackedImage).GetProperty("referenceImage").SetValue(source, reference);
            var data = new XRTrackedImage(
                new TrackableId(1UL, 2UL),
                Guid.Empty,
                Pose.identity,
                detectedSize,
                trackingState,
                IntPtr.Zero);
            typeof(ARTrackable<XRTrackedImage, ARTrackedImage>).GetMethod(
                    "SetSessionRelativeData", BindingFlags.Instance | BindingFlags.NonPublic)
                .Invoke(source, new object[] { data });
            return source;
        }
    }
}
