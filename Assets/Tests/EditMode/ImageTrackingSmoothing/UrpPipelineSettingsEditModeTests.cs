using System.Linq;
using NUnit.Framework;
using UnityEditor;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.Rendering.Universal;

namespace ImageTrackingSmoothing.Tests
{
    /// <summary>
    /// Locks the URP configuration and the Phase 2 material migration.
    /// </summary>
    public sealed class UrpPipelineSettingsEditModeTests
    {
        const string k_UrpAssetPath = "Assets/URP/URP-PICO.asset";
        const string k_RendererPath = "Assets/URP/URP-PICO-Renderer.asset";
        const string k_PicoSettingsPath = "Assets/Resources/PXR_ProjectSetting.asset";
        const string k_AnchorPrefabPath =
            "Assets/Scenes/PICO/Anchors/Prefabs/SpatialAnchor.prefab";
        const string k_RobotPrefabPath =
            "Assets/Prefabs/robot/ControlledRobot.prefab";

        [Test]
        public void UrpAsset_IsAssignedAndHdrDisabled()
        {
            var urp = AssetDatabase.LoadAssetAtPath<UniversalRenderPipelineAsset>(
                k_UrpAssetPath);
            Assert.That(urp, Is.Not.Null);

            Assert.That(GraphicsSettings.defaultRenderPipeline, Is.SameAs(urp));
            Assert.That(QualitySettings.renderPipeline, Is.SameAs(urp));

            Assert.That(
                urp.supportsHDR,
                Is.False,
                "PICO VST requires URP HDR to be disabled.");
            Assert.That(urp.msaaSampleCount, Is.EqualTo(1));
            Assert.That(urp.renderScale, Is.EqualTo(1.0f).Within(0.001f));
        }

        [Test]
        public void UrpRenderer_KeepsArFeaturesAndAutoIntermediateTexture()
        {
            var renderer = AssetDatabase.LoadAssetAtPath<UniversalRendererData>(
                k_RendererPath);
            Assert.That(renderer, Is.Not.Null);
            Assert.That(
                renderer.intermediateTextureMode,
                Is.EqualTo(IntermediateTextureMode.Auto));

            Assert.That(
                renderer.rendererFeatures.Any(feature =>
                    feature != null
                    && feature.isActive
                    && feature.GetType().Name == "ARBackgroundRendererFeature"),
                Is.True);
            Assert.That(
                renderer.rendererFeatures.Any(feature =>
                    feature != null
                    && feature.isActive
                    && feature.GetType().Name == "ARCommandBufferSupportRendererFeature"),
                Is.True);
        }

        [Test]
        public void PicoProjectSettings_EnableVideoSeeThrough()
        {
            var settings = AssetDatabase.LoadAssetAtPath<ScriptableObject>(
                k_PicoSettingsPath);
            Assert.That(settings, Is.Not.Null);

            var property = new SerializedObject(settings).FindProperty("videoSeeThrough");
            Assert.That(property, Is.Not.Null);
            Assert.That(property.boolValue, Is.True);
        }

        [Test]
        public void Phase2Materials_UseUrpShaders()
        {
            AssertMaterialShader(
                "Assets/Scenes/PICO/Anchors/Materials/blue.mat",
                "Universal Render Pipeline/Lit");
            AssertMaterialShader(
                "Assets/Scenes/PICO/Anchors/Materials/red.mat",
                "Universal Render Pipeline/Lit");
            AssertMaterialShader(
                "Assets/Scenes/PICO/Anchors/Materials/green.mat",
                "Universal Render Pipeline/Lit");
            AssertMaterialShader(
                "Assets/Scenes/PICO/Anchors/Materials/Center.mat",
                "Universal Render Pipeline/Unlit");
            AssertMaterialShader(
                "Assets/Materials/sloth_all_1001_AlbedoTransparency.mat",
                "Universal Render Pipeline/Lit");
            AssertMaterialShader(
                "Assets/Scenes/Meshing/red.mat",
                "Universal Render Pipeline/Lit");
            AssertMaterialShader(
                "Assets/Materials/Checkered.mat",
                "Universal Render Pipeline/Unlit");
            AssertMaterialShader(
                "Assets/Scenes/PICO/Mirror/MirrorMaterial.mat",
                "FX/MirrorReflectionURP");
        }

        [Test]
        public void AnchorCenterAndRobotRenderers_UseUrpMaterials()
        {
            var anchorPrefab = AssetDatabase.LoadAssetAtPath<GameObject>(
                k_AnchorPrefabPath);
            Assert.That(anchorPrefab, Is.Not.Null);

            var sphere = anchorPrefab
                .GetComponentsInChildren<Transform>(true)
                .FirstOrDefault(transform => transform.name == "Sphere");
            Assert.That(sphere, Is.Not.Null);
            var sphereRenderer = sphere.GetComponent<Renderer>();
            Assert.That(sphereRenderer, Is.Not.Null);
            Assert.That(
                sphereRenderer.sharedMaterial.shader.name,
                Is.EqualTo("Universal Render Pipeline/Unlit"));

            var robotPrefab = AssetDatabase.LoadAssetAtPath<GameObject>(
                k_RobotPrefabPath);
            Assert.That(robotPrefab, Is.Not.Null);
            foreach (var renderer in robotPrefab.GetComponentsInChildren<Renderer>(true))
            {
                foreach (var material in renderer.sharedMaterials)
                {
                    Assert.That(material, Is.Not.Null);
                    Assert.That(
                        material.shader.name,
                        Is.EqualTo("Universal Render Pipeline/Lit"),
                        material.name);
                }
            }
        }

        static void AssertMaterialShader(string path, string shaderName)
        {
            var material = AssetDatabase.LoadAssetAtPath<Material>(path);
            Assert.That(material, Is.Not.Null, path);
            Assert.That(material.shader, Is.Not.Null, path);
            Assert.That(material.shader.name, Is.EqualTo(shaderName), path);
        }
    }
}
