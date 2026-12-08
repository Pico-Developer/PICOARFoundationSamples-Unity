using System.Linq;
using NUnit.Framework;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;
using UnityEngine.TestTools;

namespace ImageTrackingSmoothing.Tests
{
    /// <summary>
    /// Locks the AR Foundation 6.5 controller rig structure after the Stage 2 migration.
    /// </summary>
    public sealed class PicoRigStructureEditModeTests
    {
        private const string k_SharedPrefabPath =
            "Assets/Prefabs/ARF XR Origin Set Up.prefab";
        private const string k_MenuLoaderPath =
            "Assets/Scenes/Menu/MenuLoader.unity";
        private const string k_PicoAnchorsPath =
            "Assets/Scenes/PICO/PICOAnchors.unity";
        private const string k_PicoFacePath =
            "Assets/Scenes/PICO/PICOFaceBlendShapes.unity";
        private const string k_PicoHumanBodyPath =
            "Assets/Scenes/PICO/PICOHumanBodyTracking3D.unity";
        private const string k_PicoMeshesPath =
            "Assets/Scenes/PICO/PICOMeshes.unity";
        private const string k_PicoMeshesScenePath =
            "Assets/Scenes/PICO/PICOMeshesScene.unity";
        private const string k_PicoMenuPath =
            "Assets/Scenes/PICO/PICOMenu.unity";
        private const string k_ImageTrackingPath =
            "Assets/Scenes/ImageTracking/BasicImageTracking/BasicImageTracking.unity";
        private const string k_TempScenePath =
            "Assets/Tests/EditMode/ImageTrackingSmoothing/AIFlowRigTemp.unity";

        private static readonly string[] k_PicoScenes =
        {
            k_PicoMenuPath,
            k_PicoAnchorsPath,
            k_PicoFacePath,
            k_PicoHumanBodyPath,
            k_PicoMeshesPath,
            k_PicoMeshesScenePath,
            k_ImageTrackingPath
        };

        private Scene m_OpenedScene;
        private bool m_ShouldCloseScene;
        private bool m_HasTempScene;

        [SetUp]
        public void SetUp()
        {
            LogAssert.ignoreFailingMessages = true;
        }

        [TearDown]
        public void TearDown()
        {
            CloseOpenedScene();

            if (m_HasTempScene)
                AssetDatabase.DeleteAsset(k_TempScenePath);

            m_HasTempScene = false;
            LogAssert.ignoreFailingMessages = false;
        }

        [Test]
        public void AllBuildScenes_UseAf65ControllerRig()
        {
            var buildScenes = EditorBuildSettings.scenes
                .Where(scene => scene.enabled)
                .ToArray();
            Assert.That(buildScenes, Is.Not.Empty);

            foreach (var buildScene in buildScenes)
            {
                GameObject[] roots = OpenSceneRoots(buildScene.path);
                try
                {
                    AssertNoMissingScripts(roots, buildScene.path);

                    if (buildScene.path == k_MenuLoaderPath)
                        continue;

                    AssertControllerRig(roots, buildScene.path);
                }
                finally
                {
                    CloseOpenedScene();
                }
            }
        }

        [Test]
        public void AllPicoScenes_UseAf65ControllerRig()
        {
            foreach (var scenePath in k_PicoScenes)
            {
                GameObject[] roots = OpenSceneRoots(scenePath);
                try
                {
                    AssertNoMissingScripts(roots, scenePath);
                    AssertControllerRig(roots, scenePath);
                }
                finally
                {
                    CloseOpenedScene();
                }
            }
        }

        [Test]
        public void SharedXrOriginPrefab_UsesAf65ControllerRig()
        {
            var prefab = AssetDatabase.LoadAssetAtPath<GameObject>(k_SharedPrefabPath);
            Assert.That(prefab, Is.Not.Null);

            var behaviours = prefab
                .GetComponentsInChildren<MonoBehaviour>(true)
                .Where(behaviour => behaviour != null)
                .ToArray();
            int Count(string typeName) =>
                behaviours.Count(behaviour => behaviour.GetType().Name == typeName);

            Assert.That(Count("XRRayInteractor"), Is.EqualTo(2));
            Assert.That(Count("NearFarInteractor"), Is.EqualTo(2));
            Assert.That(Count("TrackedPoseDriver"), Is.GreaterThanOrEqualTo(3));
            Assert.That(Count("XRInputModalityManager"), Is.EqualTo(0));
            Assert.That(Count("ActionBasedController"), Is.EqualTo(0));

            var missingScripts = prefab
                .GetComponentsInChildren<Transform>(true)
                .Sum(transform =>
                    GameObjectUtility.GetMonoBehavioursWithMissingScriptCount(
                        transform.gameObject));
            Assert.That(missingScripts, Is.EqualTo(0));
        }

        [Test]
        public void PicoAnchorsScene_PreservesAnchorSampleWiring()
        {
            GameObject[] roots = OpenSceneRoots(k_PicoAnchorsPath);
            try
            {
                AssertControllerRig(roots, k_PicoAnchorsPath);
                Assert.That(CountBehaviours(roots, "ARAnchorManager"),
                    Is.GreaterThanOrEqualTo(1));
                Assert.That(CountBehaviours(roots, "PXR_PlaceAnchor"),
                    Is.GreaterThanOrEqualTo(1));
                Assert.That(FindTransform(roots, "AnchorPreview"), Is.Not.Null);
            }
            finally
            {
                CloseOpenedScene();
            }
        }

        [Test]
        public void PicoHumanBodyScene_PreservesBodyTrackingWiring()
        {
            GameObject[] roots = OpenSceneRoots(k_PicoHumanBodyPath);
            try
            {
                AssertControllerRig(roots, k_PicoHumanBodyPath);
                Assert.That(CountBehaviours(roots, "ARHumanBodyManager"),
                    Is.GreaterThanOrEqualTo(1));
                Assert.That(CountBehaviours(roots, "PXR_HumanBodyTracker"),
                    Is.GreaterThanOrEqualTo(1));
            }
            finally
            {
                CloseOpenedScene();
            }
        }

        [Test]
        public void PicoMeshesScene_PreservesMeshingWiring()
        {
            GameObject[] roots = OpenSceneRoots(k_PicoMeshesPath);
            try
            {
                AssertControllerRig(roots, k_PicoMeshesPath);
                Assert.That(CountBehaviours(roots, "ARMeshManager"),
                    Is.GreaterThanOrEqualTo(1));
                Assert.That(CountBehaviours(roots, "ProjectileLauncher"),
                    Is.GreaterThanOrEqualTo(1));
                Assert.That(CountBehaviours(roots, "CheckRenderLine"),
                    Is.EqualTo(0));
            }
            finally
            {
                CloseOpenedScene();
            }
        }

        private static void AssertControllerRig(
            GameObject[] roots,
            string scenePath)
        {
            var behaviours = roots
                .SelectMany(root =>
                    root.GetComponentsInChildren<MonoBehaviour>(true))
                .Where(behaviour => behaviour != null)
                .ToArray();

            int Count(string typeName) =>
                behaviours.Count(behaviour =>
                    behaviour.GetType().Name == typeName);

            var xrOrigin = behaviours.FirstOrDefault(behaviour =>
                behaviour.GetType().Name == "XROrigin");
            Assert.That(
                xrOrigin,
                Is.Not.Null,
                scenePath + " must contain an XROrigin.");

            var serializedOrigin = new SerializedObject(xrOrigin);
            Assert.That(
                serializedOrigin
                    .FindProperty("m_RequestedTrackingOriginMode")
                    .intValue,
                Is.EqualTo(2),
                scenePath + " must request the Floor tracking origin mode.");

            Assert.That(
                Count("PXR_Manager"),
                Is.EqualTo(1),
                scenePath + " must contain exactly one PXR_Manager.");
            Assert.That(
                Count("XRRayInteractor"),
                Is.GreaterThanOrEqualTo(2),
                scenePath + " must keep two ray interactors.");
            Assert.That(
                Count("NearFarInteractor"),
                Is.GreaterThanOrEqualTo(2),
                scenePath + " must use the AR Foundation 6.5 near/far interactors.");
            Assert.That(
                Count("TrackedPoseDriver"),
                Is.GreaterThanOrEqualTo(2),
                scenePath + " must drive controllers through TrackedPoseDriver.");
            Assert.That(
                Count("XRInputModalityManager"),
                Is.EqualTo(0),
                scenePath + " is controller-only and must not keep hand modality switching.");
            Assert.That(
                Count("ActionBasedController"),
                Is.EqualTo(0),
                scenePath + " must not keep the legacy ActionBasedController rig.");
            Assert.That(
                Count("XRInteractionManager"),
                Is.GreaterThanOrEqualTo(1),
                scenePath + " must contain an XRInteractionManager.");
        }

        private static void AssertNoMissingScripts(
            GameObject[] roots,
            string scenePath)
        {
            var missingScripts = roots.Sum(
                root => GameObjectUtility.GetMonoBehavioursWithMissingScriptCount(
                    root));
            Assert.That(
                missingScripts,
                Is.EqualTo(0),
                scenePath + " contains missing MonoBehaviour scripts.");
        }

        private static int CountBehaviours(
            GameObject[] roots,
            string typeName)
        {
            return roots
                .SelectMany(root =>
                    root.GetComponentsInChildren<MonoBehaviour>(true))
                .Count(behaviour =>
                    behaviour != null
                    && behaviour.GetType().Name == typeName);
        }

        private GameObject[] OpenSceneRoots(string scenePath)
        {
            Scene activeScene = SceneManager.GetActiveScene();
            if (string.IsNullOrEmpty(activeScene.path))
            {
                EditorSceneManager.SaveScene(activeScene, k_TempScenePath);
                m_HasTempScene = true;
            }

            m_OpenedScene = EditorSceneManager.OpenScene(
                scenePath,
                OpenSceneMode.Additive);
            m_ShouldCloseScene = true;
            return m_OpenedScene.GetRootGameObjects();
        }

        private void CloseOpenedScene()
        {
            if (m_ShouldCloseScene && m_OpenedScene.IsValid())
                EditorSceneManager.CloseScene(m_OpenedScene, true);

            m_ShouldCloseScene = false;
        }

        private static Transform FindTransform(
            GameObject[] roots,
            string name)
        {
            return roots
                .SelectMany(root =>
                    root.GetComponentsInChildren<Transform>(true))
                .FirstOrDefault(transform => transform.name == name);
        }
    }
}
