using System.Linq;
using ByteDance.PICO.XR;
using NUnit.Framework;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;
using UnityEngine.TestTools;
using UnityEngine.UI;
using UnityEngine.XR.ARFoundation;

namespace ImageTrackingSmoothing.Tests
{
    public sealed class BasicImageTrackingWiringEditModeTests
    {
        private const string k_ImageTrackingScenePath =
            "Assets/Scenes/ImageTracking/BasicImageTracking/BasicImageTracking.unity";
        private const string k_PicoMenuScenePath =
            "Assets/Scenes/PICO/PICOMenu.unity";
        private const string k_PicoAnchorsScenePath =
            "Assets/Scenes/PICO/PICOAnchors.unity";
        private const string k_PicoHintsPath =
            "Assets/Scenes/ImageTracking/Images/ReferenceImageLibrary_PicoHints.asset";
        private const string k_StatusPrefix = "Image Tracking Optimization: ";

        private const string k_TempScenePath =
            "Assets/Tests/EditMode/ImageTrackingSmoothing/AIFlowEmptyTemp.unity";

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
            if (m_ShouldCloseScene && m_OpenedScene.IsValid())
            {
                EditorSceneManager.CloseScene(m_OpenedScene, true);
            }

            if (m_HasTempScene)
            {
                AssetDatabase.DeleteAsset(k_TempScenePath);
            }

            m_HasTempScene = false;
            m_ShouldCloseScene = false;
            LogAssert.ignoreFailingMessages = false;
        }

        [Test]
        public void BasicImageTrackingScene_HasDefaultOnOptimizationWiring()
        {
            GameObject[] roots = OpenSceneRoots(k_ImageTrackingScenePath);

            TrackedImagePoseOptimizationBootstrap bootstrap =
                FindComponent<TrackedImagePoseOptimizationBootstrap>(roots);
            TrackedImageOptimizationController controller =
                FindComponent<TrackedImageOptimizationController>(roots);

            Assert.That(bootstrap, Is.Not.Null);
            Assert.That(controller, Is.Not.Null);
            Assert.That(bootstrap.enabled, Is.True);
            Assert.That(
                controller.gameObject,
                Is.Not.SameAs(bootstrap.gameObject));
            Assert.That(
                bootstrap.GetComponent<ARTrackedImageManager>(),
                Is.Not.Null);

            ARTrackedImageManager manager =
                bootstrap.GetComponent<ARTrackedImageManager>();
            Assert.That(manager.trackedImagePrefab, Is.Not.Null);
            Assert.That(
                manager.trackedImagePrefab
                    .GetComponent<TrackedImageReferenceVisual>(),
                Is.Not.Null);

            Text statusText = FindStatusText(roots);
            Assert.That(statusText, Is.Not.Null);
            Assert.That(
                statusText.text,
                Is.EqualTo(k_StatusPrefix + "ON"));

            var serializedController = new SerializedObject(controller);
            Assert.That(
                serializedController.FindProperty("m_Bootstrap")
                    .objectReferenceValue,
                Is.SameAs(bootstrap));
            Assert.That(
                serializedController.FindProperty("m_StatusText")
                    .objectReferenceValue,
                Is.SameAs(statusText));

            PXR_ImageTrackingLibraryHints hints =
                AssetDatabase.LoadAssetAtPath<PXR_ImageTrackingLibraryHints>(
                    k_PicoHintsPath);
            Assert.That(hints, Is.Not.Null);
            var serializedBootstrap = new SerializedObject(bootstrap);
            Assert.That(
                serializedBootstrap.FindProperty("m_ClientLibraryHints")
                    .objectReferenceValue,
                Is.SameAs(hints));

            MonoBehaviour picoManager = bootstrap
                .GetComponents<MonoBehaviour>()
                .FirstOrDefault(
                    component => component != null
                                 && component.GetType().Name == "PXR_Manager");
            Assert.That(picoManager, Is.Not.Null);
            var serializedPicoManager = new SerializedObject(picoManager);
            Assert.That(
                serializedPicoManager.FindProperty("bodyTracking").intValue,
                Is.EqualTo(1));
        }

        [Test]
        public void BasicImageTrackingScene_BackButtonIsInsideScreenBounds()
        {
            GameObject[] roots = OpenSceneRoots(k_ImageTrackingScenePath);

            Transform backButton = FindTransform(roots, "BackButton");
            Assert.That(backButton, Is.Not.Null);

            RectTransform rectTransform = backButton as RectTransform;
            Assert.That(rectTransform, Is.Not.Null);
            Assert.That(rectTransform.anchorMin, Is.EqualTo(Vector2.one));
            Assert.That(rectTransform.anchorMax, Is.EqualTo(Vector2.one));

            Vector2 anchoredPosition = rectTransform.anchoredPosition;
            Vector2 halfSize = rectTransform.rect.size * 0.5f;
            Assert.That(
                anchoredPosition.x,
                Is.LessThanOrEqualTo(-halfSize.x),
                "The back button must be inset from the top-right corner horizontally.");
            Assert.That(
                anchoredPosition.y,
                Is.LessThanOrEqualTo(-halfSize.y),
                "The back button must be inset from the top-right corner vertically.");

            Canvas backButtonCanvas =
                backButton.GetComponentInParent<Canvas>();
            Assert.That(backButtonCanvas, Is.Not.Null);
            Assert.That(
                backButtonCanvas.renderMode,
                Is.EqualTo(RenderMode.WorldSpace),
                "A Screen Space Overlay canvas is not rendered or clickable in the PICO XR view.");
            Assert.That(
                backButtonCanvas.transform.localScale.x,
                Is.GreaterThan(0f),
                "A world-space back button canvas needs a non-zero scale.");
            Assert.That(
                backButtonCanvas
                    .GetComponents<MonoBehaviour>()
                    .Any(
                        component => component != null
                                     && component.GetType().Name
                                         == "TrackedDeviceGraphicRaycaster"),
                Is.True,
                "The back button canvas must use a TrackedDeviceGraphicRaycaster for XR ray interaction.");
        }

        [Test]
        public void AllEnabledBuildScenes_RequestFloorTrackingOrigin()
        {
            var enabledScenes = EditorBuildSettings.scenes
                .Where(scene => scene.enabled)
                .ToArray();
            Assert.That(enabledScenes, Is.Not.Empty);

            int scenesWithXrOrigin = 0;
            foreach (var buildScene in enabledScenes)
            {
                GameObject[] roots = OpenSceneRoots(buildScene.path);
                try
                {
                    MonoBehaviour xrOrigin =
                        FindMonoBehaviourByName(roots, "XROrigin");
                    if (xrOrigin == null)
                    {
                        continue;
                    }

                    var serializedOrigin = new SerializedObject(xrOrigin);
                    Assert.That(
                        serializedOrigin
                            .FindProperty("m_RequestedTrackingOriginMode")
                            .intValue,
                        Is.EqualTo(2),
                        buildScene.path
                        + " must request the Floor tracking origin mode.");
                    scenesWithXrOrigin++;
                }
                finally
                {
                    CloseOpenedScene();
                }
            }

            Assert.That(scenesWithXrOrigin, Is.GreaterThanOrEqualTo(6));
        }

        [Test]
        public void FloorTrackingUi_IsPositionedAboveFloor()
        {
            GameObject[] imageTrackingRoots =
                OpenSceneRoots(k_ImageTrackingScenePath);
            try
            {
                Text statusText = FindStatusText(imageTrackingRoots);
                Assert.That(statusText, Is.Not.Null);
                Canvas statusCanvas =
                    statusText.GetComponentInParent<Canvas>();
                Assert.That(statusCanvas, Is.Not.Null);
                Assert.That(
                    statusCanvas.transform.position.y,
                    Is.GreaterThanOrEqualTo(1.7f),
                    "The optimization status text must sit near eye height in Floor mode.");

                Transform backButton =
                    FindTransform(imageTrackingRoots, "BackButton");
                Assert.That(backButton, Is.Not.Null);
                Canvas backButtonCanvas =
                    backButton.GetComponentInParent<Canvas>();
                Assert.That(backButtonCanvas, Is.Not.Null);
                Assert.That(
                    backButtonCanvas.transform.position.y,
                    Is.GreaterThanOrEqualTo(1.4f),
                    "The back button canvas must sit near eye height in Floor mode.");
                Assert.That(
                    backButtonCanvas.transform.position.x,
                    Is.GreaterThanOrEqualTo(0.5f),
                    "The back button canvas must be offset from the status text.");
            }
            finally
            {
                CloseOpenedScene();
            }

            GameObject[] anchorsRoots =
                OpenSceneRoots(k_PicoAnchorsScenePath);
            try
            {
                Text clearAllText = anchorsRoots
                    .SelectMany(
                        root => root.GetComponentsInChildren<Text>(true))
                    .FirstOrDefault(text => text.text == "ClearAllAnchors");
                Assert.That(clearAllText, Is.Not.Null);
                Canvas clearAllCanvas =
                    clearAllText.GetComponentInParent<Canvas>();
                Assert.That(clearAllCanvas, Is.Not.Null);
                Assert.That(
                    clearAllCanvas.GetComponentInParent<Camera>(),
                    Is.Not.Null,
                    "The ClearAllAnchors button must stay camera-relative so Floor mode keeps it at eye height.");
                Assert.That(
                    clearAllCanvas.transform.localPosition.z,
                    Is.GreaterThanOrEqualTo(0.5f),
                    "The ClearAllAnchors button must be in front of the camera.");
            }
            finally
            {
                CloseOpenedScene();
            }
        }

        [Test]
        public void BuildSettings_ContainsEnabledBasicImageTracking()
        {
            Assert.That(
                EditorBuildSettings.scenes.Any(
                    scene => scene.path == k_ImageTrackingScenePath
                             && scene.enabled),
                Is.True);
        }

        [Test]
        public void PicomMenu_HasImageTrackingButtonAndKeepsExistingEntries()
        {
            GameObject[] roots = OpenSceneRoots(k_PicoMenuScenePath);

            Transform mainMenu = FindTransform(roots, "Main Menu");
            Assert.That(mainMenu, Is.Not.Null);
            Assert.That(mainMenu.childCount, Is.EqualTo(5));
            Assert.That(FindTransform(roots, "FaceBlendShapes"), Is.Not.Null);
            Assert.That(FindTransform(roots, "Anchors"), Is.Not.Null);
            Assert.That(FindTransform(roots, "Meshing"), Is.Not.Null);
            Assert.That(
                FindTransform(roots, "Human Body Tracking 3D"),
                Is.Not.Null);

            Transform imageTracking = FindTransform(roots, "Image Tracking");
            Assert.That(imageTracking, Is.Not.Null);
            Button button = imageTracking.GetComponent<Button>();
            Assert.That(button, Is.Not.Null);

            var serializedButton = new SerializedObject(button);
            SerializedProperty calls = serializedButton.FindProperty(
                "m_OnClick.m_PersistentCalls.m_Calls");
            Assert.That(calls, Is.Not.Null);
            Assert.That(calls.arraySize, Is.EqualTo(1));

            SerializedProperty call = calls.GetArrayElementAtIndex(0);
            Assert.That(
                call.FindPropertyRelative("m_MethodName").stringValue,
                Is.EqualTo("LoadScene"));
            Assert.That(
                call.FindPropertyRelative("m_Arguments.m_StringArgument")
                    .stringValue,
                Is.EqualTo("BasicImageTracking"));
            Assert.That(
                call.FindPropertyRelative("m_TargetAssemblyTypeName")
                    .stringValue,
                Does.Contain("ARSceneSelectUI"));
        }

        private GameObject[] OpenSceneRoots(string scenePath)
        {
            // Additive scene opening requires the active scene to be saved.
            // Batch mode starts with an untitled empty scene, so save it to a
            // temporary asset that is removed in TearDown.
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

        private static T FindComponent<T>(GameObject[] roots)
            where T : Component
        {
            return roots
                .SelectMany(
                    root => root.GetComponentsInChildren<T>(true))
                .FirstOrDefault();
        }

        private static Text FindStatusText(GameObject[] roots)
        {
            return roots
                .SelectMany(root => root.GetComponentsInChildren<Text>(true))
                .FirstOrDefault(
                    text => text.text != null
                            && text.text.StartsWith(k_StatusPrefix));
        }

        private void CloseOpenedScene()
        {
            if (m_ShouldCloseScene && m_OpenedScene.IsValid())
            {
                EditorSceneManager.CloseScene(m_OpenedScene, true);
            }

            m_ShouldCloseScene = false;
        }

        private static Transform FindTransform(
            GameObject[] roots,
            string name)
        {
            return roots
                .SelectMany(
                    root => root.GetComponentsInChildren<Transform>(true))
                .FirstOrDefault(transform => transform.name == name);
        }

        private static MonoBehaviour FindMonoBehaviourByName(
            GameObject[] roots,
            string typeName)
        {
            return roots
                .SelectMany(
                    root => root.GetComponentsInChildren<MonoBehaviour>(true))
                .FirstOrDefault(
                    component => component != null
                                 && component.GetType().Name == typeName);
        }


    }
}
