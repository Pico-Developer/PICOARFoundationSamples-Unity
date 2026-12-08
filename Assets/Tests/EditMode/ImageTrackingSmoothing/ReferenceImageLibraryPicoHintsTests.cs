using ByteDance.PICO.XR;
using NUnit.Framework;
using UnityEditor;
using UnityEngine.XR.ARSubsystems;

namespace ImageTrackingSmoothing.Tests
{
    public sealed class ReferenceImageLibraryPicoHintsTests
    {
        private const string k_LibraryPath =
            "Assets/Scenes/ImageTracking/Images/ReferenceImageLibrary.asset";
        private const string k_HintsPath =
            "Assets/Scenes/ImageTracking/Images/ReferenceImageLibrary_PicoHints.asset";

        [Test]
        public void HintsAsset_ReferencesTargetLibraryAndMapsStaticDynamicImages()
        {
            XRReferenceImageLibrary library =
                AssetDatabase.LoadAssetAtPath<XRReferenceImageLibrary>(k_LibraryPath);
            PXR_ImageTrackingLibraryHints hints =
                AssetDatabase.LoadAssetAtPath<PXR_ImageTrackingLibraryHints>(
                    k_HintsPath);

            Assert.That(library, Is.Not.Null);
            Assert.That(hints, Is.Not.Null);
            Assert.That(hints.ReferenceLibrary, Is.SameAs(library));

            AssertHint(hints, library, "021_static", true);
            AssertHint(hints, library, "005_dynamic", false);
            AssertHint(hints, library, "Rafflesia", false);
            AssertHint(hints, library, "Logo", false);
            AssertHint(hints, library, "QRCode", false);
        }

        private static void AssertHint(
            PXR_ImageTrackingLibraryHints hints,
            XRReferenceImageLibrary library,
            string imageName,
            bool expectedStatic)
        {
            XRReferenceImage image = FindImage(library, imageName);
            Assert.That(image.name, Is.EqualTo(imageName));
            Assert.That(
                hints.TryGetOptimizeForStaticImage(
                    image.textureGuid,
                    image.name,
                    out bool optimizeForStaticImage),
                Is.True);
            Assert.That(
                optimizeForStaticImage,
                Is.EqualTo(expectedStatic),
                $"{imageName} static hint");
        }

        private static XRReferenceImage FindImage(
            XRReferenceImageLibrary library,
            string imageName)
        {
            for (int index = 0; index < library.count; index++)
            {
                if (library[index].name == imageName)
                {
                    return library[index];
                }
            }

            Assert.Fail($"Reference image '{imageName}' not found.");
            return default;
        }
    }
}
