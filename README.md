# PICO Unity AR Foundation Samples
The PICO Unity AR Foundation Samples are a collection of sample scenes designed to help developers understand and use Unity's AR Foundation framework with the PICO Unity Integration SDK. These samples follow the style of Unity's official AR Foundation Samples and provide a set of functional scenarios supported by the PICO Unity Integration SDK, showcasing a variety of use cases developers can reference. The sample scenes mainly include features such as anchors, meshing, camera, human body tracking, face tracking. Developers can quickly experience the capabilities provided by the PICO Unity Integration SDK through these sample scenarios.

# AR Foundation Version
This branch is adapted to AR Foundation 6.5.1. Upstream samples: https://github.com/Unity-Technologies/arfoundation-samples

# Development Environment

- PICO device's system version: 6.3.0
- Unity: 6000.5.11f1

# Build and Installation

Build the Unity project and install the sample APK on a PICO 4 Ultra or PICO Space Pro.

Device support varies by scene. The [ImageTracking](Assets/Scenes/ImageTracking) scenes run only on **PICO Space Pro** and require PICO OS 6.2.0 or later. See the [PICO image tracking guide](https://developer.picoxr.com/document/pico-unity-pico-xr-guide/image-tracking/).

Use a USB cable to connect your PICO device to your PC, then open a command line window and use the following ADB command to install the APK file on the device:
adb install "filepath\filename.apk"

# User Guide

For detailed information on how to use the sample, please refer to the [documentation page](https://developer.picoxr.com/document/unity/ar-foundation-for-pico-unity-integration-sdk/).
LICENSE This project is licensed under (./License.md).
