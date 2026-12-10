# PICO Unity ARFoundation示例
PICO Unity ARFoundation Samples 是一组示例项目，旨在帮助开发者基于PICO Unity Integration SDK理解和使用Unity的AR Foundation框架。PICO Unity ARFoundation示例是根据官方Samples的样式提供了一组PICO Unity Integration SDK支持的功能场景，展示了开发者可以参考的一系列应用案例。这个示例场景主要包括：锚点、meshing、camera、camera特效、人体追踪、面部追踪。开发者可以基于这些场景快速体验PICO Unity Integration SDK提供的对应能力。

## AR Foundation 版本
当前分支适配 AR Foundation 6.5.1。官方示例：https://github.com/Unity-Technologies/arfoundation-samples

## 开发环境

- PICO device's system version: 6.3.0
- Unity：6000.5.11f1

## 编译和安装

构建 Unity 项目后，可将示例 APK 安装到 PICO 4 Ultra 或 PICO Space Pro 上。

各场景支持的机型有所不同。[图像追踪（ImageTracking）](Assets/Scenes/ImageTracking) 场景仅支持 **PICO Space Pro**，并要求 PICO OS 6.2.0 或更高版本。详见 [PICO 图像追踪指南](https://developer-cn.picoxr.com/document/pico-unity-pico-xr-guide/image-tracking/)。

使用USB线将您的PICO设备连接到PC，然后打开命令行窗口，使用以下ADB命令将apk文件安装到设备上：

adb install "filepath\filename.apk"


## 使用指南

有关如何使用该示例的详细信息，请参阅 ()。

## LICENSE
本项目根据 (./License.md)进行许可。
