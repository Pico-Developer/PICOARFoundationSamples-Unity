#if ENABLE_PICO_XR_SDK || ENABLE_PICO_OPENXR_SDK
#if AR_FOUNDATION_5 || AR_FOUNDATION_6
using Unity.Collections;
using UnityEngine;
using UnityEngine.XR.ARSubsystems;
#if ENABLE_PICO_OPENXR_SDK
using ByteDance.PICO.OpenXR;
#endif

namespace ByteDance.PICO.XR
{
    public class PXR_HumanBodySubsystem : XRHumanBodySubsystem
    {
        internal const string k_SubsystemId = "PXR_HumanBodySubsystem";

        class HumanBodyProvider : Provider
        {
            bool isBodyTrackingSupported = false;
            bool init = false;
            private bool providerRunning = false;
            private bool bodyTrackingServiceRequested = false;
            private bool bodyTrackingSupportKnown = false;
            private bool bodyTrackingStarted = false;
            private bool bodyTrackingStateValid = false;
            private bool startupStateLogged = false;
            private float nextInitializationRetryTime = 0f;
            const float k_InitializationRetryInterval = 0.5f;

            private BodyTrackingGetDataInfo bdi = new BodyTrackingGetDataInfo();
            private BodyTrackingData bd = new BodyTrackingData();
            BodyTrackingStatus bs = new BodyTrackingStatus();
            bool istracking = false;

            // Calibration state.
            const float k_CalibrationRequestCooldown = 2.0f;
            const float k_CalibrationRecheckInterval = 0.5f;
            const float k_CalibrationReturnFallbackDelay = 5.0f;
            enum CalibrationPhase
            {
                Idle,
                Launching,
                WaitingForReturn,
                Rechecking
            }

            private bool calibrationPrompted = false;
            private CalibrationPhase calibrationPhase = CalibrationPhase.Idle;
            private float nextCalibrationRecheckTime = 0f;
            private float calibrationReturnFallbackTime = 0f;
            private float lastCalibrationRequestTime = -100f;
            private bool subscribedFocusChanged = false;
            private bool applicationFocused = true;

            public override void Start()
            {
                PLog.i(k_SubsystemId, "Start");
                ResetTrackingState();
                providerRunning = true;
                init = true;
                if (!subscribedFocusChanged)
                {
                    Application.focusChanged += OnApplicationFocusChanged;
                    subscribedFocusChanged = true;
                }
            }

            public override void Stop()
            {
                PLog.i(k_SubsystemId, "Stop");
                bool shouldStopTracking = bodyTrackingStarted;
                providerRunning = false;
                init = false;
                UnsubscribeFocusChanged();
                ResetTrackingState();
#if UNITY_ANDROID && !UNITY_EDITOR
                if (shouldStopTracking)
                {
#if ENABLE_PICO_OPENXR_SDK
                    int ret = BodyTrackingFeature.StopBodyTracking();
#else
                    int ret = PXR_MotionTracking.StopBodyTracking();
#endif
                    if (ret != 0)
                    {
                        PLog.w(k_SubsystemId, $"Failed to stop body tracking, ret={ret}.");
                    }
                }
#endif
            }

            public override void Destroy()
            {
                PLog.i(k_SubsystemId, "Destroy");
                Stop();
            }

            private void UnsubscribeFocusChanged()
            {
                if (!subscribedFocusChanged)
                {
                    return;
                }

                Application.focusChanged -= OnApplicationFocusChanged;
                subscribedFocusChanged = false;
            }

            public override void GetSkeleton(TrackableId trackableId, Allocator allocator, ref NativeArray<XRHumanBodyJoint> skeleton)
            {
                PLog.d(k_SubsystemId, $"GetSkeleton isBodyTrackingSupported={isBodyTrackingSupported}");
#if UNITY_ANDROID && !UNITY_EDITOR
                if (providerRunning && bodyTrackingStarted && bodyTrackingStateValid
                    && PXR_ProjectSetting.GetProjectConfig().bodyTracking)
                {
                    // Body tracking state is refreshed once per frame in GetChanges.
                    if (bs.stateCode != BodyTrackingStatusCode.BT_VALID)
                    {
                        return;
                    }

                    int ret = -1;

#if ENABLE_PICO_OPENXR_SDK
                ret = BodyTrackingFeature.GetBodyTrackingData(ref bdi, ref bd);
#else
                    ret = PXR_MotionTracking.GetBodyTrackingData(ref bdi, ref bd);
#endif

                    // if the return is successful
                    if (ret == 0)
                    {
                        skeleton = new NativeArray<XRHumanBodyJoint>((int)BodyTrackerRole.ROLE_NUM, allocator);
                        for (int i = 0; i < (int)BodyTrackerRole.ROLE_NUM; i++)
                        {
                            BodyTrackerTransPose localPose = bd.roleDatas[i].localPose;
                            Vector3 pos = new Vector3((float)bd.roleDatas[i].localPose.PosX, (float)bd.roleDatas[i].localPose.PosY,
                                (float)bd.roleDatas[i].localPose.PosZ);
                            Quaternion qu = new Quaternion((float)bd.roleDatas[i].localPose.RotQx, (float)bd.roleDatas[i].localPose.RotQy,
                                (float)bd.roleDatas[i].localPose.RotQz, (float)bd.roleDatas[i].localPose.RotQw);

                            if (i == 0)
                            {
                                qu *= Quaternion.Euler(new Vector3(0, 180, 0));
                            }
                            else if (i == 1)
                            {
                                qu *= Quaternion.Euler(new Vector3(0, 0, -95));
                            }
                            else if (i == 2)
                            {
                                qu *= Quaternion.Euler(new Vector3(0, 0, 95));
                            }
                            else if (i == 4)
                            {
                                qu *= Quaternion.Euler(new Vector3(0, 0, -90));
                            }
                            else if (i == 3 || i == 5 || i == 12)
                            {
                                qu *= Quaternion.Euler(new Vector3(0, 0, 90));
                            }
                            else if (i == 7)
                            {
                                qu *= Quaternion.Euler(new Vector3(180, -90, 0));
                            }
                            else if (i == 6 || i == 9 || i == 15)
                            {
                                qu *= Quaternion.Euler(new Vector3(0, 90, 90));
                            }
                            else if (i == 8 || i == 10 || i == 11)
                            {
                                qu *= Quaternion.Euler(new Vector3(0, 90, 0));
                            }
                            else if (i == 13 || i == 14 || i == 16 || i == 17 || i == 18 || i == 19 || i == 20)
                            {
                                qu *= Quaternion.Euler(new Vector3(0, 0, 180));
                            }
                            else if (i == 21)
                            {
                                qu *= Quaternion.Euler(new Vector3(180, 0, 180));
                            }

                            Pose pose = new Pose(pos, qu);
                            XRHumanBodyJoint mXRHumanBodyJoint = new XRHumanBodyJoint(i, 0, Vector3.one, pose, Vector3.one, pose, true);
                            skeleton[i] = mXRHumanBodyJoint;
                        }
                    }
                }
#endif
            }

            public override TrackableChanges<XRHumanBody> GetChanges(XRHumanBody defaultHumanBody, Allocator allocator)
            {
                PLog.d(k_SubsystemId, $"GetChanges init={init}, bodyTracking={PXR_ProjectSetting.GetProjectConfig().bodyTracking} ");
                bodyTrackingStateValid = false;
                if (!providerRunning)
                {
                    return new TrackableChanges<XRHumanBody>(0, 0, 0, allocator);
                }

                // Poll as well, because an application resume may not emit a focus event.
                if (Application.isFocused != applicationFocused)
                {
                    OnApplicationFocusChanged(Application.isFocused);
                }

                if (PXR_ProjectSetting.GetProjectConfig().bodyTracking && Application.isFocused
                    && EnsureBodyTrackingStarted())
                {
                    UpdateBodyTrackingState();
                    ProcessCalibration();
                }

                if (init)
                {
                    init = false;
                    return new TrackableChanges<XRHumanBody>(1, 0, 0, allocator);
                }

                return new TrackableChanges<XRHumanBody>(0, 1, 0, allocator);
            }

            private bool EnsureBodyTrackingStarted()
            {
#if UNITY_ANDROID && !UNITY_EDITOR
                if (bodyTrackingStarted)
                {
                    return true;
                }

                if ((bodyTrackingSupportKnown && !isBodyTrackingSupported)
                    || Time.realtimeSinceStartup < nextInitializationRetryTime)
                {
                    return false;
                }

                nextInitializationRetryTime = Time.realtimeSinceStartup + k_InitializationRetryInterval;
                if (!bodyTrackingServiceRequested)
                {
                    int serviceRet = PXR_Plugin.MotionTracking.UPxr_WantBodyTrackingService();
                    if (serviceRet != 0)
                    {
                        PLog.w(k_SubsystemId, $"Failed to request body tracking service, ret={serviceRet}.");
                        return false;
                    }

                    bodyTrackingServiceRequested = true;
                }

                if (!bodyTrackingSupportKnown)
                {
#if ENABLE_PICO_OPENXR_SDK
                    isBodyTrackingSupported = BodyTrackingFeature.IsBodyTrackingSupported();
                    // This API cannot distinguish unsupported from a failed support query.
                    bodyTrackingSupportKnown = isBodyTrackingSupported;
#else
                    bool supported = false;
                    int supportRet = PXR_MotionTracking.GetBodyTrackingSupported(ref supported);
                    if (supportRet != 0)
                    {
                        PLog.w(k_SubsystemId, $"Failed to query body tracking support, ret={supportRet}.");
                        return false;
                    }

                    isBodyTrackingSupported = supported;
                    bodyTrackingSupportKnown = true;
#endif
                }

                if (!isBodyTrackingSupported)
                {
                    return false;
                }

                BodyTrackingBoneLength bones = new BodyTrackingBoneLength();
#if ENABLE_PICO_OPENXR_SDK
                int startRet = BodyTrackingFeature.StartBodyTracking(BodyJointSet.BODY_JOINT_SET_BODY_FULL_START, bones);
#else
                int startRet = PXR_MotionTracking.StartBodyTracking(BodyJointSet.BODY_JOINT_SET_BODY_FULL_START, bones);
#endif
                if (startRet != 0)
                {
                    PLog.w(k_SubsystemId, $"Failed to start body tracking, ret={startRet}.");
                    return false;
                }

                bodyTrackingStarted = true;
                return true;
#else
                return false;
#endif
            }

            private void UpdateBodyTrackingState()
            {
                if (!bodyTrackingStarted || !PXR_ProjectSetting.GetProjectConfig().bodyTracking)
                {
                    return;
                }

                bool tracking = false;
                BodyTrackingStatus state = new BodyTrackingStatus();
#if ENABLE_PICO_OPENXR_SDK
                int ret = BodyTrackingFeature.GetBodyTrackingState(ref tracking, ref state);
#else
                int ret = PXR_MotionTracking.GetBodyTrackingState(ref tracking, ref state);
#endif
                if (ret != 0)
                {
                    return;
                }

                istracking = tracking;
                bs = state;
                bodyTrackingStateValid = true;

                // Log the reason once per provider run instead of on every frame.
                if (!startupStateLogged)
                {
                    startupStateLogged = true;
                    PLog.i(k_SubsystemId, $"Body tracking startup state. isTracking={tracking}, stateCode={state.stateCode}, message={state.message}.");
                }

                // Re-arm the automatic prompt after a successful calibration.
                if (bs.stateCode == BodyTrackingStatusCode.BT_VALID)
                {
                    calibrationPrompted = false;
                }
            }

            private void ProcessCalibration()
            {
                if (calibrationPhase == CalibrationPhase.WaitingForReturn
                    && Time.realtimeSinceStartup >= calibrationReturnFallbackTime)
                {
                    // Some system interfaces do not produce an observable focus transition.
                    BeginCalibrationRecheck();
                    PLog.d(k_SubsystemId, "Rechecking calibration without an observed focus transition.");
                }

                if (calibrationPhase == CalibrationPhase.Rechecking)
                {
                    if (bodyTrackingStateValid && Time.realtimeSinceStartup >= nextCalibrationRecheckTime)
                    {
                        calibrationPhase = CalibrationPhase.Idle;
                        PLog.i(k_SubsystemId, $"Calibration recheck completed. stateCode={bs.stateCode}, message={bs.message}");
                    }

                    return;
                }

                if (calibrationPhase != CalibrationPhase.Idle)
                {
                    return;
                }

                if (calibrationPrompted || !NeedCalibration()
                    || Time.realtimeSinceStartup - lastCalibrationRequestTime < k_CalibrationRequestCooldown)
                {
                    return;
                }

                PLog.i(k_SubsystemId, $"Body tracking requires calibration. stateCode={bs.stateCode}, message={bs.message}");
                RequestCalibrationInternal();
            }

            private bool NeedCalibration()
            {
                return providerRunning
                    && bodyTrackingStarted
                    && bodyTrackingStateValid
                    && isBodyTrackingSupported
                    && PXR_ProjectSetting.GetProjectConfig().bodyTracking
                    && bs.stateCode != BodyTrackingStatusCode.BT_VALID
                    && bs.message == BodyTrackingMessage.BT_MESSAGE_TRACKER_NOT_CALIBRATED;
            }

            public int RequestCalibration()
            {
                return RequestCalibrationInternal();
            }

            private int RequestCalibrationInternal()
            {
                if (!providerRunning || !bodyTrackingStarted || !isBodyTrackingSupported
                    || !PXR_ProjectSetting.GetProjectConfig().bodyTracking || !Application.isFocused)
                {
                    PLog.w(k_SubsystemId, "Cannot start calibration: tracking must be running, supported, enabled and in the foreground.");
                    return -1;
                }

                if (calibrationPhase != CalibrationPhase.Idle)
                {
                    PLog.d(k_SubsystemId, "Calibration request ignored because another request is in progress.");
                    return -1;
                }

                if (Time.realtimeSinceStartup - lastCalibrationRequestTime < k_CalibrationRequestCooldown)
                {
                    PLog.d(k_SubsystemId, "Calibration request ignored because the cooldown is active.");
                    return -1;
                }

                lastCalibrationRequestTime = Time.realtimeSinceStartup;
                calibrationPhase = CalibrationPhase.Launching;

                int ret;
#if ENABLE_PICO_OPENXR_SDK
                ret = BodyTrackingFeature.StartMotionTrackerCalibApp();
#else
                ret = PXR_MotionTracking.StartMotionTrackerCalibApp();
#endif

                if (ret != 0)
                {
                    calibrationPhase = CalibrationPhase.Idle;
                    PLog.w(k_SubsystemId, $"Failed to launch the calibration app, ret={ret}.");
                    return ret;
                }

                calibrationPrompted = true;
                // Preserve focus callbacks that occurred synchronously during the request.
                if (calibrationPhase == CalibrationPhase.Launching)
                {
                    calibrationPhase = CalibrationPhase.WaitingForReturn;
                    calibrationReturnFallbackTime = Time.realtimeSinceStartup + k_CalibrationReturnFallbackDelay;
                }
                PLog.i(k_SubsystemId, "Calibration app launched.");
                return ret;
            }

            private void OnApplicationFocusChanged(bool hasFocus)
            {
                applicationFocused = hasFocus;
                if (!hasFocus)
                {
                    bodyTrackingStateValid = false;
                    if (calibrationPhase == CalibrationPhase.Launching
                        || calibrationPhase == CalibrationPhase.WaitingForReturn)
                    {
                        calibrationPhase = CalibrationPhase.WaitingForReturn;
                        calibrationReturnFallbackTime = float.PositiveInfinity;
                    }

                    return;
                }

                if (calibrationPhase == CalibrationPhase.WaitingForReturn)
                {
                    BeginCalibrationRecheck();
                    PLog.d(k_SubsystemId, "Application regained focus after the calibration app.");
                }
            }

            private void BeginCalibrationRecheck()
            {
                calibrationPhase = CalibrationPhase.Rechecking;
                nextCalibrationRecheckTime = Time.realtimeSinceStartup + k_CalibrationRecheckInterval;
            }

            private void ResetCalibrationState()
            {
                calibrationPrompted = false;
                calibrationPhase = CalibrationPhase.Idle;
                nextCalibrationRecheckTime = 0f;
                calibrationReturnFallbackTime = 0f;
                lastCalibrationRequestTime = -100f;
            }

            private void ResetTrackingState()
            {
                isBodyTrackingSupported = false;
                bodyTrackingServiceRequested = false;
                bodyTrackingSupportKnown = false;
                bodyTrackingStarted = false;
                bodyTrackingStateValid = false;
                startupStateLogged = false;
                istracking = false;
                bs = new BodyTrackingStatus();
                nextInitializationRetryTime = 0f;
                applicationFocused = Application.isFocused;
                ResetCalibrationState();
            }
        }

        /// <summary>Requests the system calibration app for PICO Motion Tracker.</summary>
        /// <returns>0 if the request succeeds, or a non-zero value otherwise.</returns>
        public int RequestCalibration()
        {
            if (!running)
            {
                return -1;
            }

            if (provider is HumanBodyProvider humanBodyProvider)
            {
                return humanBodyProvider.RequestCalibration();
            }

            return -1;
        }

        [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.SubsystemRegistration)]
        static void RegisterDescriptor()
        {
            PLog.i(k_SubsystemId, "RegisterDescriptor");
#if AR_FOUNDATION_5
            var mXRHumanBodySubsystemCinfo = new XRHumanBodySubsystemCinfo
#endif

#if AR_FOUNDATION_6
        var mXRHumanBodySubsystemCinfo = new XRHumanBodySubsystemDescriptor.Cinfo
#endif
            {
                id = k_SubsystemId,
                providerType = typeof(HumanBodyProvider),
                subsystemTypeOverride = typeof(PXR_HumanBodySubsystem),
                supportsHumanBody2D = false,
                supportsHumanBody3D = true,
                supportsHumanBody3DScaleEstimation = true,
            };

#if AR_FOUNDATION_6
        XRHumanBodySubsystemDescriptor.Register(mXRHumanBodySubsystemCinfo);
#endif

#if AR_FOUNDATION_5
            if (!Register(mXRHumanBodySubsystemCinfo))
            {
                PLog.e(k_SubsystemId, $"Failed to register the {k_SubsystemId} subsystem.");
            }
            else
            {
                PLog.i(k_SubsystemId, $"success to register the {k_SubsystemId} subsystem.");
            }
#endif

        }

    }
}
#endif
#endif
