using System;
using UnityEngine;
using UnityEngine.UI;
using UnityEngine.XR;

namespace ImageTrackingSmoothing
{
    /// <summary>
    /// Owns the image tracking optimization toggle. It must live on a
    /// different GameObject than the bootstrap so disabling the optimization
    /// never disables input handling or status updates.
    /// </summary>
    [DisallowMultipleComponent]
    public sealed class TrackedImageOptimizationController : MonoBehaviour
    {
        private const string k_DefaultStatusPrefix =
            "Image Tracking Optimization: ";

        [SerializeField] private TrackedImagePoseOptimizationBootstrap m_Bootstrap;
        [SerializeField] private Text m_StatusText;
        [SerializeField] private string m_StatusPrefix = k_DefaultStatusPrefix;
        [SerializeField] private bool m_ReadXRInput = true;

        private bool m_PreviousPressed;
        private bool m_HasSynchronizedState;
        private bool m_LastStatusState;

        internal Func<bool> PrimaryButtonPressedProvider { get; set; }

        internal bool IsOptimizationEnabled =>
            m_Bootstrap != null && m_Bootstrap.isActiveAndEnabled;

        private void Awake()
        {
            if (m_Bootstrap == null)
            {
                m_Bootstrap =
                    FindAnyObjectByType<TrackedImagePoseOptimizationBootstrap>();
            }

            if (m_StatusText == null)
            {
                m_StatusText = GetComponentInChildren<Text>(true);
            }
        }

        private void OnEnable()
        {
            m_PreviousPressed = ReadPrimaryButton();
            SynchronizeStatusText(true);
        }

        private void OnDisable()
        {
            m_PreviousPressed = false;
        }

        private void Update()
        {
            if (m_Bootstrap == null)
            {
                return;
            }

            SynchronizeStatusText(false);
            bool pressed = ReadPrimaryButton();
            if (UpdatePressedState(pressed))
            {
                ToggleOptimization();
            }
        }

        public void ToggleOptimization()
        {
            if (m_Bootstrap == null)
            {
                return;
            }

            SetOptimizationEnabled(!m_Bootstrap.enabled);
        }

        public void SetOptimizationEnabled(bool enabled)
        {
            if (m_Bootstrap == null)
            {
                return;
            }

            m_Bootstrap.enabled = enabled;
            SynchronizeStatusText(true);
        }

        internal bool UpdatePressedState(bool pressed)
        {
            bool pressedEdge = pressed && !m_PreviousPressed;
            m_PreviousPressed = pressed;
            return pressedEdge;
        }

        internal void SynchronizeStatusText(bool force)
        {
            if (m_StatusText == null)
            {
                return;
            }

            bool enabled = IsOptimizationEnabled;
            if (!force
                && m_HasSynchronizedState
                && m_LastStatusState == enabled)
            {
                return;
            }

            string prefix = string.IsNullOrEmpty(m_StatusPrefix)
                ? k_DefaultStatusPrefix
                : m_StatusPrefix;
            m_StatusText.text = prefix + (enabled ? "ON" : "OFF");
            m_LastStatusState = enabled;
            m_HasSynchronizedState = true;
        }

        internal void Configure(
            TrackedImagePoseOptimizationBootstrap bootstrap,
            Text statusText)
        {
            m_Bootstrap = bootstrap;
            m_StatusText = statusText;
            SynchronizeStatusText(true);
        }

        private bool ReadPrimaryButton()
        {
            if (PrimaryButtonPressedProvider != null)
            {
                return PrimaryButtonPressedProvider();
            }

            if (!m_ReadXRInput)
            {
                return false;
            }

            InputDevice rightController = InputDevices.GetDeviceAtXRNode(
                XRNode.RightHand);
            return rightController.isValid
                   && rightController.TryGetFeatureValue(
                       CommonUsages.primaryButton,
                       out bool pressed)
                   && pressed;
        }
    }
}
