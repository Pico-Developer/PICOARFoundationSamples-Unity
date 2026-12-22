using System.Collections;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.XR.ARFoundation;
using UnityEngine.XR.ARSubsystems;

namespace UnityEngine.XR.ARFoundation.Samples
{
    /// <summary>
    /// Manages the label and plane material color for each recognized plane based on
    /// the PlaneClassifications enumeration defined in ARSubsystems.
    /// </summary>

    [RequireComponent(typeof(ARPlane))]
    [RequireComponent(typeof(MeshRenderer))]
    public class PlaneClassificationLabeler : MonoBehaviour
    {
        ARPlane m_ARPlane;
        MeshRenderer m_PlaneMeshRenderer;
        TextMesh m_TextMesh;
        GameObject m_TextObj;
        Vector3 m_TextFlipVec = new Vector3(0, 180, 0);

        void Awake()
        {
            m_ARPlane = GetComponent<ARPlane>();
            m_PlaneMeshRenderer = GetComponent<MeshRenderer>();

            // Setup label
            m_TextObj = new GameObject();
            m_TextMesh = m_TextObj.AddComponent<TextMesh>();
            m_TextMesh.characterSize = 0.05f;
            m_TextMesh.color = Color.black;
        }

        void Update()
        {
            UpdateLabel();
            UpdatePlaneColor();
        }

        void UpdateLabel()
        {
            // Update text
            m_TextMesh.text = m_ARPlane.classifications.ToString();

            // Update Pose
            m_TextObj.transform.position = m_ARPlane.center;
            m_TextObj.transform.LookAt(Camera.main.transform);
            m_TextObj.transform.Rotate(m_TextFlipVec);
        }

        void UpdatePlaneColor()
        {
            Color planeMatColor = Color.cyan;

            switch (m_ARPlane.classifications)
            {
                case PlaneClassifications.None:
                    planeMatColor = Color.cyan;
                    break;
                case PlaneClassifications.WallFace:
                    planeMatColor = Color.white;
                    break;
                case PlaneClassifications.Floor:
                    planeMatColor = Color.green;
                    break;
                case PlaneClassifications.Ceiling:
                    planeMatColor = Color.blue;
                    break;
                case PlaneClassifications.Table:
                    planeMatColor = Color.yellow;
                    break;
                case PlaneClassifications.Couch:
                case PlaneClassifications.Seat:
                    planeMatColor = Color.magenta;
                    break;
                case PlaneClassifications.DoorFrame:
                    planeMatColor = Color.red;
                    break;
                case PlaneClassifications.WindowFrame:
                    planeMatColor = Color.clear;
                    break;
                case PlaneClassifications.Other:
                    planeMatColor = Color.black;
                    break;
            }

            planeMatColor.a = 0.33f;
            m_PlaneMeshRenderer.material.color = planeMatColor;
        }

        void OnDestroy()
        {
            Destroy(m_TextObj);
        }
    }
}
