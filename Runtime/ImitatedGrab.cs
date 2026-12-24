using System;
using System.Collections.Generic;
using UnityEngine;

[AddComponentMenu("Physics/Imitated Grab")]
[DisallowMultipleComponent]
public sealed class ImitatedGrab : MonoBehaviour
{
    [Tooltip("Manual input when animator hand checks are not configured.")]
    public bool isGrabbing;

    [Tooltip("Humanoid animator to sample for finger curl.")]
    public Animator animator;
    public bool checkRightHand;
    public bool checkLeftHand;
    [Min(0f), Tooltip("Additional grab reach around this transform, in world units.")]
    public float grabRadius;

    private const float GrabCurl = -0.4f;
    private static int[] rightFingerMuscles;
    private static int[] leftFingerMuscles;

    private ImitatedPhysics target;
    private Animator poseAnimator;
    private Avatar poseAvatar;
    private HumanPoseHandler poseHandler;
    private HumanPose pose;
    private bool fingersGrabbing;
    private bool grabArmed;

    private bool UsesAnimator => animator && (checkRightHand || checkLeftHand);
    private float GrabReach => Mathf.Max(0f, grabRadius);
    public bool IsGrabbing => UsesAnimator ? fingersGrabbing : isGrabbing;

    private void LateUpdate()
    {
        fingersGrabbing = ReadFingerInput();
        if (!IsGrabbing)
        {
            grabArmed = true;
            Release();
            return;
        }

        if (target && (!target.IsGrabbedBy(transform) || target.allowGrabbing != ImitatedPhysics.Permission.True))
            Release();

        if (!grabArmed)
            return;

        // Consume the closing edge even when there is nothing in reach.
        grabArmed = false;
        target = ImitatedPhysics.GrabClosest(transform, GrabReach);
    }

    private void OnDrawGizmosSelected()
    {
        var previousColor = Gizmos.color;
        Gizmos.color = IsGrabbing ? Color.green : Color.cyan;
        var center = transform.position;
        if (GrabReach > 0f)
            Gizmos.DrawWireSphere(center, GrabReach);
        else
        {
            const float markerSize = 0.01f;
            Gizmos.DrawLine(center - Vector3.right * markerSize, center + Vector3.right * markerSize);
            Gizmos.DrawLine(center - Vector3.up * markerSize, center + Vector3.up * markerSize);
            Gizmos.DrawLine(center - Vector3.forward * markerSize, center + Vector3.forward * markerSize);
        }
        Gizmos.color = previousColor;
    }

    private bool ReadFingerInput()
    {
        if (!UsesAnimator || !animator.isActiveAndEnabled || !animator.isHuman ||
            !animator.avatar || !animator.avatar.isValid)
        {
            DisposePoseHandler();
            return false;
        }

        if (poseAnimator != animator || poseAvatar != animator.avatar)
        {
            DisposePoseHandler();
            poseAnimator = animator;
            poseAvatar = animator.avatar;
            poseHandler = new HumanPoseHandler(poseAvatar, poseAnimator.transform);
        }

        poseHandler.GetHumanPose(ref pose);
        rightFingerMuscles ??= FindFingerMuscles("Right");
        leftFingerMuscles ??= FindFingerMuscles("Left");
        float threshold = GrabCurl;
        return (checkRightHand && HasCurledFinger(rightFingerMuscles, threshold)) ||
            (checkLeftHand && HasCurledFinger(leftFingerMuscles, threshold));
    }

    private bool HasCurledFinger(int[] indices, float threshold)
    {
        // Each pair is the proximal and intermediate joint of the same finger.
        for (int i = 0; i + 1 < indices.Length; i += 2)
        {
            int proximal = indices[i];
            int intermediate = indices[i + 1];
            if (proximal >= 0 && intermediate >= 0 &&
                pose.muscles[proximal] <= threshold && pose.muscles[intermediate] <= threshold)
                return true;
        }
        return false;
    }

    private static int[] FindFingerMuscles(string hand)
    {
        var indices = new List<int>(6);
        string[] names = HumanTrait.MuscleName;
        foreach (string finger in new[] { "Index", "Middle", "Ring" })
        {
            for (int joint = 1; joint <= 2; joint++)
            {
                int index = Array.IndexOf(names, $"{hand} {finger} {joint} Stretched");
                indices.Add(index);
            }
        }
        return indices.ToArray();
    }

    private void OnDisable()
    {
        fingersGrabbing = false;
        grabArmed = false;
        DisposePoseHandler();
        Release();
    }

    private void DisposePoseHandler()
    {
        poseHandler?.Dispose();
        poseHandler = null;
        poseAnimator = null;
        poseAvatar = null;
    }

    private void Release()
    {
        if (target && target.IsGrabbedBy(transform))
            target.ReleaseGrab(transform);
        target = null;
    }
}
