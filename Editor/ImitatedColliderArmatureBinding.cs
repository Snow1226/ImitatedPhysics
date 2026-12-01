using System.Collections.Generic;
using System.Runtime.CompilerServices;
using UnityEngine;
using UnityEngine.Animations;
using VRC.SDKBase.Editor.BuildPipeline;

public sealed class ImitatedColliderArmatureBinding : IVRCSDKPreprocessAvatarCallback
{
    // The avatar armature transformation runs at SDK callback order -11000.
    internal const int ArmatureTransformOrder = -11000;
    private static readonly ConditionalWeakTable<GameObject, GameObject> Bindings =
        new ConditionalWeakTable<GameObject, GameObject>();

    public int callbackOrder => ArmatureTransformOrder - 1;

    public bool OnPreprocessAvatar(GameObject avatarRoot)
    {
        RemoveBinding(avatarRoot);
        var avatar = avatarRoot.transform;
        var targets = new HashSet<Transform>();
        foreach (var collider in avatar.GetComponentsInChildren<ImitatedPhysicsCollider>(true))
        {
            var target = collider.rootTransform;
            if (target && target != collider.transform && target.IsChildOf(avatar))
                targets.Add(target);
        }
        if (targets.Count == 0)
            return true;

        // Modular Avatar preserves merged bones referenced by built-in constraints.
        // The inactive constraint exists only while the avatar hierarchy is processed.
        var holder = new GameObject("Imitated Physics Collider Bindings");
        holder.SetActive(false);
        holder.transform.SetParent(avatar, false);
        var constraint = holder.AddComponent<ParentConstraint>();
        foreach (var target in targets)
            constraint.AddSource(new ConstraintSource { sourceTransform = target });
        Bindings.Add(avatarRoot, holder);
        return true;
    }

    internal static void RemoveBinding(GameObject avatarRoot)
    {
        if (!Bindings.TryGetValue(avatarRoot, out var holder))
            return;

        Bindings.Remove(avatarRoot);
        if (holder)
            Object.DestroyImmediate(holder);
    }
}

public sealed class ImitatedColliderArmatureBindingCleanup : IVRCSDKPreprocessAvatarCallback
{
    public int callbackOrder => ImitatedColliderArmatureBinding.ArmatureTransformOrder + 1;

    public bool OnPreprocessAvatar(GameObject avatarRoot)
    {
        ImitatedColliderArmatureBinding.RemoveBinding(avatarRoot);
        return true;
    }
}
