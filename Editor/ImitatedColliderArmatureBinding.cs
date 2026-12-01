using System.Collections.Generic;
using System.Linq;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.Animations;

internal static class ImitatedColliderArmatureBinding
{
    private const string HolderName = "Imitated Physics Collider Bindings";
    private const string Operation = "Refresh Imitated Collider Bindings";
    private const string MenuPath = "GameObject/Imitated Physics/Refresh Collider Bindings";

    [MenuItem(MenuPath, true)]
    private static bool CanRefreshSelected() =>
        !EditorApplication.isPlayingOrWillChangePlaymode && Selection.activeGameObject &&
        Selection.activeGameObject.scene.IsValid() && !EditorUtility.IsPersistent(Selection.activeGameObject);

    [MenuItem(MenuPath, false, 49)]
    private static void RefreshSelected()
    {
        var avatar = Selection.activeGameObject.transform;
        if (Refresh(avatar))
            EditorSceneManager.MarkSceneDirty(avatar.gameObject.scene);
    }

    internal static bool Refresh(Transform avatar)
    {
        var sources = new List<ConstraintSource>();
        var seen = new HashSet<Transform>();
        foreach (var collider in avatar.GetComponentsInChildren<ImitatedPhysicsCollider>(true))
        {
            var target = collider.rootTransform;
            if (target && target != collider.transform && target.IsChildOf(avatar) && seen.Add(target))
                sources.Add(new ConstraintSource { sourceTransform = target });
        }

        // Preserve the authored bone references through armature processing using a
        // serialized Unity constraint on an inactive object outside the bone chains.
        var holder = avatar.Find(HolderName);
        var constraint = holder && !holder.gameObject.activeSelf
            ? holder.GetComponent<ParentConstraint>() : null;
        if (holder && (!constraint || constraint.enabled || constraint.constraintActive))
            throw new System.InvalidOperationException($"'{HolderName}' is already used by another object.");
        if (sources.Count == 0 && !constraint)
            return false;

        if (!constraint)
        {
            var bindingObject = new GameObject(HolderName);
            bindingObject.SetActive(false);
            bindingObject.transform.SetParent(avatar, false);
            Undo.RegisterCreatedObjectUndo(bindingObject, Operation);
            constraint = Undo.AddComponent<ParentConstraint>(bindingObject);
            constraint.enabled = false;
        }
        else
        {
            var current = new List<ConstraintSource>();
            constraint.GetSources(current);
            if (current.Select(source => source.sourceTransform).SequenceEqual(sources.Select(source => source.sourceTransform)))
                return false;
        }

        Undo.RecordObject(constraint, Operation);
        constraint.SetSources(sources);
        PrefabUtility.RecordPrefabInstancePropertyModifications(constraint);
        return true;
    }
}
