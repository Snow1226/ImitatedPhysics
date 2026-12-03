using System;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Animations;

[UnityEngine.Scripting.APIUpdating.MovedFrom(true, sourceClassName: "ConvertedVrcConstraint")]
[DefaultExecutionOrder(11000)]
public sealed class ImitatedConstraint : MonoBehaviour, IConstraint
{
    public enum Kind { Parent, Position, Rotation, Scale, Aim, LookAt }

    [Serializable]
    public struct Source
    {
        public Transform transform;
        public float weight;
        public Vector3 positionOffset;
        public Vector3 rotationOffset;
    }

    public Kind kind;
    public Transform target;
    public int executionOrder;
    public bool solveInLocalSpace;
    public bool freezeToWorld;
    public bool rebakeOffsetsWhenUnfrozen;
    [Min(0)] public float smoothingFactor;
    public Axis positionAxes, rotationAxes, scaleAxes;
    public Vector3 positionAtRest, rotationAtRest, scaleAtRest = Vector3.one;
    public Vector3 positionOffset, rotationOffset;
    public Vector3 scaleOffset = Vector3.one;
    [HideInInspector] public bool useUnityScaleOffset;
    public Vector3 aimAxis = Vector3.forward, upAxis = Vector3.up, worldUpVector = Vector3.up;
    public AimConstraint.WorldUpType worldUpType;
    public Transform worldUpObject;
    public bool useUpObject;
    public float roll;
    public List<Source> sources = new List<Source>();

    [SerializeField] private bool active = true;
    [SerializeField] private bool lockSettings = true;
    [SerializeField] private float globalWeight = 1f;
    public bool constraintActive { get => active; set => active = value; }
    public bool locked { get => lockSettings; set => lockSettings = value; }
    public float weight { get => globalWeight; set => globalWeight = value; }
    public int sourceCount => sources.Count;

    private static readonly List<ImitatedConstraint> Active = new List<ImitatedConstraint>();
    private int updatedFrame = -1;
    private bool frozen;
    private Vector3 frozenPosition, frozenScale;
    private Quaternion frozenRotation;
    private Vector3 bakedPosition, bakedScale;
    private Quaternion bakedRotation = Quaternion.identity;
    private Transform Target => target ? target : transform;
    private Transform hiddenBone;
    private readonly List<HiddenMesh> hiddenMeshes = new List<HiddenMesh>();
    private static readonly Dictionary<SkinnedMeshRenderer, HiddenMesh> HiddenMeshes = new Dictionary<SkinnedMeshRenderer, HiddenMesh>();

    private void OnEnable() => Active.Add(this);

    private void OnDisable()
    {
        Active.Remove(this);
        RestoreHiddenMesh();
        updatedFrame = -1;
        frozen = false;
    }

    private void LateUpdate()
    {
        if (!active)
            RestoreHiddenMesh();
        else
            EvaluateInOrder(false);
    }

    internal static void EvaluateBeforePhysics(Transform root)
    {
        foreach (var constraint in Active)
            if (constraint && root.IsChildOf(constraint.Target))
                constraint.EvaluateInOrder(true);
    }

    private bool HasPhysicsInput()
    {
        if (worldUpObject && ImitatedPhysics.CanDrive(worldUpObject))
            return true;
        foreach (var source in sources)
            if (source.transform && ImitatedPhysics.CanDrive(source.transform))
                return true;
        return false;
    }

    private void EvaluateInOrder(bool beforePhysics)
    {
        if (updatedFrame == Time.frameCount || !active || (beforePhysics && HasPhysicsInput()))
            return;
        updatedFrame = Time.frameCount;
        var driven = Target;
        foreach (var other in Active)
        {
            if (other == this)
                continue;
            var upstream = other.Target;
            if (upstream == driven)
            {
                if (other.executionOrder < executionOrder)
                    other.EvaluateInOrder(beforePhysics);
                continue;
            }
            if (driven.IsChildOf(upstream) || DependsOn(upstream))
                other.EvaluateInOrder(beforePhysics);
        }
        Evaluate(driven);
    }

    private bool DependsOn(Transform upstream)
    {
        if (worldUpObject && worldUpObject.IsChildOf(upstream))
            return true;
        foreach (var source in sources)
            if (source.transform && source.transform.IsChildOf(upstream))
                return true;
        return false;
    }

    private void HideMeshPrimitives(Transform bone)
    {
        if (hiddenBone == bone)
            return;

        RestoreHiddenMesh();
        hiddenBone = bone;
        foreach (var renderer in bone.root.GetComponentsInChildren<SkinnedMeshRenderer>(true))
        {
            if (!renderer.sharedMesh || !renderer.sharedMesh.isReadable ||
                Array.IndexOf(renderer.bones, bone) < 0)
                continue;

            if (!HiddenMeshes.TryGetValue(renderer, out var mesh))
            {
                mesh = new HiddenMesh(renderer);
                HiddenMeshes.Add(renderer, mesh);
            }
            mesh.Add(bone);
            hiddenMeshes.Add(mesh);
        }
    }

    private void RestoreHiddenMesh()
    {
        foreach (var mesh in hiddenMeshes)
            mesh.Remove(hiddenBone);
        hiddenMeshes.Clear();
        hiddenBone = null;
    }

    private sealed class HiddenMesh
    {
        private readonly SkinnedMeshRenderer renderer;
        private readonly Mesh original;
        private readonly Mesh instance;
        private readonly Dictionary<Transform, int> hiddenBones = new Dictionary<Transform, int>();

        public HiddenMesh(SkinnedMeshRenderer renderer)
        {
            this.renderer = renderer;
            original = renderer.sharedMesh;
            instance = Instantiate(original);
            renderer.sharedMesh = instance;
        }

        public void Add(Transform bone)
        {
            hiddenBones.TryGetValue(bone, out int count);
            hiddenBones[bone] = count + 1;
            if (count == 0)
                RefreshTriangles();
        }

        public void Remove(Transform bone)
        {
            int count = hiddenBones[bone];
            if (count > 1)
            {
                hiddenBones[bone] = count - 1;
                return;
            }

            hiddenBones.Remove(bone);
            if (hiddenBones.Count != 0)
            {
                RefreshTriangles();
                return;
            }

            HiddenMeshes.Remove(renderer);
            if (renderer && renderer.sharedMesh == instance)
                renderer.sharedMesh = original;
            Destroy(instance);
        }

        private void RefreshTriangles()
        {
            if (!renderer || renderer.sharedMesh != instance || !original)
                return;

            var bones = renderer.bones;
            var hideBone = new bool[bones.Length];
            for (int i = 0; i < bones.Length; i++)
                hideBone[i] = bones[i] && hiddenBones.ContainsKey(bones[i]);

            var hideVertex = new bool[original.vertexCount];
            var counts = original.GetBonesPerVertex();
            var weights = original.GetAllBoneWeights();
            int influence = 0;
            for (int vertex = 0; vertex < counts.Length; vertex++)
            {
                for (int i = 0; i < counts[vertex]; i++)
                {
                    var entry = weights[influence++];
                    if (entry.weight > 0f && (uint)entry.boneIndex < (uint)hideBone.Length && hideBone[entry.boneIndex])
                        hideVertex[vertex] = true;
                }
            }

            var indices = new List<int>();
            for (int subMesh = 0; subMesh < original.subMeshCount; subMesh++)
            {
                if (original.GetTopology(subMesh) != MeshTopology.Triangles)
                    continue;
                var triangles = original.GetTriangles(subMesh);
                indices.Clear();
                for (int i = 0; i < triangles.Length; i += 3)
                {
                    if (hideVertex[triangles[i]] || hideVertex[triangles[i + 1]] || hideVertex[triangles[i + 2]])
                        continue;
                    indices.Add(triangles[i]);
                    indices.Add(triangles[i + 1]);
                    indices.Add(triangles[i + 2]);
                }
                instance.SetTriangles(indices, subMesh, false);
            }
        }
    }

    private void Evaluate(Transform driven)
    {
        if (kind == Kind.Scale && float.IsNaN(weight))
        {
            // Modular Avatar uses NaN weight to cull primitives skinned to this bone.
            // Unity Transform setters require finite values.
            HideMeshPrimitives(driven);
            return;
        }
        RestoreHiddenMesh();
        if (float.IsNaN(weight) || float.IsInfinity(weight))
            return;

        var parent = driven.parent;
        Vector3 position;
        Quaternion rotation;
        Vector3 scale;
        if (freezeToWorld)
        {
            if (!frozen)
            {
                frozen = true;
                frozenPosition = driven.position;
                frozenRotation = driven.rotation;
                frozenScale = driven.lossyScale;
            }
            position = parent ? parent.InverseTransformPoint(frozenPosition) : frozenPosition;
            rotation = parent ? Quaternion.Inverse(parent.rotation) * frozenRotation : frozenRotation;
            scale = parent ? Divide(frozenScale, parent.lossyScale) : frozenScale;
        }
        else
        {
            Solve(driven, out position, out rotation, out scale);
            if (frozen && rebakeOffsetsWhenUnfrozen)
            {
                bakedPosition = driven.localPosition - position;
                bakedRotation = Quaternion.Inverse(rotation) * driven.localRotation;
                bakedScale = driven.localScale - scale;
            }
            frozen = false;
            position += bakedPosition;
            rotation *= bakedRotation;
            scale += bakedScale;
            position = Vector3.LerpUnclamped(positionAtRest, position, weight);
            rotation = Quaternion.SlerpUnclamped(Quaternion.Euler(rotationAtRest), rotation, weight);
            scale = Vector3.LerpUnclamped(scaleAtRest, scale, weight);
        }

        float step = !freezeToWorld && smoothingFactor > 0f
            ? 1f - Mathf.Exp(-Time.deltaTime / smoothingFactor) : 1f;
        if (positionAxes != Axis.None)
            driven.localPosition = Mask(driven.localPosition, Vector3.LerpUnclamped(driven.localPosition, position, step), positionAxes);
        if (rotationAxes != Axis.None)
        {
            var next = Quaternion.SlerpUnclamped(driven.localRotation, rotation, step);
            driven.localRotation = rotationAxes == (Axis.X | Axis.Y | Axis.Z)
                ? next : Quaternion.Euler(Mask(driven.localEulerAngles, next.eulerAngles, rotationAxes));
        }
        if (scaleAxes != Axis.None)
            driven.localScale = Mask(driven.localScale, Vector3.LerpUnclamped(driven.localScale, scale, step), scaleAxes);
    }

    private void Solve(Transform driven, out Vector3 position, out Quaternion rotation, out Vector3 scale)
    {
        position = Vector3.zero;
        rotation = Quaternion.identity;
        scale = Vector3.zero;
        float total = 0f;
        var parent = driven.parent;
        foreach (var entry in sources)
        {
            var source = entry.transform;
            if (!source || float.IsNaN(entry.weight) || float.IsInfinity(entry.weight) || Mathf.Approximately(entry.weight, 0f))
                continue;
            var rotationSample = solveInLocalSpace ? source.localRotation : source.rotation;
            var positionSample = solveInLocalSpace ? source.localPosition : source.position;
            var scaleSample = solveInLocalSpace ? source.localScale : source.lossyScale;
            if (kind == Kind.Parent)
            {
                positionSample += rotationSample * Vector3.Scale(scaleSample, entry.positionOffset);
                rotationSample *= Quaternion.Euler(entry.rotationOffset);
            }

            position += positionSample * entry.weight;
            scale += scaleSample * entry.weight;
            float next = total + entry.weight;
            if (!Mathf.Approximately(next, 0f))
                rotation = total == 0f ? rotationSample : Quaternion.SlerpUnclamped(rotation, rotationSample, entry.weight / next);
            total = next;
        }

        if (Mathf.Approximately(total, 0f))
        {
            position = positionAtRest;
            rotation = Quaternion.Euler(rotationAtRest);
            scale = scaleAtRest;
            return;
        }

        position /= total;
        scale /= total;
        if (kind == Kind.Aim || kind == Kind.LookAt)
            rotation = Aim(driven, position);
        if (!solveInLocalSpace && parent)
        {
            position = parent.InverseTransformPoint(position);
            rotation = Quaternion.Inverse(parent.rotation) * rotation;
            scale = Divide(scale, parent.lossyScale);
        }
        position += positionOffset;
        rotation *= Quaternion.Euler(rotationOffset);
        if (kind == Kind.Scale)
        {
            // VRC ScaleConstraint applies the offset factor twice. Unity applies it once.
            var factor = useUnityScaleOffset ? scaleOffset : Vector3.Scale(scaleOffset, scaleOffset);
            scale = Vector3.Scale(scale, factor);
        }
    }

    private Quaternion Aim(Transform driven, Vector3 point)
    {
        var origin = solveInLocalSpace ? driven.localPosition : driven.position;
        var forward = point - origin;
        if (forward.sqrMagnitude < 1e-10f)
            return solveInLocalSpace ? driven.localRotation : driven.rotation;

        Vector3 up = Vector3.up;
        var upPosition = worldUpObject
            ? (solveInLocalSpace ? worldUpObject.localPosition : worldUpObject.position) : origin;
        if (kind == Kind.LookAt)
        {
            if (useUpObject && worldUpObject)
                up = upPosition - origin;
            return Quaternion.LookRotation(forward, up) * Quaternion.AngleAxis(useUpObject ? 0f : roll, Vector3.forward);
        }

        switch (worldUpType)
        {
            case AimConstraint.WorldUpType.ObjectUp: up = upPosition - origin; break;
            case AimConstraint.WorldUpType.ObjectRotationUp:
                up = worldUpObject ? (solveInLocalSpace ? worldUpObject.localRotation : worldUpObject.rotation) * worldUpVector : worldUpVector;
                break;
            case AimConstraint.WorldUpType.Vector: up = worldUpVector; break;
            case AimConstraint.WorldUpType.None:
                var current = solveInLocalSpace ? driven.localRotation : driven.rotation;
                return Quaternion.FromToRotation(current * aimAxis, forward) * current;
        }
        return Quaternion.LookRotation(forward, up) * Quaternion.Inverse(Quaternion.LookRotation(aimAxis, upAxis));
    }

    private static Vector3 Mask(Vector3 oldValue, Vector3 newValue, Axis axes) => new Vector3(
        (axes & Axis.X) != 0 ? newValue.x : oldValue.x,
        (axes & Axis.Y) != 0 ? newValue.y : oldValue.y,
        (axes & Axis.Z) != 0 ? newValue.z : oldValue.z);

    private static Vector3 Divide(Vector3 value, Vector3 scale) => new Vector3(
        scale.x == 0 ? 0 : value.x / scale.x,
        scale.y == 0 ? 0 : value.y / scale.y,
        scale.z == 0 ? 0 : value.z / scale.z);

    public int AddSource(ConstraintSource source)
    {
        sources.Add(new Source { transform = source.sourceTransform, weight = source.weight });
        return sources.Count - 1;
    }
    public void RemoveSource(int index) => sources.RemoveAt(index);
    public ConstraintSource GetSource(int index) => new ConstraintSource
    {
        sourceTransform = sources[index].transform, weight = sources[index].weight
    };

    public void SetSource(int index, ConstraintSource source)
    {
        var entry = sources[index];
        entry.transform = source.sourceTransform;
        entry.weight = source.weight;
        sources[index] = entry;
    }

    public void GetSources(List<ConstraintSource> destination)
    {
        destination.Clear();
        for (int i = 0; i < sourceCount; i++)
            destination.Add(GetSource(i));
    }

    public void SetSources(List<ConstraintSource> sourceList)
    {
        sources.Clear();
        foreach (var source in sourceList)
            AddSource(source);
    }
}
