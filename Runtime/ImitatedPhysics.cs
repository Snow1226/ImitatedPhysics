using System;
using System.Collections.Generic;
using Unity.Burst;
using Unity.Collections;
using Unity.Jobs;
using Unity.Mathematics;
using UnityEngine;

[DefaultExecutionOrder(10000)]
[AddComponentMenu("Physics/Imitated Physics")]
public sealed class ImitatedPhysics : MonoBehaviour
{
    public enum PhysBoneVersion { Version1_0, Version1_1 }
    public enum MultiChildType { Ignore, First, Average }
    public enum IntegrationType { Simplified, Advanced }
    public enum ImmobileType { AllMotion, World }
    public enum LimitType { None, Angle, Hinge, Polar }
    public enum Permission { False, True, Other }
    [Flags] public enum Sources { None = 0, World = 1, Avatar = 2, Item = 4, All = 7 }
    [Flags] public enum Players { None = 0, Self = 1, Others = 2, All = 3 }

    public PhysBoneVersion version = PhysBoneVersion.Version1_1;

    [Header("Transforms")]
    public Transform rootTransform;
    public List<Transform> ignoreTransforms = new List<Transform>();
    public bool ignoreOtherPhysBones = true;
    public Vector3 endpointPosition;
    public MultiChildType multiChildType;

    [Header("Forces")]
    public IntegrationType integrationType;
    [Range(0, 1)] public float pull = 0.2f;
    public AnimationCurve pullCurve;
    [Range(0, 1)] public float spring = 0.2f;
    public AnimationCurve springCurve;
    [Range(0, 1)] public float momentum = 0.2f;
    public AnimationCurve momentumCurve;
    [Range(0, 1)] public float stiffness = 0.2f;
    public AnimationCurve stiffnessCurve;
    [Range(-1, 1)] public float gravity;
    public AnimationCurve gravityCurve;
    [Range(0, 1)] public float gravityFalloff;
    public AnimationCurve gravityFalloffCurve;
    public ImmobileType immobileType;
    [Range(0, 1)] public float immobile;
    public AnimationCurve immobileCurve;

    [Header("Limits")]
    public LimitType limitType;
    [Range(0, 180)] public float maxAngle = 45f;
    public AnimationCurve maxAngleCurve;
    [Range(0, 180)] public float maxPitch = 45f;
    public AnimationCurve maxPitchCurve;
    [Range(0, 180)] public float maxYaw = 45f;
    public AnimationCurve maxYawCurve;
    public Vector3 limitRotation;
    public AnimationCurve limitRotationXCurve;
    public AnimationCurve limitRotationYCurve;
    public AnimationCurve limitRotationZCurve;

    [Header("Collision")]
    [Min(0)] public float radius;
    public AnimationCurve radiusCurve;
    public Permission allowCollision = Permission.True;
    public Sources collisionFilter = Sources.All;
    public Players avatarCollisionFilter = Players.All;
    public List<ImitatedPhysicsCollider> colliders = new List<ImitatedPhysicsCollider>();

    [Header("Stretch & Squish")]
    [Range(0, 1)] public float stretchMotion;
    public AnimationCurve stretchMotionCurve;
    [Min(0)] public float maxStretch;
    public AnimationCurve maxStretchCurve;
    [Range(0, 1)] public float maxSquish;
    public AnimationCurve maxSquishCurve;

    [Header("Grab & Pose")]
    public Permission allowGrabbing = Permission.True;
    public Permission allowPosing = Permission.True;
    [Range(0, 1)] public float grabMovement = 0.5f;
    public bool snapToHand;

    [Header("Gizmos")]
    public bool showGizmos = true;
    [Range(0, 1)] public float boneOpacity = 0.5f;
    [Range(0, 1)] public float limitOpacity = 0.5f;

    private const float ReferenceRate = 60f;
    private const float MaximumStep = 1f / 30f;
    private const int MaxSteps = 12;
    private const float AttachmentFollow = 0.02f;
    private const float RecoveryScale = 0.83f;
    private static readonly List<ImitatedPhysics> Active = new List<ImitatedPhysics>();
    private static readonly Dictionary<Transform, ImitatedPhysics> RootOwners =
        new Dictionary<Transform, ImitatedPhysics>();
    private static bool rootOwnersDirty = true;
    private readonly List<ImitatedPhysics> dependencies = new List<ImitatedPhysics>();
    private int simulatedFrame = -1;
    private readonly List<Node> nodes = new List<Node>();
    private readonly HashSet<ImitatedPhysicsCollider> uniqueColliders = new HashSet<ImitatedPhysicsCollider>();
    private readonly List<ImitatedPhysicsCollider.Geometry> geometry = new List<ImitatedPhysicsCollider.Geometry>();
    private NativeArray<Particle> particles;
    private NativeArray<ImitatedPhysicsCollider.Geometry> colliderData;
    private bool dirty;
    private bool retainedSkinningLeaf;
    private bool singleChain;
    private bool accumulateChainRotation;
    private Vector3 previousAnchor;
    private Vector3 previousWorldPosition;
    private Matrix4x4 previousParentInverse;
    private Quaternion previousRootRotation;
    private struct Grip
    {
        public Transform hand;
        public int segment;
        public Vector3 offset;
        public float3 Target => hand ? (float3)hand.TransformPoint(offset) : float3.zero;
    }

    private Grip firstGrip, secondGrip;
    private int posed = -1;
    private Vector3 posePosition;

    private Transform Root => rootTransform ? rootTransform : transform;
    private float RadiusScale
    {
        get
        {
            var root = Root;
            // Match the world-space radius convention used for sphere colliders.
            return Mathf.Max(root.TransformVector(Vector3.right).magnitude,
                Mathf.Max(root.TransformVector(Vector3.up).magnitude, root.TransformVector(Vector3.forward).magnitude));
        }
    }
    private Transform WorldReference => Root.root;
    private bool NeedsRebuild => dirty || (!retainedSkinningLeaf && !particles.IsCreated);
    public bool IsGrabbed => firstGrip.hand || secondGrip.hand;
    public bool IsPosed => posed >= 0;

    private sealed class Node
    {
        public Transform bone;
        public int parent, depth, firstChild, childCount, subtreeEnd;
        public bool pinned;
        public Vector3 localPosition, outputPosition;
        public Quaternion localRotation, outputRotation;
        public bool written;
    }

    private struct Particle
    {
        public int parent;
        public bool pinned, restingContact;
        public float3 position, velocity, rest, direction, pivotDirection, previousOffset;
        public quaternion limitOffset, limitFrame;
        public quaternion chainRotation;
        public float3 restGravityLocal, restGravityWorld;
        public float pull, spring, momentum, stiffness, gravity, falloff, immobile, radius, segmentRadius;
        public float attachmentGravityFalloff;
        public float pitch, yaw, stretchMotion, stretch, squish, grab;
        public float3 positionBeforeGrabSolve;
        public bool onGrabPath;
    }

    private void OnEnable()
    {
        Active.Add(this);
        MarkChainsDirty();
    }

    private void OnDisable()
    {
        Active.Remove(this);
        MarkChainsDirty();
        ClearSimulation();
    }

    private void ClearSimulation()
    {
        dependencies.Clear();
        simulatedFrame = -1;
        RestoreWrittenPose();
        DisposeBuffers();
        nodes.Clear();
        ReleaseGrabs();
        ReleasePoses();
    }

    private static void MarkChainsDirty()
    {
        rootOwnersDirty = true;
        foreach (var component in Active)
            component.dirty = true;
    }

    private void OnValidate()
    {
        dirty = true;
        rootOwnersDirty = true;
    }
    private void OnTransformChildrenChanged() => MarkChainsDirty();
    private void OnTransformParentChanged() => MarkChainsDirty();
    public void ApplyConfigurationChanges() => MarkChainsDirty();

    private static void RefreshRootOwners()
    {
        if (!rootOwnersDirty)
            return;

        rootOwnersDirty = false;
        RootOwners.Clear();
        foreach (var chain in Active)
            RootOwners.TryAdd(chain.Root, chain);

        foreach (var chain in Active)
        {
            if (RootOwners[chain.Root] == chain || chain.nodes.Count == 0)
                continue;
            chain.ClearSimulation();
            chain.dirty = true;
        }
    }

    private bool OwnsRoot() => RootOwners.TryGetValue(Root, out var chain) && chain == this;

    private void DisposeBuffers()
    {
        if (particles.IsCreated) particles.Dispose();
        if (colliderData.IsCreated) colliderData.Dispose();
    }

    private void AddNode(Transform bone, int parent, int depth, bool pinned,
        bool onSecondaryBranch = false, bool addLeafEndpoint = true)
    {
        var node = new Node
        {
            bone = bone, parent = parent, depth = depth, pinned = pinned,
            localPosition = bone ? bone.localPosition : endpointPosition,
            localRotation = bone ? bone.localRotation : Quaternion.identity,
            firstChild = -1
        };
        int index = nodes.Count;
        nodes.Add(node);
        if (parent >= 0)
        {
            var parentNode = nodes[parent];
            if (parentNode.childCount++ == 0)
                parentNode.firstChild = index;
        }

        if (!bone)
        {
            node.subtreeEnd = nodes.Count;
            return;
        }

        foreach (Transform child in bone)
        {
            bool secondaryBranch = multiChildType == MultiChildType.First && node.childCount > 0;
            if (IgnoreChild(child) || ShouldSkipChildChain(child, onSecondaryBranch || secondaryBranch) ||
                IsIndependentIgnoreBranch(child, node.childCount))
                continue;
            AddNode(child, index, depth + 1, false, onSecondaryBranch || secondaryBranch, !secondaryBranch);
        }
        if (addLeafEndpoint && node.childCount == 0 && endpointPosition.sqrMagnitude > 1e-12f)
            AddNode(null, index, depth + 1, false);
        node.subtreeEnd = nodes.Count;
    }

    private bool ShouldSkipChildChain(Transform child, bool secondaryBranch)
    {
        if (secondaryBranch && child.childCount == 0 && child.TryGetComponent<ImitatedPhysicsCollider>(out _))
            return true;

        if (!ignoreOtherPhysBones && !secondaryBranch)
            return false;

        return HasOtherChainRoot(child);
    }

    private bool IsIndependentIgnoreBranch(Transform child, int acceptedChildren)
    {
        if (multiChildType != MultiChildType.Ignore || acceptedChildren == 0)
            return false;

        if (HasOtherChainRoot(child))
            return true;

        // An outfit attachment can group its own chains with collider-only leaves.
        bool hasIndependentChain = false;
        foreach (Transform attachment in child)
        {
            if (HasOtherChainRoot(attachment))
                hasIndependentChain = true;
            else if (attachment.childCount != 0 || !attachment.TryGetComponent<ImitatedPhysicsCollider>(out _))
                return false;
        }
        return hasIndependentChain;
    }

    private bool HasOtherChainRoot(Transform child)
    {
        // In First mode a secondary branch with its own solver starts there.
        foreach (var other in Active)
        {
            if (other != this && other.Root == child)
                return true;
        }
        return !Application.isPlaying && child.TryGetComponent<ImitatedPhysics>(out var component) &&
            component != this && component.isActiveAndEnabled && component.Root == child;
    }

    private bool IgnoreChild(Transform child)
    {
        if (ignoreTransforms != null && ignoreTransforms.Contains(child))
            return true;

        if (child.childCount != 0 || child.localPosition.sqrMagnitude > 1e-10f)
            return false;

        // A coincident leaf with no endpoint has no segment and cannot count as a branch.
        if (endpointPosition.sqrMagnitude <= 1e-12f)
            return true;

        // A merged outfit can leave a skinning transform at the same pivot as its parent.
        // Let it inherit the parent's pose without giving it an artificial segment.
        string parentName = child.parent.name;
        string childName = child.name;
        return childName.Length > parentName.Length && childName[parentName.Length] == '$' &&
            childName.StartsWith(parentName, StringComparison.Ordinal) &&
            Guid.TryParse(childName.Substring(parentName.Length + 1), out _) &&
            child.GetComponents<Component>().Length == 1 && !HasOtherChainRoot(child);
    }

    private void Rebuild()
    {
        RestoreWrittenPose();
        DisposeBuffers();
        nodes.Clear();
        ReleaseGrabs();
        ReleasePoses();
        retainedSkinningLeaf = IsRetainedSkinningLeaf(Root);
        if (retainedSkinningLeaf)
        {
            dirty = false;
            return;
        }

        AddNode(Root, -1, 0, true);
        particles = new NativeArray<Particle>(nodes.Count, Allocator.Persistent);
        bool unbranchedBelowRoot = true;
        int maxDepth = 1;
        foreach (var node in nodes)
        {
            maxDepth = Mathf.Max(maxDepth, node.depth);
            if (node.parent >= 0 && node.childCount > 1)
                unbranchedBelowRoot = false;
        }
        singleChain = unbranchedBelowRoot && nodes[0].childCount <= 1;
        // Ignore pins each branch start when only the root splits, so the
        // remaining bones in each branch can carry their own accumulated bend.
        accumulateChainRotation = singleChain || (unbranchedBelowRoot && multiChildType == MultiChildType.Ignore);

        for (int i = 0; i < nodes.Count; i++)
        {
            var node = nodes[i];
            var parent = node.parent >= 0 ? nodes[node.parent] : null;
            if (parent != null && parent.childCount > 1 &&
                (multiChildType == MultiChildType.Ignore ||
                 multiChildType == MultiChildType.First && parent.firstChild != i))
                node.pinned = true;
            float t = (float)node.depth / maxDepth;
            float pivotT = parent != null ? (float)parent.depth / maxDepth : t;
            var rest = node.bone ? node.bone.position : parent.bone.TransformPoint(node.localPosition);
            var angle = LimitRotation(t);
            particles[i] = new Particle
            {
                parent = node.parent, pinned = node.pinned, position = (float3)rest,
                limitOffset = LimitOffset(angle),
                restGravityLocal = parent != null
                    ? (float3)(Quaternion.Inverse(parent.bone.rotation) * Vector3.down)
                    : new float3(0f, -1f, 0f),
                pull = Mathf.Clamp01(Value(pull, pullCurve, t)),
                spring = integrationType == IntegrationType.Simplified
                    ? Mathf.Clamp01(Value(spring, springCurve, t)) : 0f,
                momentum = integrationType == IntegrationType.Advanced
                    ? Mathf.Clamp01(Value(momentum, momentumCurve, t)) : 0f,
                stiffness = Mathf.Clamp01(Value(stiffness, stiffnessCurve, t)),
                gravity = Mathf.Clamp(Value(gravity, gravityCurve, t), -1f, 1f),
                falloff = Mathf.Clamp01(Value(gravityFalloff, gravityFalloffCurve, t)),
                immobile = Mathf.Clamp01(Value(immobile, immobileCurve, pivotT)),
                pitch = math.radians(Mathf.Clamp(limitType == LimitType.Polar
                    ? Value(maxPitch, maxPitchCurve, t) : Value(maxAngle, maxAngleCurve, t), 0f, 180f)),
                yaw = math.radians(Mathf.Clamp(Value(maxYaw, maxYawCurve, t), 0f, 180f)),
                radius = Mathf.Max(0f, Value(radius, radiusCurve, t)),
                // Interpolate the radius along the capsule between the two bones.
                segmentRadius = Mathf.Max(0f, Value(radius, radiusCurve, pivotT)),
                stretchMotion = Mathf.Clamp01(Value(stretchMotion, stretchMotionCurve, t)),
                stretch = Mathf.Max(0f, Value(maxStretch, maxStretchCurve, t)),
                squish = Mathf.Clamp01(Value(maxSquish, maxSquishCurve, t)),
                grab = Mathf.Clamp01(grabMovement)
            };
        }
        previousAnchor = Root.position;
        previousWorldPosition = WorldReference.position;
        previousParentInverse = Root.parent ? Root.parent.worldToLocalMatrix : Matrix4x4.identity;
        previousRootRotation = Root.rotation;
        dirty = false;
    }

    private bool IsRetainedSkinningLeaf(Transform root)
    {
        var parent = root.parent;
        // A hierarchy rewrite can leave an old skinning bone as a leaf below
        // its same-named replacement, while the physics host stays at the joint.
        return rootTransform && parent && parent.parent && transform.parent == parent.parent &&
            root.childCount == 0 && parent.childCount > 1 && root.name == parent.name &&
            root.GetComponents<Component>().Length == 1;
    }

    private static float Value(float value, AnimationCurve curve, float t)
        => curve == null || curve.length == 0 ? value : value * curve.Evaluate(t);

    // PhysBone applies X, Y, Z in order in the segment's local frame.
    private static quaternion LimitOffset(Vector3 degrees) =>
        quaternion.EulerXYZ(math.radians((float3)degrees));

    private static quaternion WorldLimitFrame(Transform joint, Vector3 delta, quaternion offset)
    {
        var localAxis = joint.InverseTransformDirection(delta).normalized;
        var basis = joint.rotation * Quaternion.FromToRotation(Vector3.up, localAxis);
        return math.mul(ToMath(basis), offset);
    }

    private Vector3 LimitRotation(float t) => new Vector3(
        Value(limitRotation.x, limitRotationXCurve, t),
        Value(limitRotation.y, limitRotationYCurve, t),
        Value(limitRotation.z, limitRotationZCurve, t));

    private static quaternion ToMath(Quaternion q) => new quaternion(q.x, q.y, q.z, q.w);

    private void RestoreWrittenPose()
    {
        foreach (var node in nodes)
        {
            if (!node.written || !node.bone)
                continue;
            if (!node.outputPosition.Equals(node.localPosition) &&
                (node.bone.localPosition - node.outputPosition).sqrMagnitude < 1e-12f)
                node.bone.localPosition = node.localPosition;
            if (!node.outputRotation.Equals(node.localRotation) && node.bone.localRotation == node.outputRotation)
                node.bone.localRotation = node.localRotation;
            node.written = false;
        }
    }

    private void SampleRestPose()
    {
        RestoreWrittenPose();
        for (int i = 0; i < nodes.Count; i++)
        {
            var node = nodes[i];
            var particle = particles[i];
            if (node.bone)
            {
                node.localPosition = node.bone.localPosition;
                node.localRotation = node.bone.localRotation;
            }
            particle.rest = (float3)(node.bone ? node.bone.position
                : nodes[node.parent].bone.TransformPoint(node.localPosition));
            if (node.parent >= 0)
            {
                var parent = nodes[node.parent].bone;
                particle.restGravityWorld = (float3)(parent.rotation * (Vector3)particle.restGravityLocal);
                particle.direction = particle.rest - particles[node.parent].rest;
                var axis = math.normalizesafe(particle.direction, (float3)parent.up);
                var right = math.cross(axis, (float3)parent.forward);
                if (math.lengthsq(right) < 1e-8f)
                    right = math.cross(axis, (float3)parent.right);
                var forward = math.normalize(math.cross(math.normalize(right), axis));

                // The local Y axis follows the original segment.
                particle.pivotDirection = forward;
                if (limitType != LimitType.None)
                    particle.limitFrame = WorldLimitFrame(parent, (Vector3)particle.direction, particle.limitOffset);
            }
            particles[i] = particle;
        }
    }

    private void SimulatePlaneColliderOwners()
    {
        if (colliders == null || colliders.Count == 0)
            return;

        var root = Root;
        foreach (var collider in colliders)
        {
            if (!collider || !collider.isActiveAndEnabled || collider.shapeType != ImitatedPhysicsCollider.Shape.Plane)
                continue;

            var colliderRoot = collider.Root;
            foreach (var chain in Active)
            {
                if (!chain || chain == this)
                    continue;

                var otherRoot = chain.Root;
                if (colliderRoot.IsChildOf(otherRoot) && !root.IsChildOf(otherRoot) && !otherRoot.IsChildOf(root))
                    chain.SimulateInOrder();
            }
        }
    }

    private void SampleColliders()
    {
        geometry.Clear();
        uniqueColliders.Clear();
        if (colliders != null)
        {
            foreach (var collider in colliders)
            {
                if (collider && collider.isActiveAndEnabled && uniqueColliders.Add(collider))
                    geometry.Add(collider.Sample());
            }
        }

        if (allowCollision != Permission.False)
        {
            var avatarAnimator = allowCollision == Permission.Other ? Root.GetComponentInParent<Animator>(true) : null;
            foreach (var collider in ImitatedPhysicsCollider.Active)
            {
                if (collider && collider.isAvatar && AcceptsAvatarCollider(collider, avatarAnimator) && uniqueColliders.Add(collider))
                    geometry.Add(collider.Sample());
            }
        }

        if (!colliderData.IsCreated || colliderData.Length < geometry.Count)
        {
            if (colliderData.IsCreated) colliderData.Dispose();
            colliderData = new NativeArray<ImitatedPhysicsCollider.Geometry>(
                Mathf.NextPowerOfTwo(Mathf.Max(1, geometry.Count)), Allocator.Persistent);
        }
        for (int i = 0; i < geometry.Count; i++)
            colliderData[i] = geometry[i];
    }

    private bool AcceptsAvatarCollider(ImitatedPhysicsCollider collider, Animator avatarAnimator)
    {
        if (allowCollision == Permission.True)
            return true;
        if (!avatarAnimator)
            return (collisionFilter & Sources.Avatar) != 0;

        var player = collider.Root.IsChildOf(avatarAnimator.transform) ? Players.Self : Players.Others;
        return (avatarCollisionFilter & player) != 0;
    }

    public bool TryGrab(Transform bone, Transform handTransform, Transform actorOwner = null)
        => handTransform && TryGrab(bone, handTransform, handTransform.position, actorOwner);

    public bool TryGrab(Transform bone, Transform handTransform, Vector3 contact, Transform actorOwner = null)
    {
        if (!isActiveAndEnabled || !bone || !handTransform || !CanGrab(handTransform) ||
            allowGrabbing == Permission.False)
            return false;

        RefreshRootOwners();
        if (!OwnsRoot())
            return false;

        float distance = float.PositiveInfinity;
        int segment = FindGrabSegment(bone, contact, 0f, ref distance);
        if (segment < 0)
            return false;

        GrabSegment(segment, handTransform);
        return true;
    }

    internal static ImitatedPhysics GrabClosest(Transform handTransform, float reach)
    {
        RefreshRootOwners();
        ImitatedPhysics target = null;
        int closestSegment = -1;
        float distance = float.PositiveInfinity;
        foreach (var chain in Active)
        {
            if (!chain.isActiveAndEnabled || !chain.OwnsRoot() || !chain.CanGrab(handTransform) ||
                chain.allowGrabbing != Permission.True)
                continue;

            int segment = chain.FindGrabSegment(null, handTransform.position, reach, ref distance);
            if (segment < 0)
                continue;

            target = chain;
            closestSegment = segment;
        }

        if (target)
            target.GrabSegment(closestSegment, handTransform);
        return target;
    }

    internal bool IsGrabbedBy(Transform source) =>
        source && (firstGrip.hand == source || secondGrip.hand == source);

    private bool CanGrab(Transform source) =>
        (!firstGrip.hand || !secondGrip.hand) && !IsGrabbedBy(source);

    private void CompactGrips()
    {
        if (!secondGrip.hand) secondGrip = default;
        if (!firstGrip.hand)
        {
            firstGrip = secondGrip;
            secondGrip = default;
        }
    }

    private int FindGrabSegment(Transform bone, Vector3 contact, float reach, ref float distance)
    {
        if (NeedsRebuild)
        {
            RefreshDependencies();
            Rebuild();
        }

        int best = -1;
        float radiusScale = RadiusScale;
        for (int i = 1; i < nodes.Count; i++)
        {
            if (nodes[i].pinned || (bone && nodes[i].bone != bone && nodes[nodes[i].parent].bone != bone))
                continue;
            var particle = particles[i];
            float worldRadius = particle.radius * radiusScale;
            if (worldRadius <= 0f)
                continue;
            var pivot = (Vector3)particles[nodes[i].parent].position;
            var tip = (Vector3)particle.position;
            var segment = tip - pivot;
            float fraction = Mathf.Clamp01(Vector3.Dot(contact - pivot, segment) / Mathf.Max(segment.sqrMagnitude, 1e-12f));
            float d = (pivot + fraction * segment - contact).sqrMagnitude;
            float combinedRadius = worldRadius + reach;
            if (d > combinedRadius * combinedRadius)
                continue;
            if (d < distance)
            {
                best = i;
                distance = d;
            }
        }
        return best;
    }

    private void GrabSegment(int segment, Transform handTransform)
    {
        if (posed == segment) ReleasePoses();
        CompactGrips();
        var grip = new Grip
        {
            hand = handTransform, segment = segment,
            offset = snapToHand ? Vector3.zero : handTransform.InverseTransformPoint((Vector3)particles[segment].position)
        };
        if (firstGrip.hand) secondGrip = grip;
        else firstGrip = grip;
    }

    public bool TryPose()
    {
        if (!IsGrabbed || allowPosing == Permission.False)
            return false;
        CompactGrips();
        posed = firstGrip.segment;
        posePosition = Root.InverseTransformPoint((Vector3)particles[posed].position);
        if (secondGrip.segment == posed) secondGrip = default;
        ReleaseGrab(firstGrip.hand);
        return true;
    }

    public void ReleaseGrab(Transform source)
    {
        if (firstGrip.hand == source) firstGrip = default;
        if (secondGrip.hand == source) secondGrip = default;
        CompactGrips();
    }

    public void ReleaseGrabs()
    {
        firstGrip = secondGrip = default;
    }

    public void ReleasePoses() => posed = -1;

    private void RefreshDependencies()
    {
        dependencies.Clear();
        var root = Root;
        foreach (var other in Active)
            if (other && other != this && other.Root != root && root.IsChildOf(other.Root))
                dependencies.Add(other);
    }

    internal static bool CanDrive(Transform source)
    {
        foreach (var chain in Active)
            if (chain && source.IsChildOf(chain.Root))
                return true;
        return false;
    }

    private void Update() => SimulateInOrder();

    private void SimulateInOrder()
    {
        RefreshRootOwners();
        if (!OwnsRoot())
            return;
        if (simulatedFrame == Time.frameCount)
            return;
        simulatedFrame = Time.frameCount;

        // Descendant chains sample the pose after their ancestors have applied this frame's output.
        if (dirty)
            RefreshDependencies();
        foreach (var dependency in dependencies)
            if (dependency && dependency.isActiveAndEnabled)
                dependency.SimulateInOrder();

        ImitatedConstraint.EvaluateBeforePhysics(Root);
        if (NeedsRebuild)
            Rebuild();
        if (nodes.Count < 2)
            return;
        foreach (var node in nodes)
        {
            if (node.bone == null && node.firstChild >= 0)
            {
                Rebuild();
                break;
            }
        }
        if (Time.deltaTime <= 0f)
            return;

        SimulatePlaneColliderOwners();
        SampleRestPose();
        SampleColliders();
        if (firstGrip.segment != 0 || secondGrip.segment != 0)
            CompactGrips();

        var root = Root;
        var parent = root.parent;
        Vector3 anchor = root.position;
        var rootRotation = root.rotation;
        var worldPosition = root.root.position;
        var parentInverse = parent ? parent.worldToLocalMatrix : Matrix4x4.identity;
        bool advancedStretch = version == PhysBoneVersion.Version1_1 && integrationType == IntegrationType.Advanced;
        bool gravityDrivenBranches = version == PhysBoneVersion.Version1_1 &&
            integrationType == IntegrationType.Simplified && !singleChain && accumulateChainRotation &&
            limitType == LimitType.Angle && Mathf.Abs(gravity) >= 0.65f;
        // Resolve angular limits and contact in smaller increments on hanging
        // branches that receive most of their restoring force from gravity.
        float maximumStep = advancedStretch || gravityDrivenBranches ? 1f / ReferenceRate : MaximumStep;
        float elapsed = Mathf.Min(Time.deltaTime, 0.2f);
        int steps = Mathf.Min(MaxSteps, Mathf.CeilToInt(elapsed / maximumStep));
        if ((anchor - previousAnchor).sqrMagnitude > ResetDistanceSquared())
        {
            for (int i = 0; i < particles.Length; i++)
            {
                var particle = particles[i];
                particle.position = particle.rest;
                particle.velocity = float3.zero;
                particle.restingContact = false;
                particle.attachmentGravityFalloff = 0f;
                particles[i] = particle;
            }
            previousAnchor = anchor;
            previousWorldPosition = worldPosition;
            previousParentInverse = parentInverse;
            previousRootRotation = rootRotation;
        }
        if (steps > 0)
        {
            Matrix4x4 parentMatrix = parent ? parent.localToWorldMatrix : Matrix4x4.identity;
            Matrix4x4 parentMotion = parentMatrix * previousParentInverse;
            var worldMotion = (float3)(worldPosition - previousWorldPosition);
            // Parent indices precede children. Solve the proximal grip first regardless of closing order.
            var a = firstGrip;
            var b = secondGrip;
            if (b.segment > 0 && b.segment < a.segment) (a, b) = (b, a);
            var targetA = a.Target;
            var targetB = b.Target;
            if (a.segment > 0 && a.segment == b.segment)
            {
                // A single particle can only have one position.
                targetA = (targetA + targetB) * 0.5f;
                b = default;
            }
            // Solve inline so the next constraint sees ApplyPose in the original order.
            new Simulate
            {
                particles = particles, colliders = colliderData, colliderCount = geometry.Count,
                integration = integrationType, version = version, limit = limitType,
                singleChain = singleChain,
                accumulateChainRotation = accumulateChainRotation,
                steps = steps, deltaTime = elapsed / steps, start = (float3)previousAnchor, end = (float3)anchor,
                grabbed = a.segment, otherGrabbed = b.segment, posed = posed, immobileType = immobileType,
                radiusScale = RadiusScale,
                worldMotion = worldMotion,
                rootMotion = ToMath(rootRotation * Quaternion.Inverse(previousRootRotation)),
                attachmentFollow = parent ? AttachmentFollow : 1f,
                parentMotion = new float4x4((float4)parentMotion.GetColumn(0), (float4)parentMotion.GetColumn(1),
                    (float4)parentMotion.GetColumn(2), (float4)parentMotion.GetColumn(3)),
                grabTarget = targetA, otherTarget = targetB,
                poseTarget = posed >= 0 ? (float3)root.TransformPoint(posePosition) : float3.zero
            }.Run();
            previousWorldPosition = worldPosition;
            previousParentInverse = parentInverse;
            previousRootRotation = rootRotation;
            previousAnchor = anchor;
            ApplyPose();
        }
    }

    private float ResetDistanceSquared()
    {
        float distance = 0.5f;
        for (int i = 1; i < particles.Length; i++)
            distance = Mathf.Max(distance, math.distance(particles[0].rest, particles[i].rest) * 2f);
        return distance * distance;
    }

    private void ApplyPose()
    {
        // Aim each joint using its direct simulated children. The leaf stays in its sampled local rotation.
        for (int i = 0; i < nodes.Count; i++)
        {
            var node = nodes[i];
            if (!node.bone)
                continue;

            if (i > 0 && !node.pinned && version == PhysBoneVersion.Version1_1)
            {
                var particle = particles[i];
                float restLength = math.length(particle.direction);
                if (restLength > 1e-6f)
                {
                    float length = math.distance(particle.position, particles[node.parent].position);
                    node.bone.localPosition = node.localPosition * (length / restLength);
                }
            }
            if (node.firstChild >= 0 && !(node.childCount > 1 && multiChildType == MultiChildType.Ignore))
            {
                var from = Vector3.zero;
                var to = Vector3.zero;
                for (int c = node.firstChild; c < node.subtreeEnd; c = nodes[c].subtreeEnd)
                {
                    var child = nodes[c];
                    if (child.pinned)
                        continue;
                    from += node.bone.TransformVector(child.localPosition).normalized;
                    to += ((Vector3)(particles[c].position - particles[i].position)).normalized;
                    if (multiChildType == MultiChildType.First)
                        break;
                }
                if (from.sqrMagnitude > 1e-10f && to.sqrMagnitude > 1e-10f)
                    node.bone.rotation = Quaternion.FromToRotation(from, to) * node.bone.rotation;
            }
            node.outputPosition = node.bone.localPosition;
            node.outputRotation = node.bone.localRotation;
            node.written = true;
        }
    }

    private void OnDrawGizmosSelected()
    {
        if (!showGizmos)
            return;
        var chain = new List<GizmoSegment>();
        CollectGizmoSegments(Root, 0, chain);
        int maxDepth = 1;
        foreach (var segment in chain)
            maxDepth = Mathf.Max(maxDepth, segment.depth);
        var previous = Gizmos.color;
        foreach (var segment in chain)
        {
            float t = (float)segment.depth / maxDepth;
            Vector3 pivot = segment.parent.position;
            var delta = segment.tip - pivot;
            Gizmos.color = new Color(0.25f, 0.9f, 1f, boneOpacity);
            Gizmos.DrawLine(pivot, segment.tip);
            float r = Mathf.Max(0, Value(radius, radiusCurve, t));
            if (r > 0)
                Gizmos.DrawWireSphere(segment.tip, r);
            if (limitType != LimitType.None && delta.sqrMagnitude > 1e-10f && limitOpacity > 0)
                DrawLimit(segment.parent, delta, t);
        }
        Gizmos.color = previous;
    }

    private struct GizmoSegment
    {
        public Transform parent;
        public Vector3 tip;
        public int depth;
    }

    private void CollectGizmoSegments(Transform bone, int depth, List<GizmoSegment> segments,
        bool onSecondaryBranch = false, bool addLeafEndpoint = true)
    {
        var children = new List<Transform>();
        foreach (Transform child in bone)
        {
            bool secondaryBranch = multiChildType == MultiChildType.First && children.Count > 0;
            if (IgnoreChild(child) || ShouldSkipChildChain(child, onSecondaryBranch || secondaryBranch) ||
                IsIndependentIgnoreBranch(child, children.Count))
                continue;
            children.Add(child);
        }
        for (int i = 0; i < children.Count; i++)
        {
            var child = children[i];
            if (children.Count == 1 || multiChildType == MultiChildType.Average ||
                multiChildType == MultiChildType.First && i == 0)
                segments.Add(new GizmoSegment { parent = bone, tip = child.position, depth = depth + 1 });
            bool secondaryBranch = multiChildType == MultiChildType.First && i > 0;
            CollectGizmoSegments(child, depth + 1, segments, onSecondaryBranch || secondaryBranch, !secondaryBranch);
        }
        if (addLeafEndpoint && children.Count == 0 && endpointPosition.sqrMagnitude > 1e-12f)
            segments.Add(new GizmoSegment { parent = bone, tip = bone.TransformPoint(endpointPosition), depth = depth + 1 });
    }

    private void DrawLimit(Transform joint, Vector3 delta, float t)
    {
        Quaternion frame = WorldLimitFrame(joint, delta, LimitOffset(LimitRotation(t)));
        float pitch = Mathf.Deg2Rad * Mathf.Clamp(limitType == LimitType.Polar
            ? Value(maxPitch, maxPitchCurve, t) : Value(maxAngle, maxAngleCurve, t), 0, 180);
        float yaw = Mathf.Deg2Rad * Mathf.Clamp(Value(maxYaw, maxYawCurve, t), 0, 180);
        var pivot = joint.position;
        float length = delta.magnitude;
        Gizmos.color = new Color(1f, 0.72f, 0.18f, limitOpacity);

        if (limitType == LimitType.Polar)
        {
            DrawArc(0);
            DrawArc(-yaw);
            DrawArc(yaw);
            for (int side = -1; side <= 1; side += 2)
            {
                var previous = Point(pitch * side, -yaw);
                for (int i = 1; i <= 24; i++)
                {
                    var next = Point(pitch * side, Mathf.Lerp(-yaw, yaw, i / 24f));
                    Gizmos.DrawLine(previous, next);
                    previous = next;
                }
            }
        }
        else if (limitType == LimitType.Hinge)
        {
            DrawArc(0);
        }
        else
        {
            var previous = ConePoint(0);
            for (int i = 1; i <= 32; i++)
            {
                var next = ConePoint(i * (2f * Mathf.PI / 32f));
                Gizmos.DrawLine(previous, next);
                if (i % 8 == 0) Gizmos.DrawLine(pivot, next);
                previous = next;
            }
        }

        Vector3 Point(float p, float y)
            => pivot + frame * new Vector3(Mathf.Sin(y), Mathf.Cos(y) * Mathf.Cos(p), Mathf.Cos(y) * Mathf.Sin(p)) * length;

        Vector3 ConePoint(float bearing)
            => pivot + frame * new Vector3(Mathf.Sin(pitch) * Mathf.Cos(bearing), Mathf.Cos(pitch),
                Mathf.Sin(pitch) * Mathf.Sin(bearing)) * length;

        void DrawArc(float y)
        {
            var previous = Point(-pitch, y);
            Gizmos.DrawLine(pivot, previous);
            for (int i = 1; i <= 24; i++)
            {
                var next = Point(Mathf.Lerp(-pitch, pitch, i / 24f), y);
                Gizmos.DrawLine(previous, next);
                previous = next;
            }
            Gizmos.DrawLine(pivot, previous);
        }
    }

    [BurstCompile]
    private struct Simulate : IJob
    {
        public NativeArray<Particle> particles;
        [ReadOnly] public NativeArray<ImitatedPhysicsCollider.Geometry> colliders;
        public int colliderCount, steps, grabbed, otherGrabbed, posed;
        public float3 start, end, grabTarget, otherTarget, poseTarget, worldMotion;
        public float4x4 parentMotion;
        public quaternion rootMotion;
        public ImmobileType immobileType;
        public float deltaTime, attachmentFollow, radiusScale;
        public IntegrationType integration;
        public PhysBoneVersion version;
        public LimitType limit;
        public bool singleChain;
        public bool accumulateChainRotation;

        public void Execute()
        {
            float frameTime = deltaTime * ReferenceRate;
            bool stabilizeShortLinks = version == PhysBoneVersion.Version1_1 && integration == IntegrationType.Advanced;
            var anchorStep = (end - start) / steps;
            float verticalStep = math.abs(anchorStep.y);
            float verticalWeight = math.smoothstep(0.55f, 0.95f,
                verticalStep / math.max(1e-6f, math.length(anchorStep)));
            var lastParentMotion = float4x4.identity;
            var incrementalRotation = steps == 1 ? rootMotion : math.slerp(quaternion.identity, rootMotion, 1f / steps);
            for (int step = 1; step <= steps; step++)
            {
                float fraction = (float)step / steps;
                var root = particles[0];
                var nextRoot = math.lerp(start, end, fraction);
                var motion = parentMotion;
                if (steps > 1)
                {
                    var blendedMotion = new float4x4(
                        math.lerp(float4x4.identity.c0, parentMotion.c0, fraction),
                        math.lerp(float4x4.identity.c1, parentMotion.c1, fraction),
                        math.lerp(float4x4.identity.c2, parentMotion.c2, fraction),
                        math.lerp(float4x4.identity.c3, parentMotion.c3, fraction));
                    motion = math.abs(math.determinant(lastParentMotion)) > 1e-8f
                        ? math.mul(blendedMotion, math.inverse(lastParentMotion)) : float4x4.identity;
                    lastParentMotion = blendedMotion;
                }
                Transport(root.position, nextRoot, motion, incrementalRotation);
                root.position = nextRoot;
                root.direction = float3.zero;
                root.chainRotation = quaternion.identity;
                particles[0] = root;
                for (int i = 1; i < particles.Length; i++)
                {
                    var p = particles[i];
                    var parent = particles[p.parent];
                    float length = math.length(p.direction);
                    var baseAxis = math.normalizesafe(p.direction, new float3(0, 1, 0));
                    var inherited = accumulateChainRotation ? parent.chainRotation : parent.parent < 0 ? quaternion.identity
                        : FromTo(parent.direction, parent.position - particles[parent.parent].position);
                    var axis = math.mul(inherited, baseAxis);
                    var neutral = parent.position + axis * length;
                    if (p.pinned || length < 1e-6f)
                    {
                        p.velocity = float3.zero;
                        p.position = neutral;
                        p.chainRotation = inherited;
                        particles[i] = p;
                        continue;
                    }

                    bool isHeld = i == grabbed || i == otherGrabbed;
                    var previous = p.position;
                    float momentumAfterImpulse = 1f;
                    float settlingWeight = 0f;
                    float pullMomentumDamping = 0f;
                    float verticalAttachmentFollow = 0f;
                    if (stabilizeShortLinks && !isHeld && i != posed)
                    {
                        var pivotMovement = parent.position + p.previousOffset - previous;
                        float parentLength = math.length(parent.direction);
                        float shortness = math.saturate(1f - 2f * length / math.max(1e-6f, parentLength));
                        // Small links otherwise see a disproportionately large angular impulse when their pivot moves.
                        float carry = shortness * 0.68f;
                        if (singleChain && immobileType == ImmobileType.World && parent.parent >= 0)
                        {
                            // Carry more of the pivot travel through a world-immobile chain
                            // so successive links do not amplify abrupt turns toward the tip.
                            float depth = (float)i / (particles.Length - 1);
                            float worldImmobility = math.smoothstep(0.5f, 1f, p.immobile);
                            float normalFollow = 0.48f * math.smoothstep(0.15f, 0.85f, depth);
                            float pivotSpeed = math.length(pivotMovement) / (length * frameTime);
                            float downstream = math.smoothstep(0.18f, 0.50f, depth);
                            float rapidFollow = 0.95f * downstream;
                            float impulse = math.smoothstep(0.08f, 0.32f, pivotSpeed);
                            float follow = worldImmobility *
                                math.lerp(normalFollow, rapidFollow, impulse);
                            carry = math.lerp(carry, 1f, follow);

                            // Pull and stiffness are sampled from the force curves at this link.
                            // Use that resistance to shed momentum only during a sharp pivot movement.
                            float resistance = 1f - (1f - p.pull) * (1f - p.stiffness);
                            float damping = 1.65f * worldImmobility * downstream * impulse * resistance;
                            momentumAfterImpulse = 1f - math.min(0.9f, damping);
                            settlingWeight = worldImmobility * downstream * (1f - impulse);
                            pullMomentumDamping = worldImmobility * downstream * math.lerp(0.53f, 1f, p.stiffness);
                        }
                        previous += pivotMovement * carry;
                        if (singleChain && immobileType == ImmobileType.World && verticalWeight > 0f)
                        {
                            // Fast vertical travel over a short link can turn a small
                            // change in position into a large swing at the attachment.
                            float relativeSpeed = verticalStep / (length * frameTime);
                            float verticalFollow = verticalWeight * math.smoothstep(0.035f, 0.18f, relativeSpeed) *
                                math.smoothstep(0.5f, 1f, p.immobile);
                            previous.y += pivotMovement.y * (1f - carry) * (0.52f * verticalFollow);
                            momentumAfterImpulse *= 1f - 0.30f * verticalFollow;
                            if (parent.parent < 0)
                                verticalAttachmentFollow = verticalFollow;
                        }
                    }
                    bool advanced = integration == IntegrationType.Advanced;
                    bool legacy = version == PhysBoneVersion.Version1_0;
                    var down = new float3(0, -1, 0);
                    // Legacy falloff is relative to how its original gravity direction
                    // was rotated by the upstream bones, rather than its own tip angle.
                    float alignment = legacy
                        ? math.dot(down, math.mul(inherited, p.restGravityWorld))
                        : math.dot(axis, math.normalizesafe(previous - parent.position, axis));
                    float gravity = p.gravity * (1f - p.falloff * math.saturate(alignment));
                    float tippingWeight = 0f;
                    float uprightReturn = 0f;
                    if (!legacy && !advanced && particles.Length == 2 && limit == LimitType.Angle &&
                        p.falloff > 0f && !isHeld && i != posed &&
                        math.dot(axis, p.restGravityWorld) * math.sign(p.gravity) < 0f)
                    {
                        // A constrained segment that faces against gravity stays off its
                        // authored gravity reference while tilted. Build up that effect
                        // over time so a brief change in pose does not tip the segment.
                        float attachmentTilt = math.length(p.restGravityWorld - down);
                        float tiltFalloff = math.saturate(1.35f * attachmentTilt);
                        float release = math.smoothstep(0.015f, 0.12f, p.attachmentGravityFalloff - tiltFalloff) *
                            (1f - math.smoothstep(0.35f, 0.65f, attachmentTilt));
                        uprightReturn = release * p.falloff;
                        // The fall is speed-limited while the tilt builds or is held.
                        // Release the limit as the attachment moves back toward upright.
                        tippingWeight = p.falloff * math.smoothstep(0.18f, 0.42f, attachmentTilt) * (1f - release);
                        float responseTime = tiltFalloff > p.attachmentGravityFalloff
                            ? 0.34f : math.lerp(0.075f, 0.04f, release);
                        p.attachmentGravityFalloff = math.lerp(p.attachmentGravityFalloff, tiltFalloff,
                            1f - math.exp(-deltaTime / responseTime));
                        float heldFraction = p.attachmentGravityFalloff / math.max(1e-5f, tiltFalloff);
                        float heldTilt = p.attachmentGravityFalloff * math.smoothstep(0.40f, 0.85f, heldFraction);
                        float swingFalloff = (1f - math.saturate(alignment)) *
                            (1f - 0.85f * math.smoothstep(0.18f, 0.45f, attachmentTilt));
                        float falloffAngle = math.max(swingFalloff, heldTilt);
                        gravity = p.gravity * math.lerp(1f, falloffAngle, p.falloff);
                    }
                    float effectivePull = math.saturate(p.pull * (1f + 0.85f * uprightReturn));
                    if (advanced && !legacy && particles.Length == 2 && limit == LimitType.None &&
                        math.abs(p.gravity) < 1e-6f && p.immobile <= 0f && !isHeld && i != posed)
                    {
                        // A stiff single segment retains its orientation during a turn.
                        // Keep full Pull available, but let stiffness resist a partial pull.
                        float orientationHold = p.stiffness * math.smoothstep(0.55f, 0.85f, p.stiffness);
                        effectivePull *= 1f - orientationHold * (1f - p.pull);
                    }
                    float spring = p.spring;
                    if (!advanced && !legacy && particles.Length == 2 && limit == LimitType.Hinge &&
                        !isHeld && i != posed)
                    {
                        // A tight hinge limits how much swing can build up on a single link.
                        // Keep strong springs responsive instead of letting them stay at the stop.
                        float narrowHinge = 1f - math.smoothstep(math.radians(20f), math.radians(45f), p.pitch);
                        spring *= 1f - 0.145f * narrowHinge * math.smoothstep(0.85f, 1f, spring);
                    }
                    if (!advanced && spring > 0.2f)
                    {
                        // Simplified springs with high bounce restore more slowly.
                        // Keep full pull authoritative at the top of the range.
                        float bounce = spring * spring * spring - 0.008f;
                        float pullScale = math.max(0.04f, 1f - 1.43f * bounce);
                        effectivePull *= math.lerp(pullScale, 1f, p.pull * p.pull);
                    }
                    bool hangingBranch = !advanced && !legacy && !singleChain && accumulateChainRotation &&
                        limit == LimitType.Angle;
                    float clothDamping = hangingBranch
                        ? math.smoothstep(0.65f, 1f, math.abs(gravity)) *
                          (1f - math.smoothstep(0.20f, 0.45f, p.spring))
                        : 0f;
                    // Legacy Simplified restores faster than either newer Simplified or Advanced.
                    float recoveryRate = legacy && !advanced ? 1.48f : RecoveryScale;
                    if (clothDamping > 0f && !isHeld && i != posed)
                    {
                        // A lifted hanging branch should fall back under gravity
                        // without accelerating its small movements near vertical.
                        var direction = math.normalizesafe(previous - parent.position, axis);
                        float lift = 1f - math.dot(direction, down * math.sign(gravity));
                        recoveryRate *= 1f + 0.24f * clothDamping * math.smoothstep(0.16f, 0.36f, lift);
                    }
                    if (legacy && !advanced && singleChain && particles.Length > 3)
                    {
                        // The tip of a long chain follows bends from its ancestors
                        // before returning to its local rest direction.
                        float depth = (float)i / (particles.Length - 1);
                        recoveryRate *= math.lerp(1f, 0.58f, math.smoothstep(0.25f, 1f, depth));
                    }
                    float recovery = 1f - math.pow(1f - effectivePull, frameTime * recoveryRate);
                    var target = neutral;
                    if (!legacy && math.abs(gravity) > 0f)
                    {
                        var gravityAxis = math.normalizesafe(
                            math.lerp(axis, down * math.sign(gravity), math.abs(gravity)), axis);
                        target = parent.position + gravityAxis * length;
                    }
                    if (isHeld)
                        target = i == grabbed ? grabTarget : otherTarget;

                    float momentumRetention = advanced ? p.momentum : spring * (0.8f + 0.25f * spring);
                    momentumRetention *= 1f - 0.46f * clothDamping;
                    float retention = math.pow(math.min(0.96f, momentumRetention) * momentumAfterImpulse, frameTime);
                    if (settlingWeight > 0f)
                    {
                        // Once the pivot slows, damp the return and dissipate more on the rebound.
                        // The damping limit follows the local pull strength and the substep size.
                        float outward = math.saturate(math.dot(
                            math.normalizesafe(previous - target), math.normalizesafe(p.velocity)));
                        float pullStep = math.sqrt(recovery);
                        float criticalRetention = (1f - pullStep) / (1f + pullStep);
                        float dampingWeight = settlingWeight * math.lerp(0.55f, 1f, outward);
                        retention = math.lerp(retention, math.min(retention, criticalRetention), dampingWeight);
                    }
                    var candidate = previous + p.velocity * (retention * deltaTime);
                    bool gravityCanSquish = !legacy && limit != LimitType.None && math.abs(gravity) > 1e-6f &&
                        p.stretchMotion > 0f && p.squish > 0f;

                    // Stiffness transfers the pivot motion while retaining the segment's previous orientation.
                    if (advanced && p.stiffness > 0f)
                    {
                        // Retain the compressed length while gravity pushes against an angular limit.
                        // Restoring the full length here would undo squish on every substep.
                        float heldLength = gravityCanSquish ? math.length(p.previousOffset) : length;
                        var held = parent.position + math.normalizesafe(p.previousOffset, axis) * heldLength;
                        float stiffness = p.stiffness;
                        if (legacy)
                            stiffness *= 1f - 2f * math.max(0f, stiffness - 0.2f) * (1f - stiffness);
                        float hold = 1f - math.pow(1f - stiffness, frameTime);
                        if (!isHeld && i != posed)
                            candidate = math.lerp(candidate, held, hold);
                    }

                    var beforePull = candidate;
                    candidate = !legacy && math.abs(gravity) > 0f && !isHeld
                        ? RecoverAgainstGravity(candidate, target, parent.position, p.pivotDirection, recovery)
                        : math.lerp(candidate, target, recovery);
                    if (legacy)
                    {
                        // Version 1.0 adds gravity independently of pull. Scale by the same
                        // timestep as the recovery term to keep the resting tilt consistent.
                        float gravityStep = p.pull > 1e-5f ? recovery / p.pull : frameTime * RecoveryScale;
                        candidate += down * (gravity * length * gravityStep);
                    }
                    // Pull still changes the pose, but its correction should not fully
                    // accumulate as momentum in a world-immobile Advanced chain.
                    var pullDisplacement = candidate - beforePull;
                    bool interacting = isHeld || i == posed;
                    if (isHeld)
                    {
                        float strength = p.grab >= 0.999f ? 1f : 1f - math.exp(-p.grab * 38f * deltaTime);
                        candidate = math.lerp(candidate, target, strength);
                    }
                    if (i == posed)
                        candidate = poseTarget;

                    if (verticalAttachmentFollow > 0f)
                    {
                        var direction = math.normalizesafe(candidate - parent.position, axis);
                        float bend = 1f - math.dot(direction, axis);
                        float liftCorrection = 0.52f * verticalAttachmentFollow *
                            math.smoothstep(0.022f, 0.072f, bend);
                        candidate = math.lerp(candidate, neutral, liftCorrection);
                    }

                    bool stretchable = version == PhysBoneVersion.Version1_1;
                    float min = stretchable ? length * (1f - p.squish) : length;
                    float max = stretchable ? length * (1f + p.stretch) : length;
                    float segmentLength = length;
                    if (min < length || max > length)
                    {
                        float wanted = math.length(candidate - parent.position);
                        if (!interacting && advanced && gravityCanSquish && p.stiffness > 0f)
                            wanted = math.lerp(wanted, math.length(beforePull - parent.position), p.stiffness);
                        if (!interacting && p.stretchMotion < 1f)
                        {
                            // Apply Stretch Motion to the new displacement. Carry the existing
                            // deformation forward with pull so it is only attenuated once.
                            float relaxedLength = math.lerp(math.length(p.previousOffset), length, recovery);
                            wanted = p.stretchMotion > 0f ? math.lerp(relaxedLength, wanted, p.stretchMotion) : length;
                        }
                        segmentLength = math.clamp(wanted, min, max);
                    }
                    var frame = math.mul(inherited, p.limitFrame);
                    candidate = Constrain(candidate, parent.position, axis, frame, segmentLength, p);

                    if (tippingWeight > 0f)
                    {
                        // Keep the tilt response within the angular speed of a fall,
                        // including momentum accumulated before the gravity builds up.
                        var previousDirection = math.normalizesafe(p.previousOffset, axis);
                        var direction = math.normalizesafe(candidate - parent.position, axis);
                        float angle = math.acos(math.clamp(math.dot(previousDirection, direction), -1f, 1f));
                        float maximumStep = math.radians(150f) * deltaTime;
                        if (angle > maximumStep)
                        {
                            float progress = math.lerp(1f, maximumStep / angle, tippingWeight);
                            var turn = math.slerp(quaternion.identity, FromTo(previousDirection, direction), progress);
                            candidate = Constrain(parent.position + math.mul(turn, previousDirection) * segmentLength,
                                parent.position, axis, frame, segmentLength, p);
                        }
                    }

                    var integrated = candidate;
                    for (int pass = 0; pass < 4; pass++)
                    {
                        var correction = float3.zero;
                        for (int c = 0; c < colliderCount; c++)
                        {
                            var collider = colliders[c];
                            var push = Push(parent.position, candidate,
                                p.segmentRadius * radiusScale, p.radius * radiusScale, collider);
                            candidate += push;
                            correction += math.abs(push);
                        }
                        if (math.lengthsq(correction) < 1e-12f)
                            break;
                        if (stretchable)
                            segmentLength = math.clamp(math.length(candidate - parent.position), min, max);
                        candidate = Constrain(candidate, parent.position, axis, frame, segmentLength, p);
                    }

                    var collisionCorrection = candidate - integrated;
                    float contactSettling = 0f;
                    if (limit != LimitType.None && math.lengthsq(collisionCorrection) > 1e-12f && !interacting)
                    {
                        // When the pivot is nearly still, relax conflicting contact and
                        // angle projections instead of bouncing between them every frame.
                        var pivotTravel = parent.position - (previous - p.previousOffset);
                        float relativeTravel = math.length(pivotTravel) / length;
                        contactSettling = 1f - math.smoothstep(0.005f, 0.035f, relativeTravel);
                        var relaxed = math.lerp(candidate, previous, 0.65f * contactSettling);
                        candidate = Constrain(relaxed, parent.position, axis, frame, segmentLength, p);
                        var stepOffset = candidate - previous;
                        // A small reversal is contact chatter. Keep the previously accepted
                        // direction until the pivot or the requested direction moves again.
                        p.restingContact = contactSettling > 0.95f &&
                            math.lengthsq(stepOffset) < length * length * 0.0001f &&
                            (p.restingContact || math.dot(stepOffset, p.velocity) < 0f);
                        if (p.restingContact)
                            candidate = Constrain(previous, parent.position, axis, frame, segmentLength, p);
                    }

                    if (contactSettling <= 0f)
                        p.restingContact = false;
                    p.position = candidate;
                    if (accumulateChainRotation)
                    {
                        // Compose the upstream bend in the same order as the output transforms.
                        p.chainRotation = math.mul(FromTo(axis, candidate - parent.position), inherited);
                    }
                    p.velocity = (integrated - previous - pullDisplacement * pullMomentumDamping) / deltaTime;
                    var collisionNormal = math.normalizesafe(collisionCorrection);
                    // Cancel motion into the contact without feeding the positional push into momentum.
                    p.velocity -= collisionNormal * math.min(0f, math.dot(p.velocity, collisionNormal));
                    p.velocity = math.lerp(p.velocity, (candidate - previous) * (0.2f / deltaTime), contactSettling);
                    var tangentAxis = math.normalizesafe(candidate - parent.position, axis);
                    p.velocity -= tangentAxis * math.dot(p.velocity, tangentAxis);
                    particles[i] = p;
                }
            }

            if (grabbed > 0)
            {
                int shared = 0;
                if (otherGrabbed > 0)
                {
                    // Keep the common path fixed when solving separate branches.
                    int a = grabbed, b = otherGrabbed;
                    while (a != b)
                    {
                        if (a > b) a = particles[a].parent;
                        else b = particles[b].parent;
                    }
                    shared = a;
                }
                SolveGrabChain(grabbed, grabTarget, shared == grabbed ? 0 : shared);
                if (otherGrabbed > 0)
                    SolveGrabChain(otherGrabbed, otherTarget, shared);
            }
        }

        private void SolveGrabChain(int grabbed, float3 grabTarget, int stopAt)
        {
            var tip = particles[grabbed];
            int anchor = tip.parent;
            if (anchor <= 0 || particles[anchor].pinned || tip.grab <= 0f)
                return;

            // A pinned branch start is an anchor just like the root.
            while (anchor > 0 && anchor != stopAt && !particles[anchor].pinned)
                anchor = particles[anchor].parent;

            for (int i = 0; i < particles.Length; i++)
            {
                var p = particles[i];
                p.positionBeforeGrabSolve = p.position;
                p.onGrabPath = false;
                particles[i] = p;
            }
            for (int i = grabbed; i != anchor; i = particles[i].parent)
            {
                var p = particles[i];
                p.onGrabPath = true;
                particles[i] = p;
            }

            float strength = tip.grab >= 0.999f ? 1f : 1f - math.exp(-tip.grab * 38f * deltaTime * steps);
            var target = math.lerp(tip.position, grabTarget, strength);
            var anchorParticle = particles[anchor];
            var anchorPosition = anchorParticle.position;
            var anchorRotation = quaternion.identity;
            if (anchorParticle.parent >= 0)
            {
                anchorRotation = accumulateChainRotation ? anchorParticle.chainRotation :
                    FromTo(anchorParticle.direction, anchorPosition - particles[anchorParticle.parent].position);
            }

            if (tip.parent != anchor)
                SeedGrabBend(grabbed, anchorPosition, target);
            for (int pass = 0; pass < 8; pass++)
            {
                var p = particles[grabbed];
                p.position = target;
                particles[grabbed] = p;

                // Pull the ancestors toward the hand, then project forward from the anchor
                // so segment lengths, authored limits, and collider contacts are retained.
                for (int i = grabbed; particles[i].parent != anchor; i = particles[i].parent)
                {
                    p = particles[i];
                    var parent = particles[p.parent];
                    float length = math.distance(p.positionBeforeGrabSolve, parent.positionBeforeGrabSolve);
                    var backwards = math.normalizesafe(parent.position - p.position,
                        math.normalizesafe(-p.direction));
                    parent.position = p.position + backwards * length;
                    particles[p.parent] = parent;
                }
                anchorParticle.chainRotation = anchorRotation;
                particles[anchor] = anchorParticle;

                for (int i = anchor + 1; i <= grabbed; i++)
                {
                    p = particles[i];
                    if (!p.onGrabPath)
                        continue;
                    var parent = particles[p.parent];
                    float length = math.distance(p.positionBeforeGrabSolve, parent.positionBeforeGrabSolve);
                    var inherited = parent.chainRotation;
                    var axis = math.mul(inherited, math.normalizesafe(p.direction, new float3(0f, 1f, 0f)));
                    var frame = math.mul(inherited, p.limitFrame);
                    var constrained = Constrain(p.position, parent.position, axis, frame, length, p);
                    for (int c = 0; c < colliderCount; c++)
                        constrained += Push(parent.position, constrained,
                            p.segmentRadius * radiusScale, p.radius * radiusScale, colliders[c]);
                    p.position = Constrain(constrained, parent.position, axis, frame, length, p);
                    p.chainRotation = math.mul(FromTo(axis, p.position - parent.position), inherited);
                    particles[i] = p;
                }

                if (math.distancesq(particles[grabbed].position, target) < 1e-8f)
                    break;
            }

            for (int i = anchor + 1; i < particles.Length; i++)
            {
                var p = particles[i];
                var parent = particles[p.parent];
                if (!p.onGrabPath)
                    p.position += parent.position - parent.positionBeforeGrabSolve;
                else
                {
                    // Do not turn the positional grab correction into release velocity.
                    var axis = math.normalizesafe(p.position - parent.position);
                    p.velocity -= axis * math.dot(p.velocity, axis);
                }
                particles[i] = p;
            }
        }

        private void SeedGrabBend(int grabbed, float3 anchor, float3 target)
        {
            var tip = particles[grabbed];
            var offset = tip.position - anchor;
            var targetOffset = target - anchor;
            var axis = math.normalizesafe(offset);
            if (math.lengthsq(targetOffset) >= math.lengthsq(offset) ||
                math.dot(axis, math.normalizesafe(targetOffset)) < 0.999f)
                return;

            var parent = particles[tip.parent];
            var jointOffset = parent.position - anchor;
            if (math.lengthsq(math.cross(jointOffset, axis)) > 1e-8f)
                return;
            var bend = math.normalizesafe(tip.pivotDirection - axis * math.dot(tip.pivotDirection, axis));
            parent.position += bend * (0.08f * math.distance(parent.position, tip.position));
            particles[tip.parent] = parent;
        }

        private static float3 RecoverAgainstGravity(float3 position, float3 target, float3 pivot,
            float3 bendReference, float recovery)
        {
            var linear = math.lerp(position, target, recovery);
            if (recovery <= 0f || recovery >= 1f)
                return linear;

            var fromOffset = position - pivot;
            var targetOffset = target - pivot;
            var from = math.normalizesafe(fromOffset);
            var to = math.normalizesafe(targetOffset);
            float dot = math.clamp(math.dot(from, to), -1f, 1f);
            if (dot >= -0.8f)
                return linear;

            // Linear pull is radial at a reversal and vanishes after length projection.
            var tangent = to - from * dot;
            var reference = bendReference - from * math.dot(bendReference, from);
            var alternate = math.abs(from.x) < 0.8f ? new float3(1, 0, 0) : new float3(0, 0, 1);
            var fallback = math.normalizesafe(reference, math.normalize(math.cross(from, alternate)));
            tangent = math.lengthsq(tangent) > 1e-6f ? math.normalize(tangent) : fallback;
            math.sincos(math.acos(dot) * recovery, out float sine, out float cosine);
            float length = math.lerp(math.length(fromOffset), math.length(targetOffset), recovery);
            var angular = pivot + (cosine * from + sine * tangent) * length;
            return math.lerp(linear, angular, math.smoothstep(0.8f, 0.98f, -dot));
        }

        private void Transport(float3 oldRoot, float3 newRoot, float4x4 motion, quaternion rotation)
        {
            var translation = newRoot - oldRoot;
            bool adjustWorldTranslation = version == PhysBoneVersion.Version1_1 &&
                integration == IntegrationType.Simplified && immobileType == ImmobileType.World && singleChain;
            for (int i = particles.Length - 1; i > 0; i--)
            {
                var particle = particles[i];
                float worldFollow = particle.immobile;
                if (adjustWorldTranslation)
                {
                    // High Spring in Simplified allows more lag when the world
                    // moves. Preserve both endpoints of the Immobile range.
                    float springWeight = math.smoothstep(0.45f, 0.85f, particle.spring);
                    worldFollow -= 0.14f * springWeight * math.min(worldFollow, 1f - worldFollow);
                }
                var arm = particle.position - oldRoot;
                var rotationOffset = math.mul(rotation, arm) - arm;
                var oldOffset = particle.position - particles[particle.parent].position;
                particle.previousOffset = math.lerp(oldOffset, math.mul(rotation, oldOffset), attachmentFollow);
                var follow = translation * attachmentFollow + rotationOffset * attachmentFollow;
                var velocity = math.lerp(particle.velocity, math.mul(rotation, particle.velocity), attachmentFollow);
                if (immobileType == ImmobileType.World)
                    follow += worldFollow * (1f - attachmentFollow) * worldMotion / steps;
                else if (particle.immobile > 0f)
                {
                    follow = math.lerp(follow, math.transform(motion, particle.position) - particle.position,
                        particle.immobile);
                    var parentOffset = math.mul(motion, new float4(oldOffset, 0f)).xyz;
                    particle.previousOffset = math.lerp(particle.previousOffset, parentOffset, particle.immobile);
                    var parentVelocity = math.mul(motion, new float4(particle.velocity, 0f)).xyz;
                    velocity = math.lerp(velocity, parentVelocity, particle.immobile);
                }
                particle.position += follow;
                particle.velocity = velocity;
                particles[i] = particle;
            }
        }

        private float3 Constrain(float3 candidate, float3 pivot, float3 axis, quaternion frame, float length, Particle p)
        {
            var direction = math.normalizesafe(candidate - pivot, axis);
            if (limit == LimitType.None)
                return pivot + direction * length;
            var local = math.mul(math.inverse(frame), direction);
            if (limit == LimitType.Angle)
            {
                float angle = math.acos(math.clamp(local.y, -1f, 1f));
                if (angle > p.pitch)
                {
                    var side = math.normalizesafe(new float2(local.x, local.z), new float2(1, 0));
                    math.sincos(p.pitch, out float sine, out float cosine);
                    local = new float3(side.x * sine, cosine, side.y * sine);
                }
            }
            else if (limit == LimitType.Hinge)
            {
                float angle = math.clamp(math.atan2(local.z, local.y), -p.pitch, p.pitch);
                math.sincos(angle, out float sine, out float cosine);
                local = new float3(0, cosine, sine);
            }
            else
            {
                float pitch = math.clamp(math.atan2(local.z, local.y), -p.pitch, p.pitch);
                float yaw = math.clamp(math.atan2(local.x, math.length(local.yz)), -p.yaw, p.yaw);
                math.sincos(pitch, out float sp, out float cp);
                math.sincos(yaw, out float sy, out float cy);
                local = new float3(sy, cy * cp, cy * sp);
            }
            return pivot + math.mul(frame, local) * length;
        }

        private static quaternion FromTo(float3 from, float3 to)
        {
            float3 a = math.normalizesafe(from);
            float3 b = math.normalizesafe(to);
            if (math.lengthsq(a) < 0.5f || math.lengthsq(b) < 0.5f)
                return quaternion.identity;
            float dot = math.dot(a, b);
            if (dot < -0.99999f)
            {
                var reference = math.abs(a.x) < 0.8f ? new float3(1, 0, 0) : new float3(0, 1, 0);
                return new quaternion(new float4(math.normalize(math.cross(a, reference)), 0f));
            }
            return math.normalize(new quaternion(new float4(math.cross(a, b), 1f + dot)));
        }

        private static float3 Push(float3 pivot, float3 tip, float pivotRadius, float tipRadius,
            ImitatedPhysicsCollider.Geometry shape)
        {
            // A zero radius disables collision for the corresponding bone.
            if (tipRadius <= 0f && (shape.sphere || pivotRadius <= 0f))
                return float3.zero;

            if (shape.shape == ImitatedPhysicsCollider.Shape.Plane)
            {
                var normal = shape.normal;
                // Only the tip can move. For a plane the signed clearance varies
                // linearly along the segment, so moving the tip cannot fix a buried pivot.
                float tipDistance = math.dot(tip - shape.a, normal);
                return normal * math.max(0f, tipRadius - tipDistance);
            }
            if (shape.inside)
            {
                var difference = tip - Closest(tip, shape.a, shape.b);
                float distanceFromAxis = math.length(difference);
                float allowed = math.max(0f, shape.radius - tipRadius);
                return distanceFromAxis > allowed
                    ? -difference * ((distanceFromAxis - allowed) / distanceFromAxis) : float3.zero;
            }

            float t = 1f;
            var bonePoint = tip;
            var shapePoint = Closest(tip, shape.a, shape.b);
            if (!shape.sphere)
                ClosestPair(pivot, tip, shape.a, shape.b, out bonePoint, out shapePoint, out t);
            float3 separation = bonePoint - shapePoint;
            float distance = math.length(separation);
            float separationRadius = shape.radius + math.lerp(pivotRadius, tipRadius, t);
            if (!shape.sphere)
            {
                float pivotDistance = math.distance(pivot, Closest(pivot, shape.a, shape.b));
                if (pivotDistance < shape.radius + pivotRadius)
                {
                    // The pivot is fixed. Resolve deeper penetration along the segment,
                    // and let a segment that leaves the collider keep moving out of it.
                    separationRadius = pivotDistance;
                    var tipOffset = tip - Closest(tip, shape.a, shape.b);
                    float tipDistance = math.length(tipOffset);
                    bool movesDeeper = tipDistance < pivotDistance;
                    bool embeddedPivotTouchesTip = pivotDistance < shape.radius && tipDistance < shape.radius + tipRadius;
                    if (t < 0.25f && (movesDeeper || embeddedPivotTouchesTip))
                    {
                        // A fixed pivot can overlap the swept radius, but the movable tip
                        // still has to resolve its own contact when it moves deeper.
                        separation = tipOffset;
                        distance = tipDistance;
                        separationRadius = shape.radius + tipRadius;
                        t = 1f;
                }
                }
            }
            float depth = separationRadius - distance;
            if (depth <= 0f)
                return float3.zero;
            var fallback = math.cross(tip - pivot, shape.b - shape.a);
            if (math.lengthsq(fallback) < 1e-10f)
                fallback = math.cross(tip - pivot, new float3(1, 0, 0));
            if (math.lengthsq(fallback) < 1e-10f)
                fallback = new float3(0, 1, 0);
            return math.normalizesafe(separation, math.normalize(fallback)) * (depth / math.max(0.25f, t));
        }

        private static float3 Closest(float3 point, float3 a, float3 b)
        {
            var axis = b - a;
            return a + axis * math.saturate(math.dot(point - a, axis) / math.max(1e-12f, math.lengthsq(axis)));
        }

        private static void ClosestPair(float3 a, float3 b, float3 c, float3 d,
            out float3 pointA, out float3 pointB, out float t)
        {
            var u = b - a;
            var v = d - c;
            var w = a - c;
            float uu = math.max(1e-12f, math.dot(u, u));
            float vv = math.max(1e-12f, math.dot(v, v));
            float uv = math.dot(u, v);
            float uw = math.dot(u, w);
            float vw = math.dot(v, w);
            float denominator = uu * vv - uv * uv;
            t = denominator > 1e-15f ? math.saturate((uv * vw - vv * uw) / denominator) : 0f;
            float s = math.saturate((uv * t + vw) / vv);
            t = math.saturate((uv * s - uw) / uu);
            pointA = a + t * u;
            pointB = c + s * v;
        }
    }
}
