using System.Collections.Generic;
using Unity.Mathematics;
using UnityEngine;

[AddComponentMenu("Physics/Imitated Physics Collider")]
public sealed class ImitatedPhysicsCollider : MonoBehaviour
{
    public enum Shape { Sphere, Capsule, Plane }

    public Transform rootTransform;
    public Shape shapeType;
    [Min(0)] public float radius = 0.5f;
    [Min(0)] public float height = 2f;
    public Vector3 position;
    public Vector3 rotation;
    [Tooltip("Keep bones inside Sphere and Capsule colliders. This setting is ignored for Plane colliders.")]
    public bool insideBounds;
    public bool bonesAsSphere;
    [Tooltip("Also collides with Imitated Physics components that allow avatar collisions.")]
    public bool isAvatar;

    // Track enabled components so changing Is Avatar at runtime takes effect immediately.
    internal static readonly List<ImitatedPhysicsCollider> Active = new List<ImitatedPhysicsCollider>();

    private void OnEnable() => Active.Add(this);
    private void OnDisable() => Active.Remove(this);

    internal Transform Root => rootTransform ? rootTransform : transform;

    private bool sampled;
    private Matrix4x4 sampledMatrix, sampledInverse;
    private Vector3 sampledPosition, sampledRotation;
    private float sampledRadius, sampledHeight;
    private Geometry cached;

    internal Geometry Sample()
    {
        var root = Root;
        // Earlier chains and constraints can move this collider even within a frame.
        // Use exact equality, without consuming Transform.hasChanged.
        var matrix = root.localToWorldMatrix;
        var inverse = root.worldToLocalMatrix;
        if (sampled && sampledMatrix.Equals(matrix) && sampledInverse.Equals(inverse) &&
            sampledPosition.Equals(position) && sampledRotation.Equals(rotation) &&
            sampledRadius == radius && sampledHeight == height && cached.shape == shapeType &&
            cached.sphere == bonesAsSphere && cached.inside == (insideBounds && shapeType != Shape.Plane))
            return cached;

        sampledMatrix = matrix;
        sampledInverse = inverse;
        sampledPosition = position;
        sampledRotation = rotation;
        sampledRadius = radius;
        sampledHeight = height;
        sampled = true;
        var center = root.TransformPoint(position);
        var orientation = Quaternion.Euler(rotation);
        var axis = root.TransformVector(orientation * Vector3.up);
        var normal = inverse.transpose.MultiplyVector(orientation * Vector3.up).normalized;
        float scale = Mathf.Max(root.TransformVector(orientation * Vector3.right).magnitude,
            root.TransformVector(orientation * Vector3.forward).magnitude);
        if (shapeType == Shape.Sphere)
            scale = Mathf.Max(scale, axis.magnitude);
        float r = Mathf.Max(0f, radius * scale);
        var offset = shapeType == Shape.Capsule
            ? axis.normalized * Mathf.Max(0f, height * axis.magnitude * 0.5f - r)
            : Vector3.zero;
        return cached = new Geometry
        {
            a = (float3)(center - offset), b = (float3)(center + offset), normal = (float3)normal,
            radius = r, shape = shapeType, sphere = bonesAsSphere,
            inside = insideBounds && shapeType != Shape.Plane
        };
    }

    internal struct Geometry
    {
        public float3 a, b, normal;
        public float radius;
        public Shape shape;
        public bool sphere, inside;
    }
}

#if UNITY_EDITOR
internal static class ImitatedPhysicsColliderSceneDrawing
{
    [UnityEditor.InitializeOnLoadMethod]
    private static void Register()
    {
        UnityEditor.SceneView.duringSceneGui += DrawSelected;
        UnityEditor.Selection.selectionChanged += UnityEditor.SceneView.RepaintAll;
    }

    private static void DrawSelected(UnityEditor.SceneView view)
    {
        if (Event.current.type != EventType.Repaint)
            return;

        foreach (var obj in UnityEditor.Selection.gameObjects)
        {
            if (!obj.scene.IsValid() || !obj.scene.isLoaded)
                continue;
            foreach (var collider in obj.GetComponents<ImitatedPhysicsCollider>())
                Draw(collider.Sample());
        }
    }

    private static void Draw(ImitatedPhysicsCollider.Geometry geometry)
    {
        var color = geometry.inside ? Color.cyan : new Color(1f, 0.8f, 0.14f);
        var previousDepth = UnityEditor.Handles.zTest;
        try
        {
            // Selected outlines remain visible through the avatar mesh.
            UnityEditor.Handles.zTest = UnityEngine.Rendering.CompareFunction.Always;
            using (new UnityEditor.Handles.DrawingScope(color, Matrix4x4.identity))
            {
                var a = (Vector3)geometry.a;
                var b = (Vector3)geometry.b;
                var delta = b - a;
                if (geometry.shape == ImitatedPhysicsCollider.Shape.Plane)
                {
                    DrawPlane(a, (Vector3)geometry.normal);
                }
                else if (geometry.shape == ImitatedPhysicsCollider.Shape.Capsule && delta.sqrMagnitude > 1e-10f)
                {
                    DrawCapsule(a, b, delta.normalized, geometry.radius);
                }
                else
                {
                    UnityEditor.Handles.DrawWireDisc(a, Vector3.right, geometry.radius, 2f);
                    UnityEditor.Handles.DrawWireDisc(a, Vector3.up, geometry.radius, 2f);
                    UnityEditor.Handles.DrawWireDisc(a, Vector3.forward, geometry.radius, 2f);
                }
            }
        }
        finally
        {
            UnityEditor.Handles.zTest = previousDepth;
        }
    }

    private static void DrawCapsule(Vector3 a, Vector3 b, Vector3 axis, float radius)
    {
        var frame = Quaternion.FromToRotation(Vector3.up, axis);
        UnityEditor.Handles.DrawWireDisc(a, axis, radius, 2f);
        UnityEditor.Handles.DrawWireDisc(b, axis, radius, 2f);
        for (int i = 0; i < 2; i++)
        {
            var radial = frame * (i == 0 ? Vector3.right : Vector3.forward);
            var offset = radial * radius;
            var normal = Vector3.Cross(radial, axis);
            UnityEditor.Handles.DrawLine(a + offset, b + offset, 2f);
            UnityEditor.Handles.DrawLine(a - offset, b - offset, 2f);
            UnityEditor.Handles.DrawWireArc(a, -normal, radial, 180f, radius, 2f);
            UnityEditor.Handles.DrawWireArc(b, normal, radial, 180f, radius, 2f);
        }
    }

    private static void DrawPlane(Vector3 center, Vector3 normal)
    {
        if (normal.sqrMagnitude < 1e-10f)
            return;
        float size = UnityEditor.HandleUtility.GetHandleSize(center);
        var frame = Quaternion.FromToRotation(Vector3.up, normal);
        var x = frame * Vector3.right * size;
        var z = frame * Vector3.forward * size;
        UnityEditor.Handles.DrawLine(center - x - z, center + x - z, 2f);
        UnityEditor.Handles.DrawLine(center + x - z, center + x + z, 2f);
        UnityEditor.Handles.DrawLine(center + x + z, center - x + z, 2f);
        UnityEditor.Handles.DrawLine(center - x + z, center - x - z, 2f);
        var tip = center + normal * size;
        var arrowBase = tip - normal * (size * 0.22f);
        UnityEditor.Handles.DrawLine(center, tip, 2f);
        UnityEditor.Handles.DrawLine(tip, arrowBase + x * 0.12f, 2f);
        UnityEditor.Handles.DrawLine(tip, arrowBase - x * 0.12f, 2f);
    }
}
#endif
