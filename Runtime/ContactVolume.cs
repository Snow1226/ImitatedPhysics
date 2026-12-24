using UnityEngine;

// World-space geometry shared by the solver and scene handles. Spheres are zero-length capsules.
internal struct ContactVolume
{
    public Vector3 center, axis, half, right, up, forward;
    public Quaternion rotation;
    public float radius, reach;
    public bool box;

    public static ContactVolume Sample(ImitatedContact c)
    {
        var t = c.rootTransform ? c.rootTransform : c.transform;
        var local = Quaternion.Euler(c.rotation);
        var q = t.rotation * local;
        var scale = new Vector3(t.TransformVector(local * Vector3.right).magnitude,
            t.TransformVector(local * Vector3.up).magnitude, t.TransformVector(local * Vector3.forward).magnitude);
        var v = new ContactVolume
        {
            center = t.TransformPoint(c.position), rotation = q, right = q * Vector3.right,
            up = q * Vector3.up, forward = q * Vector3.forward, box = c.shapeType == ImitatedContact.Shape.Box
        };
        if (v.box)
        {
            v.half = Vector3.Min(Vector3.one * 3f, Vector3.Max(Vector3.zero, Vector3.Scale(c.size, scale) * 0.5f));
            v.reach = v.half.magnitude;
        }
        else
        {
            bool capsule = c.shapeType == ImitatedContact.Shape.Capsule;
            float radial = Mathf.Max(scale.x, scale.z);
            v.radius = Mathf.Clamp(c.radius * (capsule ? radial : Mathf.Max(radial, scale.y)), 0f, 3f);
            v.reach = capsule ? Mathf.Clamp(c.height * scale.y * 0.5f, v.radius, 3f) : v.radius;
            v.axis = v.up * (v.reach - v.radius);
        }
        return v;
    }

    private static Vector3 Clamp(Vector3 p, Vector3 h) => Vector3.Min(Vector3.Max(p, -h), h);

    // Closest inner points on two finite axes, including parallel and point segments.
    public float AxisDistance(in ContactVolume b)
    {
        var d = center - b.center;
        float aa = axis.sqrMagnitude, bb = b.axis.sqrMagnitude;
        float ab = Vector3.Dot(axis, b.axis), ad = Vector3.Dot(axis, d), bd = Vector3.Dot(b.axis, d);
        float det = aa * bb - ab * ab;
        float s = det > aa * bb * 1e-6f ? Mathf.Clamp((ab * bd - ad * bb) / det, -1, 1) : 0;
        float t = bb > 0 ? Mathf.Clamp((bd + ab * s) / bb, -1, 1) : 0;
        s = aa > 0 ? Mathf.Clamp((ab * t - ad) / aa, -1, 1) : 0;
        return (d + axis * s - b.axis * t).magnitude;
    }

    private float BoxAxisDistance(in ContactVolume other)
    {
        var inv = Quaternion.Inverse(rotation);
        var p = inv * (other.center - center);
        var d = inv * other.axis;
        if (d.sqrMagnitude == 0) return (p - Clamp(p, half)).magnitude;
        // Squared distance to an AABB is convex along the segment. Bisect its derivative.
        float lo = -1, hi = 1;
        for (int i = 0; i < 21; i++)
        {
            float mid = (lo + hi) * 0.5f;
            var point = p + d * mid;
            var delta = point - Clamp(point, half);
            if (delta.sqrMagnitude == 0) return 0;
            if (Vector3.Dot(delta, d) < 0) lo = mid;
            else hi = mid;
        }
        var end = p + d * ((lo + hi) * 0.5f);
        return (end - Clamp(end, half)).magnitude;
    }

    private Vector3 Basis(int i) => i == 0 ? right : i == 1 ? up : forward;

    private float Extent(Vector3 n) => half.x * Mathf.Abs(Vector3.Dot(n, right))
        + half.y * Mathf.Abs(Vector3.Dot(n, up)) + half.z * Mathf.Abs(Vector3.Dot(n, forward));

    private bool Separate(in ContactVolume b, Vector3 n) =>
        Mathf.Abs(Vector3.Dot(center - b.center, n)) > Extent(n) + b.Extent(n) + 1e-6f;

    private bool BoxesOverlap(in ContactVolume b)
    {
        for (int i = 0; i < 3; i++)
        {
            var n = Basis(i);
            if (Separate(b, n) || Separate(b, b.Basis(i))) return false;
            for (int j = 0; j < 3; j++)
                if (Separate(b, Vector3.Cross(n, b.Basis(j)))) return false;
        }
        return true;
    }

    private Vector3 Closest(Vector3 p)
    {
        if (box) return center + rotation * Clamp(Quaternion.Inverse(rotation) * (p - center), half);
        float t = axis.sqrMagnitude > 0 ? Mathf.Clamp(Vector3.Dot(p - center, axis) / axis.sqrMagnitude, -1, 1) : 0;
        var a = center + axis * t;
        return a + Vector3.ClampMagnitude(p - a, radius);
    }

    private bool BoxHits(in ContactVolume sender) =>
        sender.box ? BoxesOverlap(sender) : BoxAxisDistance(sender) <= sender.radius + 1e-6f;

    public bool Hit(in ContactVolume sender, bool face, out float proximity)
    {
        proximity = 0;
        float range = reach + sender.reach;
        if ((center - sender.center).sqrMagnitude > range * range) return false;
        if (!box)
        {
            float gap = sender.box ? sender.BoxAxisDistance(this) : AxisDistance(sender) - sender.radius;
            if (gap > radius + 1e-6f) return false;
            proximity = radius > 0 ? Mathf.Clamp01(1 - gap / radius) : 1;
            return true;
        }
        if (!BoxHits(sender)) return false;
        if (face)
        {
            // Find the highest intersecting slice measured from the negative Z face.
            float lo = 0, hi = 1;
            var slice = this;
            for (int i = 0; i < 14; i++)
            {
                float mid = (lo + hi) * 0.5f;
                slice.center = center + forward * (half.z * mid);
                slice.half.z = half.z * (1 - mid);
                if (slice.BoxHits(sender)) lo = mid;
                else hi = mid;
            }
            proximity = hi == 1 ? 1 : lo;
        }
        else
        {
            var d = Quaternion.Inverse(rotation) * (sender.Closest(center) - center);
            float farthest = 0;
            for (int i = 0; i < 3; i++)
                farthest = Mathf.Max(farthest, Mathf.Abs(d[i]) / Mathf.Max(1e-6f, half[i]));
            proximity = Mathf.Clamp01(1 - farthest);
        }
        return true;
    }
}
