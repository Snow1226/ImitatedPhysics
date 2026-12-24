using System.Collections.Generic;
#if UNITY_EDITOR
using UnityEditor;
#endif
using UnityEngine;

[DefaultExecutionOrder(11000)]
[AddComponentMenu("Physics/Imitated Contact")]
public sealed class ImitatedContact : MonoBehaviour
{
    public enum Role { Sender, Receiver }
    public enum Shape { Sphere, Capsule, Box }
    public enum ReceiverType { Constant, OnEnter, Proximity }
    [System.Flags]
    public enum AdvancedParameter
    {
        None = 0, SenderType = 1, SenderLocalPosition = 2, SenderLossyScale = 4,
        SenderVelocity = 8, PointSeparation = 16, ProximitySpeed = 32,
        CollisionTags = int.MinValue, All = -1
    }

    public Role role;
    public Transform rootTransform;
    public Shape shapeType;
    [Min(0)] public float radius = 0.1f;
    [Min(0)] public float height = 0.4f;
    public Vector3 size = Vector3.one * 0.2f;
    public Vector3 position, rotation;
    [Tooltip("Self/Other identity. Defaults to the Imitated Descriptor, then the hierarchy root.")]
    public Transform owner;
    public List<string> collisionTags = new List<string>();
    public bool allowSelf = true, allowOthers = true;
    public ReceiverType receiverType;
    public bool useFaceProximity;
    [Min(0)] public float minVelocity = 0.05f;
    [Tooltip("Only this Imitated Descriptor receives signals. If empty, use the nearest descriptor in the hierarchy.")]
    // Unity serializes component references, not interface fields. Keep the existing field name.
    public MonoBehaviour descriptor;
    public IImitatedContactOutput Descriptor => descriptor
        ? descriptor as IImitatedContactOutput : GetComponentInParent<IImitatedContactOutput>(true);

    // An interface reference alone does not observe Unity destroyed-object null semantics.
    private static bool Ready(IImitatedContactOutput sink) =>
        sink is MonoBehaviour component && component && component.isActiveAndEnabled && sink.IsInitialized;
    public string parameter;
    public AdvancedParameter advancedParameters;
    public float Value { get; private set; }
    public bool IsTouching { get; private set; }
    public ImitatedContact ClosestSender { get; private set; }

    private static readonly List<ImitatedContact> Active = new List<ImitatedContact>();
    private static readonly List<ImitatedContact> Senders = new List<ImitatedContact>();
    private static int lastFrame = -1;
    private readonly HashSet<ImitatedContact> previous = new HashSet<ImitatedContact>();
    private readonly HashSet<ImitatedContact> current = new HashSet<ImitatedContact>();
    private IImitatedContactOutput receiver;
    private Transform identity;
    private ContactVolume volume;
    private bool sampled;
    private Vector3 velocity;
    private float speed;

    private void OnEnable()
    {
        if (!Active.Contains(this)) Active.Add(this);
        sampled = false;
    }

    private void OnValidate() => bindingsDirty = true;

    private void OnDisable()
    {
        Active.Remove(this);
        foreach (var other in Active) other.previous.Remove(this);
        previous.Clear();
        current.Clear();
        Value = speed = 0;
        IsTouching = false;
        ClosestSender = null;
        ClearOutputs();
    }

    private void LateUpdate()
    {
        if (lastFrame == Time.frameCount) return;
        lastFrame = Time.frameCount;
        Evaluate(Time.deltaTime);
    }

    // Snapshot every transform once before matching any pairs. No Unity physics scene is required.
    private static void Evaluate(float dt)
    {
        Senders.Clear();
        foreach (var c in Active)
        {
            c.receiver = c.role == Role.Receiver || !c.owner ? c.Descriptor : null;
            if (c.role == Role.Sender) Senders.Add(c);
            var next = ContactVolume.Sample(c);
            c.velocity = c.sampled && dt > 0 ? (next.center - c.volume.center) / dt : Vector3.zero;
            c.volume = next;
            c.sampled = true;
            c.identity = c.owner ? c.owner : c.receiver is MonoBehaviour host && host ? host.transform : c.transform.root;
        }
        foreach (var c in Active)
        {
            if (c.role == Role.Receiver && Ready(c.receiver))
            {
                if (c.output != c.receiver || c.version != c.receiver.BindingVersion)
                {
                    c.previous.Clear();
                    c.Value = 0;
                }
                c.Receive(dt);
            }
            else if (c.output != null || c.IsTouching)
            {
                c.ClearOutputs();
                c.previous.Clear();
                c.current.Clear();
                c.Value = c.speed = 0;
                c.ClosestSender = null;
                c.IsTouching = false;
            }
        }
        Senders.Clear();
        signals.Clear();
        foreach (var c in Active)
            if (c.role == Role.Receiver) c.WriteOutputs();
        signals.Clear();
    }

    private bool Matches(ImitatedContact sender)
    {
        if (sender.identity == identity ? !allowSelf : !allowOthers) return false;
        int count = Mathf.Min(16, collisionTags.Count);
        for (int i = 0; i < count; i++)
        {
            var tag = collisionTags[i];
            if (!string.IsNullOrEmpty(tag) && sender.HasTag(tag)) return true;
        }
        return false;
    }

    private bool HasTag(string tag) => collisionTags.IndexOf(tag, 0, Mathf.Min(16, collisionTags.Count)) >= 0;

    private void Receive(float dt)
    {
        current.Clear();
        bool enter = false;
        float best = 0;
        ClosestSender = null;
        foreach (var s in Senders)
        {
            float range = volume.reach + s.volume.reach;
            if ((volume.center - s.volume.center).sqrMagnitude > range * range || !Matches(s)) continue;
            if (!volume.Hit(s.volume, useFaceProximity && receiverType == ReceiverType.Proximity, out float p)) continue;
            current.Add(s);
            if (!previous.Contains(s) && (s.velocity - velocity).sqrMagnitude >= minVelocity * minVelocity)
                enter = true;
            if (!ClosestSender || p > best)
            {
                ClosestSender = s;
                best = p;
            }
        }
        float old = Value;
        IsTouching = current.Count != 0;
        Value = receiverType == ReceiverType.Proximity ? best :
            (receiverType == ReceiverType.OnEnter ? enter : IsTouching) ? 1f : 0f;
        speed = dt > 0 && IsTouching ? (Value - old) / dt : 0;
        previous.Clear();
        foreach (var s in current) previous.Add(s);
        BindOutputs();
    }

    private IImitatedContactOutput output;
    private int version;
    private string boundName;
    private AdvancedParameter boundFlags;
    private ReceiverType boundMode;
    private bool bindingsDirty;
    private struct Binding
    {
        public AdvancedParameter field;
        public int axis;
        public string tag, name;
    }

    private readonly List<Binding> outputs = new List<Binding>();
    private static readonly Dictionary<(IImitatedContactOutput, string), float> signals = new Dictionary<(IImitatedContactOutput, string), float>();

    private void BindOutputs()
    {
        if (!bindingsDirty && output == receiver && version == receiver.BindingVersion && parameter == boundName &&
            receiverType == boundMode && advancedParameters == boundFlags) return;
        ClearOutputs();
        output = receiver;
        version = receiver.BindingVersion;
        boundName = parameter;
        boundMode = receiverType;
        boundFlags = advancedParameters;
        bindingsDirty = false;
        if (string.IsNullOrEmpty(parameter)) return;

        void Bind(AdvancedParameter field, string suffix, int axis = -1, string tag = null)
        {
            string name = parameter + suffix;
            if (!output.TryGetParameterType(name, out var type)) return;
            if (field == AdvancedParameter.None && receiverType != ReceiverType.Proximity)
            {
                if (type == AnimatorControllerParameterType.Trigger) return;
            }
            else
            {
                var expected = tag != null ? AnimatorControllerParameterType.Bool :
                    field == AdvancedParameter.SenderType ? AnimatorControllerParameterType.Int : AnimatorControllerParameterType.Float;
                if (type != expected) return;
            }
            outputs.Add(new Binding { field = field, name = name, axis = axis, tag = tag });
        }

        Bind(AdvancedParameter.None, "");
        if (receiverType != ReceiverType.Proximity || advancedParameters == 0) return;
        foreach (AdvancedParameter field in System.Enum.GetValues(typeof(AdvancedParameter)))
        {
            if (field == AdvancedParameter.All || (field & advancedParameters) == 0) continue;
            if (field == AdvancedParameter.CollisionTags)
            {
                for (int i = 0; i < Mathf.Min(16, collisionTags.Count); i++)
                    Bind(field, "_CollisionTag_" + collisionTags[i], -1, collisionTags[i]);
            }
            else if (field == AdvancedParameter.SenderVelocity || field == AdvancedParameter.SenderLocalPosition ||
                     field == AdvancedParameter.SenderLossyScale)
            {
                for (int i = 0; i < 3; i++) Bind(field, "_" + field + "XYZ"[i], i);
                if (field == AdvancedParameter.SenderVelocity) Bind(field, "_SenderVelocityMagnitude");
            }
            else Bind(field, "_" + field);
        }
    }

    private void ClearOutputs()
    {
        if (Ready(output) && output.BindingVersion == version)
            foreach (var binding in outputs)
                output.SetParameter(binding.name, binding.field == AdvancedParameter.PointSeparation ? -1 : 0);
        outputs.Clear();
        output = null;
        version = 0;
    }

    private void WriteOutputs()
    {
        if (outputs.Count == 0 || !Ready(output)) return;
        var s = ClosestSender;
        foreach (var p in outputs)
        {
            float value = 0;
            if (p.field == AdvancedParameter.None)
            {
                var key = (output, p.name);
                if (signals.TryGetValue(key, out float existing) && existing >= Value) continue;
                signals[key] = value = Value;
            }
            else if (p.field == AdvancedParameter.PointSeparation)
            {
                value = s ? volume.AxisDistance(s.volume) : -1;
                if (value >= 0 && value < 0.001f) value = 0;
            }
            else if (s)
            {
                switch (p.field)
                {
                    case AdvancedParameter.SenderType: value = identity == s.identity ? 1 : 2; break;
                    case AdvancedParameter.ProximitySpeed: value = Mathf.Abs(speed) < 0.001f ? 0 : speed; break;
                    case AdvancedParameter.CollisionTags: value = s.HasTag(p.tag) ? 1 : 0; break;
                    case AdvancedParameter.SenderLossyScale:
                        value = (s.rootTransform ? s.rootTransform : s.transform).lossyScale[p.axis]; break;
                    case AdvancedParameter.SenderVelocity:
                        var v = s.velocity - velocity;
                        value = p.axis < 0 ? v.magnitude : (Quaternion.Inverse(volume.rotation) * v)[p.axis]; break;
                    case AdvancedParameter.SenderLocalPosition:
                        value = (Quaternion.Inverse(volume.rotation) * (s.volume.center - volume.center))[p.axis]; break;
                }
            }
            output.SetParameter(p.name, value);
        }
    }

#if UNITY_EDITOR
    private void OnDrawGizmosSelected()
    {
        if (!enabled) return;
        var v = ContactVolume.Sample(this);
        var color = IsTouching ? Color.green : role == Role.Sender ?
            new Color(1f, 0.43f, 0.27f) : new Color(0.18f, 0.78f, 1f);
        var depth = Handles.zTest;
        try
        {
            Handles.zTest = UnityEngine.Rendering.CompareFunction.Always;
            using (new Handles.DrawingScope(color, Matrix4x4.TRS(v.center, v.rotation, Vector3.one)))
            {
                if (v.box)
                {
                    Handles.DrawWireCube(Vector3.zero, v.half * 2);
                    if (role == Role.Receiver && receiverType == ReceiverType.Proximity && useFaceProximity)
                    {
                        var face = Vector3.forward * v.half.z;
                        Handles.DrawWireCube(face, new Vector3(v.half.x * 2, v.half.y * 2, 0));
                        Handles.ArrowHandleCap(0, face, Quaternion.identity, v.reach * 0.5f, EventType.Repaint);
                    }
                }
                else
                {
                    var top = Vector3.up * v.axis.magnitude;
                    Handles.DrawWireDisc(top, Vector3.up, v.radius);
                    if (top.sqrMagnitude > 0) Handles.DrawWireDisc(-top, Vector3.up, v.radius);
                    for (int i = 0; i < 2; i++)
                    {
                        var radial = i == 0 ? Vector3.right : Vector3.forward;
                        var normal = Vector3.Cross(radial, Vector3.up);
                        Handles.DrawWireArc(top, normal, radial, 180, v.radius);
                        Handles.DrawWireArc(-top, -normal, radial, 180, v.radius);
                        var edge = radial * v.radius;
                        Handles.DrawLine(top + edge, -top + edge);
                        Handles.DrawLine(top - edge, -top - edge);
                    }
                }
            }
            if (ClosestSender && IsTouching)
                using (new Handles.DrawingScope(color)) Handles.DrawDottedLine(v.center, ClosestSender.volume.center, 4);
        }
        finally { Handles.zTest = depth; }
    }
#endif
}
