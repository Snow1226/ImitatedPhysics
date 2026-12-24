using UnityEditor;
using UnityEngine;

[CustomEditor(typeof(ImitatedContact)), CanEditMultipleObjects]
internal sealed class ImitatedContactEditor : Editor
{
    private SerializedProperty Field(string name) => serializedObject.FindProperty(name);
    private void Draw(string name) => EditorGUILayout.PropertyField(Field(name), true);

    public override bool RequiresConstantRepaint() => Application.isPlaying;

    public override void OnInspectorGUI()
    {
        serializedObject.Update();
        Draw("role");
        Draw("rootTransform");
        EditorGUILayout.Space();
        EditorGUILayout.LabelField("Shape", EditorStyles.boldLabel);
        Draw("shapeType");
        var shape = (ImitatedContact.Shape)Field("shapeType").enumValueIndex;
        if (shape == ImitatedContact.Shape.Box) Draw("size");
        else
        {
            Draw("radius");
            if (shape == ImitatedContact.Shape.Capsule) Draw("height");
        }
        Draw("position");
        Draw("rotation");
        EditorGUILayout.Space();
        EditorGUILayout.LabelField("Filtering", EditorStyles.boldLabel);
        Draw("owner");
        bool receiver = Field("role").enumValueIndex == (int)ImitatedContact.Role.Receiver;
        if (receiver)
        {
            Draw("allowSelf");
            Draw("allowOthers");
        }
        Draw("collisionTags");
        if (Field("collisionTags").arraySize == 0)
            EditorGUILayout.HelpBox("Add at least one matching, case-sensitive tag to both contacts.", MessageType.Info);
        if (Field("collisionTags").arraySize > 16)
            EditorGUILayout.HelpBox("Only the first 16 tags are used.", MessageType.Warning);
        if (receiver)
        {
            EditorGUILayout.Space();
            EditorGUILayout.LabelField("Receiver", EditorStyles.boldLabel);
            Draw("receiverType");
            var mode = (ImitatedContact.ReceiverType)Field("receiverType").enumValueIndex;
            if (mode == ImitatedContact.ReceiverType.OnEnter) Draw("minVelocity");
            if (mode == ImitatedContact.ReceiverType.Proximity && shape == ImitatedContact.Shape.Box)
                Draw("useFaceProximity");
            var reference = Field("descriptor");
            EditorGUI.BeginChangeCheck();
            Draw("descriptor");
            if (EditorGUI.EndChangeCheck() && reference.objectReferenceValue is MonoBehaviour selected &&
                !(selected is IImitatedContactOutput))
                reference.objectReferenceValue = selected.GetComponent<IImitatedContactOutput>() as MonoBehaviour;
            Draw("parameter");
            if (mode == ImitatedContact.ReceiverType.Proximity) Draw("advancedParameters");
        }
        serializedObject.ApplyModifiedProperties();
        if (!receiver || targets.Length != 1) return;
        var c = (ImitatedContact)target;
        var targetDescriptor = c.Descriptor;
        var host = targetDescriptor as MonoBehaviour;
        if (!host || !host.isActiveAndEnabled)
            EditorGUILayout.HelpBox("Receiver inactive. Assign or enable an Imitated Descriptor on this avatar.", MessageType.Info);
        else
        {
            EditorGUILayout.LabelField("Output", host.name);
            if (!targetDescriptor.TryGetParameterType(c.parameter, out var type) ||
                type == AnimatorControllerParameterType.Trigger ||
                (c.receiverType == ImitatedContact.ReceiverType.Proximity && type != AnimatorControllerParameterType.Float))
                EditorGUILayout.HelpBox("Select an FX or expression parameter. Proximity requires a Float.", MessageType.Warning);
        }
        if (Application.isPlaying)
        {
            EditorGUI.ProgressBar(EditorGUILayout.GetControlRect(), c.Value, c.Value.ToString("0.000"));
            EditorGUILayout.LabelField("Contact", c.ClosestSender ? c.ClosestSender.name : "None");
        }
    }
}
