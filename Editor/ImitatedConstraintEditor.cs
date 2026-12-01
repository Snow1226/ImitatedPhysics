using UnityEditor;
using UnityEditorInternal;
using UnityEngine;
using UnityEngine.Animations;

[CustomEditor(typeof(ImitatedConstraint))]
[CanEditMultipleObjects]
public sealed class ImitatedConstraintEditor : Editor
{
    private SerializedProperty kind;
    private SerializedProperty sources;
    private ReorderableList sourceList;
    private bool showSources = true;
    private bool showSettings = true;
    private bool showAdvanced;

    private void OnEnable()
    {
        kind = serializedObject.FindProperty("kind");
        sources = serializedObject.FindProperty("sources");
        if (serializedObject.isEditingMultipleObjects)
            return;

        sourceList = new ReorderableList(serializedObject, sources, true, true, true, true)
        {
            drawHeaderCallback = rect => EditorGUI.LabelField(rect, "Source Transforms"),
            drawElementCallback = DrawSource,
            elementHeightCallback = SourceHeight,
            onAddCallback = list =>
            {
                int index = sources.arraySize++;
                var item = sources.GetArrayElementAtIndex(index);
                item.FindPropertyRelative("transform").objectReferenceValue = null;
                item.FindPropertyRelative("weight").floatValue = 1f;
                item.FindPropertyRelative("positionOffset").vector3Value = Vector3.zero;
                item.FindPropertyRelative("rotationOffset").vector3Value = Vector3.zero;
                list.index = index;
            }
        };
    }

    public override void OnInspectorGUI()
    {
        serializedObject.Update();

        EditorGUILayout.PropertyField(kind, new GUIContent("Constraint Type"));
        Field("active", "Is Active");
        Field("globalWeight", "Weight");

        if (Is(ImitatedConstraint.Kind.Aim) || Is(ImitatedConstraint.Kind.LookAt))
            DrawAlignment();

        Space();
        showSources = EditorGUILayout.Foldout(showSources, "Sources", true, EditorStyles.foldoutHeader);
        if (showSources)
        {
            if (sourceList != null)
                sourceList.DoLayoutList();
            else
                EditorGUILayout.PropertyField(sources, new GUIContent("Source Transforms"), true);
        }

        Space();
        showSettings = EditorGUILayout.Foldout(showSettings, "Constraint Settings", true, EditorStyles.foldoutHeader);
        if (showSettings)
        {
            Field("lockSettings", "Lock");
            if (kind.hasMultipleDifferentValues)
                EditorGUILayout.HelpBox("Select constraints of the same type to edit axis and rest settings together.", MessageType.Info);
            else
                DrawSettings();
        }

        Space();
        showAdvanced = EditorGUILayout.Foldout(showAdvanced, "Advanced", true, EditorStyles.foldoutHeader);
        if (showAdvanced)
        {
            Field("target", "Target Transform");
            Field("executionOrder", "Execution Order");
            Field("smoothingFactor", "Smoothing Factor");
            Field("solveInLocalSpace", "Solve In Local Space");
            var freeze = Field("freezeToWorld", "Freeze To World");
            if (freeze.boolValue || freeze.hasMultipleDifferentValues)
                Field("rebakeOffsetsWhenUnfrozen", "Rebake Offsets When Unfrozen");
        }

        serializedObject.ApplyModifiedProperties();
    }

    private void DrawAlignment()
    {
        Space();
        EditorGUILayout.LabelField("Alignment", EditorStyles.boldLabel);
        if (Is(ImitatedConstraint.Kind.LookAt))
        {
            var useUp = Field("useUpObject", "Use Up Object");
            if (useUp.boolValue || useUp.hasMultipleDifferentValues)
                Field("worldUpObject", "World Up Object");
            if (!useUp.boolValue || useUp.hasMultipleDifferentValues)
                Field("roll", "Roll");
            return;
        }

        Field("aimAxis", "Aim Vector");
        Field("upAxis", "Up Vector");
        var up = Field("worldUpType", "World Up Type");
        var mode = (AimConstraint.WorldUpType)up.intValue;
        if (up.hasMultipleDifferentValues || mode == AimConstraint.WorldUpType.ObjectUp ||
            mode == AimConstraint.WorldUpType.ObjectRotationUp)
            Field("worldUpObject", "World Up Object");
        if (up.hasMultipleDifferentValues || mode == AimConstraint.WorldUpType.Vector ||
            mode == AimConstraint.WorldUpType.ObjectRotationUp)
            Field("worldUpVector", "World Up Vector");
    }

    private void DrawSettings()
    {
        bool parent = Is(ImitatedConstraint.Kind.Parent);
        if (parent || Is(ImitatedConstraint.Kind.Position))
        {
            Field("positionAtRest", "Position At Rest");
            if (!parent)
                Field("positionOffset", "Position Offset");
            AxisField("positionAxes", "Position Axes");
        }
        if (parent || Is(ImitatedConstraint.Kind.Rotation) || Is(ImitatedConstraint.Kind.Aim) ||
            Is(ImitatedConstraint.Kind.LookAt))
        {
            Field("rotationAtRest", "Rotation At Rest");
            if (!parent)
                Field("rotationOffset", "Rotation Offset");
            AxisField("rotationAxes", "Rotation Axes");
        }
        if (Is(ImitatedConstraint.Kind.Scale))
        {
            Field("scaleAtRest", "Scale At Rest");
            Field("scaleOffset", "Scale Offset");
            AxisField("scaleAxes", "Scale Axes");
        }
    }

    private void AxisField(string name, string label)
    {
        var property = serializedObject.FindProperty(name);
        if (serializedObject.isEditingMultipleObjects)
        {
            EditorGUILayout.PropertyField(property, new GUIContent(label));
            return;
        }

        var content = new GUIContent(label);
        var row = EditorGUILayout.GetControlRect();
        EditorGUI.BeginProperty(row, content, property);
        var area = EditorGUI.PrefixLabel(row, content);
        float width = area.width / 3f;
        var axes = (Axis)property.intValue;
        axes = DrawAxis(new Rect(area.x, area.y, width, area.height), axes, Axis.X, "X");
        axes = DrawAxis(new Rect(area.x + width, area.y, width, area.height), axes, Axis.Y, "Y");
        axes = DrawAxis(new Rect(area.x + 2f * width, area.y, width, area.height), axes, Axis.Z, "Z");
        if (property.intValue != (int)axes)
            property.intValue = (int)axes;
        EditorGUI.EndProperty();
    }

    private static Axis DrawAxis(Rect rect, Axis axes, Axis flag, string label)
        => EditorGUI.ToggleLeft(rect, label, (axes & flag) != 0) ? axes | flag : axes & ~flag;

    private void DrawSource(Rect rect, int index, bool isActive, bool isFocused)
    {
        var item = sources.GetArrayElementAtIndex(index);
        var row = new Rect(rect.x, rect.y + 3f, rect.width, EditorGUIUtility.singleLineHeight);
        float weightWidth = Mathf.Min(86f, row.width * 0.33f);
        var sourceRect = new Rect(row.x, row.y, row.width - weightWidth - 8f, row.height);
        var weightRect = new Rect(sourceRect.xMax + 8f, row.y, weightWidth, row.height);
        EditorGUI.PropertyField(sourceRect, item.FindPropertyRelative("transform"), GUIContent.none);
        float oldLabelWidth = EditorGUIUtility.labelWidth;
        EditorGUIUtility.labelWidth = 42f;
        try
        {
            EditorGUI.PropertyField(weightRect, item.FindPropertyRelative("weight"), new GUIContent("Weight"));
        }
        finally
        {
            EditorGUIUtility.labelWidth = oldLabelWidth;
        }

        if (!Is(ImitatedConstraint.Kind.Parent))
            return;

        row.y += RowHeight;
        DrawSourceOffset(ref row, item.FindPropertyRelative("positionOffset"), "Position Offset");
        DrawSourceOffset(ref row, item.FindPropertyRelative("rotationOffset"), "Rotation Offset");
    }

    private float SourceHeight(int index)
    {
        float height = RowHeight + 6f;
        if (!Is(ImitatedConstraint.Kind.Parent))
            return height;

        var item = sources.GetArrayElementAtIndex(index);
        return height + OffsetHeight(item.FindPropertyRelative("positionOffset")) +
            OffsetHeight(item.FindPropertyRelative("rotationOffset"));
    }

    private static float OffsetHeight(SerializedProperty property)
        => EditorGUI.GetPropertyHeight(property) + EditorGUIUtility.standardVerticalSpacing;

    private static void DrawSourceOffset(ref Rect row, SerializedProperty property, string label)
    {
        row.height = EditorGUI.GetPropertyHeight(property);
        EditorGUI.PropertyField(row, property, new GUIContent(label));
        row.y += OffsetHeight(property);
    }

    private SerializedProperty Field(string name, string label)
    {
        var property = serializedObject.FindProperty(name);
        EditorGUILayout.PropertyField(property, new GUIContent(label));
        return property;
    }

    private bool Is(ImitatedConstraint.Kind value)
        => !kind.hasMultipleDifferentValues && kind.intValue == (int)value;

    private static float RowHeight => EditorGUIUtility.singleLineHeight + EditorGUIUtility.standardVerticalSpacing;

    private static void Space() => EditorGUILayout.Space(4f);
}
