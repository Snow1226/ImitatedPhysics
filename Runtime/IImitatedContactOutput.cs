using UnityEngine;

// Implemented by an optional MonoBehaviour on the avatar, never by a plain Animator.
public interface IImitatedContactOutput
{
    bool IsInitialized { get; }
    int BindingVersion { get; }
    bool TryGetParameterType(string key, out AnimatorControllerParameterType type);
    bool SetParameter(string key, float value);
}
