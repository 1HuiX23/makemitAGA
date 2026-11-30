using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Model;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal static partial class RightThighTracking
    {
        internal static bool Same(Vector3 a, Vector3 b) => PelvisParentFrame.V(a) && PelvisParentFrame.V(b) &&
            (a - b).magnitude <= .0001f * (1f + Mathf.Max(a.magnitude, b.magnitude));
    }
}
