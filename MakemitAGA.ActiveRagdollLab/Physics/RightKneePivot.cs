using MakemitAGA.ActiveRagdollLab.Model;
using UnityEngine;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // PRE_N pose substitution. A positive part lowers the actual knee relative to its selected goal.
    // A substitution has no command owner. PhysX, controller budgets and future contacts are not simulated.
    internal static partial class RightKneePivot
    {
        internal enum Capture : byte { Disabled, OutsideSwing, MissingAnchors, GeometryMismatch, Ready, Fault }
        private const float ClosureTolerance = .00001f;

        // Shared pose geometry for the issued shoe and linked leg forecasts, on one PRE and support.
        internal struct Frame
        {
            internal Capture State;
            internal float Dt, ReferenceHipY, ParentHipY, GoalKneeY, RawAnkleY, Box;
            internal Vector3 UpperHip, UpperKnee, LowerKnee, LowerAnkle, FootAnkle;
            internal Quaternion UpperR, GoalR, FootR;
            internal Vector3 Center, Half, FloorCenter, FloorHalf;
        }
        internal static bool Near(float a, float b) => PelvisParentFrame.F(a) && PelvisParentFrame.F(b) && Mathf.Abs(a - b) <= ClosureTolerance;
    }
}
