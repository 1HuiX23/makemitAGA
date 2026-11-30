using System.Globalization;
using MakemitAGA.ActiveRagdollLab.Model;
using MakemitAGA.ActiveRagdollLab.Runtime;
using UnityEngine;
using static MakemitAGA.ActiveRagdollLab.Physics.LandingPreparationMath;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // Evaluate a copy of the original Knee R/W/A, after the ordinary command is committed.
    // No planner state is advanced. The physical copy preserves BOTH the actual knee position and ankle gap.
    internal static partial class SwingKneeCandidate
    {
        internal enum HipPlacement : byte { Missing, Unsupported, ReceiverReference, SettledParent }

        internal static bool OrdinaryHip(in HipNormalReferenceState h, PhysicsStepContext step, bool handoff) =>
            h.Matches(step) && h.Selected && h.Applied && h.ReceiverParentReference && !h.SampleAgePrediction &&
            h.PredictionSeconds == 0f && !handoff;

        internal static HipPlacement EarlyHip(in HipGoalPathEvidence path, in HipNormalReferenceState h,
            PhysicsStepContext step, SourceStepContext source, int local, int modes, bool handoff)
        {
            if (!path.Valid || !path.Step.Matches(step) || !path.Source.Matches(source) || path.Fixed != local ||
                path.Modes != modes || !h.Matches(step) || path.NormalApplied != h.Applied) return HipPlacement.Missing;
            if (OrdinaryHip(h,step,handoff)) return HipPlacement.ReceiverReference;
            if (h.Selected && !h.Applied && !h.ReceiverParentReference && !h.SampleAgePrediction &&
                h.PredictionSeconds == 0f && h.Reason == "PROTECTED_BYPASS") return HipPlacement.SettledParent;
            return HipPlacement.Unsupported;
        }

        static partial void MeasureArchivedRoom(ref Result result, in KneeReferenceState k, in Lane lane, float dt)
        {
            result.BaselineW = k.W.magnitude;
            result.BaselineA = k.A.magnitude;
            result.AxialGap = Mathf.Abs(Vector3.Dot(FootRelativeReference.Log(k.InputR * Quaternion.Inverse(k.R)), lane.Direction)) * Mathf.Rad2Deg;
            result.HasDirection = lane.Direction.sqrMagnitude > .5f;
            if (result.HasDirection)
            {
                result.SpeedRoom = (float)GroundReferenceStepBudget.PositiveBallExit(k.W, lane.Direction, result.LimitW);
                result.AccelerationRoom = (float)GroundReferenceStepBudget.PositiveBallExit(k.W-k.PreviousW, lane.Direction, k.MaxA*dt);
            }
        }

        [System.Runtime.InteropServices.StructLayout(System.Runtime.InteropServices.LayoutKind.Auto)]
        internal partial struct Result
        {
            internal float AxialGap, BaselineW, BaselineA, SpeedRoom, AccelerationRoom;
            internal bool HasDirection;
            internal string HipBasis, HipReason, KneeFeedforward;
            internal int HipModes, RecoveryBits;
            internal bool Handoff;
            internal string EarlyDetail() => Detail() + "/hipBasis=" + (HipBasis ?? "NA") + "/hipNormal=" + (HipReason ?? "NA") +
                "/hipModes-recoveryBits-handoff=" + HipModes + "|" + RecoveryBits + "|" + Handoff + "/kneeFF=" + (KneeFeedforward ?? "NA") +
                "/guard=" + (Gate ?? "None") + "/baselineW-limitW-baselineA-limitA-axialGapDeg-roomRadPerSec=" +
                (LaneMeasured ? N(BaselineW) + "|" + N(LimitW) + "|" + N(BaselineA) + "|" + N(LimitA) + "|" + N(AxialGap) + "|" + N(Room) : "NA") +
                "/deltaWRoom(speed-accel)=" + (HasDirection ? N(SpeedRoom) + "|" + N(AccelerationRoom) : "NA");
        }
    }
}
