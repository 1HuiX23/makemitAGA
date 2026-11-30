using MakemitAGA.ActiveRagdollLab.Model;
using UnityEngine;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // A single PRE_N geometry and ankle forecast for all three orientation models.
    // Complete controller receipts own torque. Constraint impulses are observed only at PRE_N+1.
    internal static partial class RightFootTorqueForecast
    {
        internal enum Status : byte { MissingController, Predicted, MissingLeg, BodyMismatch, Geometry, InvalidMotion, Fault }
        internal struct Lane
        {
            internal Quaternion R;
            internal Vector3 W;
            internal float Box;
            internal bool Inside;
        }
        internal struct Result
        {
            internal Status State;
            internal Vector3 PredictedFoot;
            internal float LowerY;
            internal Lane Coast, Free, Issued;
            internal BodyMotion Motion;
        }
        private static Lane Project(in RightKneePivot.Frame p, Vector3 ankle, Vector3 w, float maxW)
        {
            var limited = Vector3.ClampMagnitude(w, maxW);
            var r = FootRelativeReference.Advance(p.FootR, limited, p.Dt);
            return new Lane { W = limited, R = r, Box = Clearance(p, ankle, r),
                Inside = FootBoxGeometry.Inside(ankle, r, p.Center, p.Half, p.FloorCenter, p.FloorHalf) };
        }
        internal static Result Predict(in RightKneePivot.Frame p, Vector3 lower, Vector3 foot, in BodyMotion m)
        {
            if (!ValidGeometry(p) || !PelvisParentFrame.V(lower) || !PelvisParentFrame.V(foot))
                return new Result { State = Status.Geometry };
            if (!TryIssuedVelocity(m, p.Dt, out float damping, out var issuedW))
                return new Result { State = Status.InvalidMotion };
            var r = new Result { State = Status.Predicted, LowerY = lower.y, PredictedFoot = foot,
                Motion = m,
                Coast = Project(p, foot, m.W, m.MaxW), Free = Project(p, foot, m.W * damping, m.MaxW),
                Issued = Project(p, foot, issuedW, m.MaxW) };
            if (!PelvisParentFrame.F(r.Coast.Box) || !PelvisParentFrame.F(r.Free.Box) || !PelvisParentFrame.F(r.Issued.Box))
                return new Result { State = Status.Geometry };
            return r;
        }
    }
}
