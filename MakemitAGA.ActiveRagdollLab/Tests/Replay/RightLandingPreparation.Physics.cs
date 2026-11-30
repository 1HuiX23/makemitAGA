using System;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Model;
using Drive = MakemitAGA.ActiveRagdollLab.Physics.FootAnkleSourceDrivenRelativePdIsolation;
using Angular = MakemitAGA.ActiveRagdollLab.Physics.RightFootTorqueForecast;
using Forecast = MakemitAGA.ActiveRagdollLab.Physics.RightFootLandingForecast;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class RightLandingPreparation
    {
        internal const float GapLimit = FootContactGeometryLimits.RecoveryMaxAnchorGapMeters;
        private const float TargetSole = -FootContactGeometryLimits.OrdinaryPenetrationMeters + LandingFootTraction.LandingMargin;

        internal struct Body
        {
            internal Forecast.Pose Pose;
            internal Forecast.Motion Motion;
            internal Quaternion LowerR, LowerPrincipal;
            internal Vector3 LowerCom, LowerPointVelocity, LowerW, LowerInertia;
            internal float LowerMass, LowerMaxW, LowerDrag;
            internal bool Measured => Forecast.Valid(Pose) && Angular.ValidRotation(LowerR) && PelvisParentFrame.V(LowerCom);
            internal bool DriveValid => HipPointPairMobility.ValidBody(LowerMass, LowerInertia, LowerPrincipal) &&
                PelvisParentFrame.V(LowerPointVelocity) && PelvisParentFrame.V(LowerW) &&
                float.IsFinite(LowerMaxW) && LowerMaxW > 0f && float.IsFinite(LowerDrag) && LowerDrag >= 0f &&
                float.IsFinite(Motion.LinearDrag) && Motion.LinearDrag >= 0f && PelvisParentFrame.V(Motion.AppliedLinearA) &&
                RightThighTracking.Same(Pose.W, Motion.Angular.W);
        }

        // World-space differences from a zero-extra-command forecast. The next measured
        // pose supplies the common solver/translation residual. Only the two angular
        // differences propagate. The measured future pose never selects an earlier torque.
        internal struct Offset
        {
            internal Quaternion Foot, Lower;
            internal Vector3 FootW, LowerW;
            internal bool Changed;
            internal static Offset Zero => new Offset { Foot = Quaternion.identity, Lower = Quaternion.identity };
        }

        internal struct Placement
        {
            internal float Sole, Gap;
            internal bool Inside;
        }
        internal struct Advance
        {
            internal Quaternion Foot, Lower;
            internal Vector3 FootW, LowerW;
            internal Placement At;
        }
        internal enum Choice { NoRisk, AnkleGap, Budget, NoSafeGain, Applied, BudgetExceeded, Invalid }
        internal struct Prediction
        {
            internal Advance Native, Trial;
            internal Offset Next;
            internal Vector3 AddedTorque;
            internal float NetTorque, RelativeAcceleration;
            internal Choice Reason;
        }
        private static Placement Place(in RightKneePivot.Frame box, Vector3 foot, Vector3 lower, Quaternion rotation)
        {
            return new Placement { Sole = Angular.Clearance(box, foot, rotation), Gap = (foot - lower).magnitude,
                Inside = FootBoxGeometry.Inside(foot, rotation, box.Center, box.Half, box.FloorCenter, box.FloorHalf) };
        }
        internal static Placement Read(in Body b, in Offset offset)
        {
            var p = b.Pose;
            return Place(p.Box, p.Com + offset.Foot * (p.Box.FootAnkle - p.Com),
                b.LowerCom + offset.Lower * (p.Box.LowerAnkle - b.LowerCom), offset.Foot * p.Box.FootR);
        }

        // No lower-leg command ledger covers every hip/knee/constraint torque. The
        // nominal lower anchor uses its observed point velocity. The candidate adds the
        // change from the equal and opposite ankle torque about the lower's measured COM.
        private static bool Project(in Body b, in Offset offset, Vector3 extra, out Advance result)
        {
            result = default;
            var p = b.Pose;
            float dt = p.Box.Dt;
            var motion = b.Motion.Angular;
            motion.W += offset.FootW;
            motion.WorldPrincipal = offset.Foot * motion.WorldPrincipal;
            motion.Drive += extra;
            if (!Angular.TryIssuedVelocity(motion, dt, out _, out var footW)) return false;
            var lowerAlpha = HipPointPairMobility.InverseTensor(b.LowerInertia, offset.Lower * b.LowerPrincipal, -extra);
            float lowerDamping = Mathf.Max(0f, 1f - b.LowerDrag * dt);
            result.LowerW = Vector3.ClampMagnitude((b.LowerW + offset.LowerW + lowerAlpha * dt) * lowerDamping, b.LowerMaxW);
            result.FootW = Vector3.ClampMagnitude(footW, motion.MaxW);
            result.Foot = FootRelativeReference.Advance(offset.Foot * p.Box.FootR, result.FootW, dt);
            result.Lower = FootRelativeReference.Advance(offset.Lower * b.LowerR, result.LowerW, dt);
            var nativeLower = FootRelativeReference.Advance(b.LowerR, Vector3.ClampMagnitude(b.LowerW * lowerDamping, b.LowerMaxW), dt);
            var lowerLever = Quaternion.Inverse(b.LowerR) * (p.Box.LowerAnkle - b.LowerCom);
            var lower = p.Box.LowerAnkle + b.LowerPointVelocity * dt + (result.Lower * lowerLever - nativeLower * lowerLever);
            var com = p.Com + (p.Velocity + b.Motion.AppliedLinearA * dt) * (Mathf.Max(0f, 1f - b.Motion.LinearDrag * dt) * dt);
            var foot = com + result.Foot * (Quaternion.Inverse(p.Box.FootR) * (p.Box.FootAnkle - p.Com));
            result.At = Place(p.Box, foot, lower, result.Foot);
            return float.IsFinite(result.At.Sole) && float.IsFinite(result.At.Gap) &&
                Angular.ValidRotation(result.Foot) && Angular.ValidRotation(result.Lower);
        }

        internal static bool Issue(in Body b, in Offset state, out Prediction prediction)
        {
            prediction = default;
            if (!b.Measured || !b.DriveValid || !Project(b, Offset.Zero, Vector3.zero, out prediction.Native)) return false;
            var coast = prediction.Native;
            if (state.Changed && !Project(b, state, Vector3.zero, out coast)) return false;
            prediction.Trial = coast;
            var now = Read(b, state);
            // One-step forecast plus one additional interval of its current downward trend.
            float near = coast.At.Sole + Math.Min(0f, coast.At.Sole - now.Sole);
            if (near >= TargetSole) prediction.Reason = Choice.NoRisk;
            else if (now.Gap > GapLimit || !now.Inside) prediction.Reason = Choice.AnkleGap;
            else Select(b, state, coast, ref prediction);
            if (prediction.Reason == Choice.Invalid) return false;
            var net = b.Motion.Angular.Drive + prediction.AddedTorque;
            prediction.NetTorque = net.magnitude;
            prediction.RelativeAcceleration =
                (HipPointPairMobility.InverseTensor(b.Motion.Angular.Inertia, state.Foot * b.Motion.Angular.WorldPrincipal, net) +
                 HipPointPairMobility.InverseTensor(b.LowerInertia, state.Lower * b.LowerPrincipal, net)).magnitude;
            if (!float.IsFinite(prediction.RelativeAcceleration) || !float.IsFinite(prediction.NetTorque)) return false;
            if ((state.Changed || prediction.Reason == Choice.Applied) && (prediction.NetTorque > Drive.MaxInternalTorqueNm + 1e-6f ||
                prediction.RelativeAcceleration > Drive.MaxRelativeAngularAcceleration + 1e-4f))
            { prediction.Reason = Choice.BudgetExceeded; return false; }
            var trial = prediction.Trial;
            var native = prediction.Native;
            prediction.Next = state.Changed || prediction.Reason == Choice.Applied
                ? new Offset { Foot = trial.Foot * Quaternion.Inverse(native.Foot), Lower = trial.Lower * Quaternion.Inverse(native.Lower),
                    FootW = trial.FootW - native.FootW, LowerW = trial.LowerW - native.LowerW, Changed = true }
                : Offset.Zero;
            return true;
        }

        private static void Select(in Body b, in Offset state, in Advance coast, ref Prediction p)
        {
            var relativeGoal = Quaternion.Inverse(b.LowerR) * b.Pose.Goal;
            var error = FootRelativeReference.Log(coast.Lower * relativeGoal * Quaternion.Inverse(coast.Foot));
            float angle = error.magnitude, dt = b.Pose.Box.Dt;
            p.Reason = Choice.NoSafeGain;
            if (angle < 1e-7f) return;
            var foot = b.Motion.Angular;
            foot.WorldPrincipal = state.Foot * foot.WorldPrincipal;
            var pair = new Forecast.Pair { LowerInertia = b.LowerInertia, LowerPrincipal = state.Lower * b.LowerPrincipal };
            if (!Forecast.TryPairMobility(foot, pair, out var mobility)) { p.Reason = Choice.Invalid; return; }
            var unit = mobility.Solve(error / angle);
            p.Reason = Choice.Budget;
            for (int level = 1; level <= 4; level *= 2)
            {
                float increment = Math.Min(Drive.MaxRelativeAngularAcceleration * level / 16f, angle / (dt * dt));
                var extra = unit * increment;
                var total = foot.Drive + extra;
                float torque = total.magnitude;
                float acceleration = (mobility.X * total.x + mobility.Y * total.y + mobility.Z * total.z).magnitude;
                if (!float.IsFinite(acceleration) || !float.IsFinite(torque)) { p.Reason = Choice.Invalid; return; }
                if (torque > Drive.MaxInternalTorqueNm || acceleration > Drive.MaxRelativeAngularAcceleration) continue;
                if (p.Reason == Choice.Budget) p.Reason = Choice.NoSafeGain;
                if (!Project(b, state, extra, out var trial)) { p.Reason = Choice.Invalid; return; }
                if (!trial.At.Inside || trial.At.Gap > GapLimit || trial.At.Sole > FootContactGeometryLimits.RecoveryMaxGapMeters ||
                    trial.At.Sole <= p.Trial.At.Sole + 1e-7f ||
                    FootRelativeReference.Log(trial.Lower * relativeGoal * Quaternion.Inverse(trial.Foot)).magnitude >= angle) continue;
                p.Trial = trial; p.AddedTorque = extra;
                p.Reason = Choice.Applied;
                if (trial.At.Sole >= TargetSole) break;
            }
        }
    }
}
