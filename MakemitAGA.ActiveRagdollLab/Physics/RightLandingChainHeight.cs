using System;
using System.Text;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Model;
using MakemitAGA.ActiveRagdollLab.Runtime;
using Trace = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // Every value belongs to PRE_N. A selected rotation is a control target for this solve,
    // never an expected settled pose at N+1. All differences are signed upward in metres.
    internal struct RightLandingChainHeight
    {
        // Source, sockets and anchors arrive from the leg that owns the matching foot callback.
        internal struct Leg
        {
            internal PhysicsStepContext Step;
            internal SourceStepContext Source;
            internal int Fixed, UpperId, ParentId, LowerId;
            internal bool Committed;
            internal LegMeasuredAnchors MeasuredAnchors;
            internal Vector3 Sockets, MeasuredHipDelta;
            internal float RawKneeY;
            internal Quaternion RawUpperR, RawLowerR, UpperR, HipTargetR, KneeGoal;
        }

        internal enum SoleState : byte { Unobserved, MissingIdentity, MissingPose, MeasuredOnly, Mismatch, Closed }
        internal enum ChainState : byte { Unobserved, MissingLeg, WrongBody, InvalidGeometry, Mismatch, Closed }
        internal SoleState Sole;
        internal ChainState Chain;
        internal Trace.Reference Reference;
        internal int Shared, Source, Epoch, Root, Body, Lower, Floor, Upper, Parent;
        internal bool HasActual, HasSplit, HasTerms;
        internal float Measured, MeasuredError, GoalError, BodyError, SocketError, ChainError;
        internal float PlaneError;
        internal float? MeasuredKneeDistanceSquared;
        internal Vector3 ProjectionErrors;
        internal Vector3 Minimum, Ankle, Lever; // Ordered source, control, physical shoe.
        internal Vector3 HipLevels, KneeLevels; // Source bone origin, selected on reference socket, measured Upper-side anchor.
        internal float BindThigh, BindShin, PelvisReference, PelvisResponse, HipGap, KneeGap;
        internal float HipSelection, KneeSelection, HipTracking, KneeTracking, CarriedShoe, SelectedShoe;

        private const float Tolerance = FootBoxGeometry.SupportPlaneToleranceMeters;
        private static bool V(Vector3 value) => HipPointPairMobility.V(value);
        private static bool R(Quaternion value) => RightFootTorqueForecast.ValidRotation(value);
        private static bool Closes(float value) => MathF.Abs(value) <= Tolerance;
        private static bool Extents(Vector3 half) => V(half) && half.x>0 && half.y>0 && half.z>0;

        internal static RightLandingChainHeight Capture(in Trace.Tick t, Quaternion shoeR, Quaternion shinR, in Leg leg)
        {
            var h=new RightLandingChainHeight { Shared=t.Step.Sequence, Source=t.Source.Clock.Sequence,
                Epoch=t.Step.Epoch, Root=t.Source.Root, Body=t.Body, Floor=t.Floor, Lower=t.DescentShoe.LowerBody,
                Sole=SoleState.MissingIdentity };
            if (t.Local<=0 || !t.Step.Valid || !t.Source.Valid || !t.Source.Clock.Valid || t.Source.Clock.Epoch!=h.Epoch ||
                t.Step.SourceSequence!=h.Source || h.Root==0 || h.Body==0 || h.Floor==0 || h.Body==h.Floor) return h;
            var kneeReceipt=h.MeasureKnee(t,leg);
            var p=t.RightPose;
            h.Sole=SoleState.MissingPose;
            if (!V(t.RightFloorCenter) || !Extents(t.RightFloorHalf) || !V(p.Center) || !Extents(p.Half) ||
                !V(t.Foot) || !R(shoeR) || !float.IsFinite(t.BoxMin)) return h;
            float top=t.RightFloorCenter.y+t.RightFloorHalf.y;
            float actualLever=FootBoxGeometry.Minimum(Vector3.zero,shoeR,p.Center,p.Half);
            h.HasActual=true;
            h.Measured=t.BoxMin;
            h.MeasuredError=(t.Foot.y-top)+actualLever-t.BoxMin;
            h.Sole=SoleState.Mismatch;
            h.PlaneError=p.PlaneTop-top;
            if (!Closes(h.MeasuredError) || !Closes(h.PlaneError)) return h;
            h.Sole=SoleState.MeasuredOnly;
            h.Reference=Trace.ReadRightMinima(t,out float raw,out float goal,out float actual);
            if (h.Reference==Trace.Reference.Entry && !t.EntryReferenceValid) h.Reference=Trace.Reference.Unavailable;
            if (h.Reference==Trace.Reference.Unavailable || !R(p.Source) || !R(p.Control) ||
                !V(t.Target) || !V(t.Lower)) return h;
            h.HasSplit=true;
            h.Minimum=new Vector3(raw,goal,actual);
            h.Ankle=new Vector3(t.Target.y-top,t.Lower.y-top,t.Foot.y-top);
            h.Lever=new Vector3(FootBoxGeometry.Minimum(Vector3.zero,p.Source,p.Center,p.Half),
                FootBoxGeometry.Minimum(Vector3.zero,p.Control,p.Center,p.Half),actualLever);
            h.ProjectionErrors=(h.Ankle+h.Lever)-h.Minimum;
            h.GoalError=(h.Ankle.y-h.Ankle.x)+(h.Lever.y-h.Lever.x)-(goal-raw);
            h.BodyError=(h.Ankle.z-h.Ankle.y)+(h.Lever.z-h.Lever.y)-(actual-goal);
            h.Sole=SoleState.Mismatch;
            if (!Closes(h.ProjectionErrors.x) || !Closes(h.ProjectionErrors.y) || !Closes(h.ProjectionErrors.z) ||
                !Closes(actual-t.BoxMin) || !Closes(h.GoalError) || !Closes(h.BodyError)) return h;
            h.Sole=SoleState.Closed;
            if (kneeReceipt==ChainState.Closed) h.ReadLeg(t,shinR,leg,top);
            else h.Chain=kneeReceipt;
            return h;
        }

        // The native knee anchors can be read even when the selected shoe reference is unavailable.
        private ChainState MeasureKnee(in Trace.Tick t,in Leg leg)
        {
            if (!leg.Step.Matches(t.Step) || !leg.Source.Matches(t.Source.Clock) || leg.Fixed!=t.Local ||
                !leg.Committed || !leg.MeasuredAnchors.Valid) return ChainState.MissingLeg;
            Upper=leg.UpperId; Parent=leg.ParentId;
            if (!t.DescentShoe.Known || Lower==0 || Lower!=leg.LowerId || Upper==0 || Parent==0 ||
                Upper==Lower || Upper==Body || Parent==Upper || Parent==Lower || Parent==Body || Lower==Body)
                return ChainState.WrongBody;
            MeasuredKneeDistanceSquared=(leg.MeasuredAnchors.LowerKnee-leg.MeasuredAnchors.UpperKnee).sqrMagnitude;
            return ChainState.Closed;
        }

        private void ReadLeg(in Trace.Tick t,Quaternion shinR,in Leg leg,float top)
        {
            var sockets=leg.Sockets; // Held source hip, receiver reference, receiver settled.
            var a=leg.MeasuredAnchors;
            Chain=ChainState.InvalidGeometry;
            if (!V(sockets) || !float.IsFinite(leg.RawKneeY) || !V(leg.MeasuredHipDelta) ||
                !R(leg.RawUpperR) || !R(leg.RawLowerR) || !R(leg.HipTargetR) || !R(leg.KneeGoal) ||
                !R(leg.UpperR) || !R(shinR)) return;
            var upperSpan=Quaternion.Inverse(leg.UpperR)*(a.UpperKnee-a.UpperHip);
            var lowerSpan=Quaternion.Inverse(shinR)*(t.Lower-a.LowerKnee);
            if (!V(upperSpan) || !V(lowerSpan) || upperSpan.sqrMagnitude<=1e-10f || lowerSpan.sqrMagnitude<=1e-10f) return;
            // Substitute one hip world rotation, then one relative knee rotation at a time.
            // The hip contribution includes its effect on both bones.
            var heldKnee=Quaternion.Inverse(leg.RawUpperR)*leg.RawLowerR;
            float rawThigh=(leg.RawUpperR*upperSpan).y, rawShin=(leg.RawLowerR*lowerSpan).y;
            float selectedThigh=(leg.HipTargetR*upperSpan).y;
            float hipOnlyShin=((leg.HipTargetR*heldKnee)*lowerSpan).y;
            float selectedShin=((leg.HipTargetR*leg.KneeGoal)*lowerSpan).y;
            float trackedHipShin=((leg.UpperR*leg.KneeGoal)*lowerSpan).y;
            HipLevels=new Vector3(sockets.x-top,sockets.y-top,a.UpperHip.y-top);
            KneeLevels=new Vector3(leg.RawKneeY-top,sockets.y-top+selectedThigh,a.UpperKnee.y-top);
            BindThigh=sockets.x+rawThigh-leg.RawKneeY;
            BindShin=leg.RawKneeY+rawShin-t.Target.y;
            PelvisReference=sockets.y-sockets.x;
            PelvisResponse=sockets.z-sockets.y;
            HipGap=a.UpperHip.y-sockets.z; KneeGap=a.LowerKnee.y-a.UpperKnee.y;
            HipSelection=(selectedThigh-rawThigh)+(hipOnlyShin-rawShin);
            KneeSelection=selectedShin-hipOnlyShin;
            HipTracking=((a.UpperKnee.y-a.UpperHip.y)-selectedThigh)+(trackedHipShin-selectedShin);
            KneeTracking=(t.Lower.y-a.LowerKnee.y)-trackedHipShin;
            // Keep the source foot relative to its shin, then substitute only the native ankle target.
            var carried=shinR*(Quaternion.Inverse(leg.RawLowerR)*t.RightPose.Source);
            float carriedLever=FootBoxGeometry.Minimum(Vector3.zero,carried,t.RightPose.Center,t.RightPose.Half);
            CarriedShoe=carriedLever-Lever.x; SelectedShoe=Lever.y-carriedLever;
            SocketError=HipGap-leg.MeasuredHipDelta.y;
            ChainError=BindThigh+BindShin+PelvisReference+PelvisResponse+HipSelection+KneeSelection+
                HipTracking+KneeTracking+HipGap+KneeGap-(Ankle.y-Ankle.x);
            HasTerms=true;
            Chain=Closes(SocketError) && Closes(ChainError) && Closes(CarriedShoe+SelectedShoe-(Lever.y-Lever.x)) ? ChainState.Closed : ChainState.Mismatch;
        }

        private static string Mm(float metres) => RightFormalLoadAudit.Number(metres*1000d);
        private static void Triple(StringBuilder b, Vector3 v) =>
            b.Append(Mm(v.x)).Append('|').Append(Mm(v.y)).Append('|').Append(Mm(v.z));

        internal void Append(StringBuilder b)
        {
            b.Append("/epoch-shared-source-root-foot-lower-floor=").Append(Epoch).Append('|').Append(Shared).Append('|')
                .Append(Source).Append('|').Append(Root).Append('|').Append(Body).Append('|').Append(Lower).Append('|').Append(Floor)
                .Append("/sole-chain-reference=").Append(Sole).Append('|').Append(Chain).Append('|').Append(Reference);
            if (HasActual) b.Append("/box-projectionErrorMm=").Append(Mm(Measured)).Append('|').Append(Mm(MeasuredError));
            if (Sole==SoleState.Mismatch)
            {
                b.Append("/selectedPlaneErrorMm=").Append(Mm(PlaneError));
                if (HasSplit) { b.Append("/raw-goal-actualProjectionErrorMm=");Triple(b,ProjectionErrors); }
            }
            if (!HasSplit) return;
            b.Append("/raw-goal-actualMm=");Triple(b,Minimum);
            b.Append("/source-lower-shoeAnkleAboveMm=");Triple(b,Ankle);
            b.Append("/source-goal-actualLeverMm=");Triple(b,Lever);
            b.Append("/goalMinusRaw-ankle-pose-residualMm=").Append(Mm(Minimum.y-Minimum.x)).Append('|')
                .Append(Mm(Ankle.y-Ankle.x)).Append('|').Append(Mm(Lever.y-Lever.x)).Append('|').Append(Mm(GoalError));
            b.Append("/actualMinusGoal-ankle-pose-residualMm=").Append(Mm(Minimum.z-Minimum.y)).Append('|')
                .Append(Mm(Ankle.z-Ankle.y)).Append('|').Append(Mm(Lever.z-Lever.y)).Append('|').Append(Mm(BodyError));
            b.Append("/upper-parent=").Append(Upper).Append('|').Append(Parent);
            if (!HasTerms) return;
            b.Append("/raw-reference-upperHipAboveMm=");Triple(b,HipLevels);
            b.Append("/raw-selected-upperKneeAboveMm=");Triple(b,KneeLevels);
            float kneeShift=KneeLevels.z+KneeGap-KneeLevels.x;
            b.Append("/kneeShift-shinSpanDyMm=").Append(Mm(kneeShift)).Append('|').Append(Mm((Ankle.y-Ankle.x)-kneeShift));
            b.Append("/shoePoseFromShin-fromAnkleGoalMm=").Append(Mm(CarriedShoe)).Append('|').Append(Mm(SelectedShoe));
            b.Append("/bindThigh-bindShin-pelvisRef-pelvisResponseMm=").Append(Mm(BindThigh)).Append('|').Append(Mm(BindShin))
                .Append('|').Append(Mm(PelvisReference)).Append('|').Append(Mm(PelvisResponse));
            b.Append("/selectedHip-knee-trackedHip-kneeMm=").Append(Mm(HipSelection)).Append('|').Append(Mm(KneeSelection))
                .Append('|').Append(Mm(HipTracking)).Append('|').Append(Mm(KneeTracking));
            b.Append("/hipGap-kneeGap-socketCheck-chainResidualMm=").Append(Mm(HipGap)).Append('|').Append(Mm(KneeGap))
                .Append('|').Append(Mm(SocketError)).Append('|').Append(Mm(ChainError));
        }
    }
}
