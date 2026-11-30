using System;
using System.Collections.Generic;
using System.Text;
using UnityEngine;
using Tick = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace.Tick;
using Seq = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseIssuedSequence;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseIssuedSequence.Receipt;
using Rot = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseShoeRotation;
using Reject = MakemitAGA.ActiveRagdollLab.Physics.FootGroundIdentityReading.Reject;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal struct RightLandingDwell
    {
        internal int Start, First50, Current50;
        internal double Seconds, Longest;
        internal bool Held => Start!=0 && Seconds+1e-6>=FootGaitEvidence.PhaseConfirmSeconds;
        internal void Read(int local,float dt,bool eligible)
        {
            if (!eligible) { Start=Current50=0; Seconds=0; return; }
            if (Start==0) { Start=local; Seconds=0; }
            else Seconds+=dt; // The live gait and identity owners credit the current Fixed delta.
            Longest=Math.Max(Longest,Seconds);
            if (Held && Current50==0) Current50=local;
            if (Held && First50==0) First50=local;
        }
    }

    // Same initial shoe and shin. Angular reaction is equal and opposite. The parent's
    // measured motion and the native transport feedforward condition all three lanes.
    internal sealed class RightPostPrecontactReplay
    {
        internal enum Policy { Native, FrozenTether, CoupledTether }
        internal enum Timing { Crossing, StrongApproach, TwoForecasts, PoseLead }
        internal static string ApproachTag(Timing timing,string kind) => timing==Timing.PoseLead
            ? "\nRIGHT_SHOE_POSE_LEAD_"+kind+"_V042280/" : timing==Timing.TwoForecasts
            ? "\nRIGHT_FALLING_PREP_"+kind+"_V042260/" : "\nRIGHT_STRONG_APPROACH_"+kind+"_V042250/";
        internal struct Translation
        {
            internal Vector3 Position,Velocity,SpringDelta,DamperDelta;
            internal string Advance(Frame f,in Rot.State state,out Vector3 correction)
            {
                correction=default;
                var m=f.Motion;
                var tether=m.Tether;
                var input=new LandingFootTraction.Input(m);
                if (tether.IssuedLocal!=f.Local || !input.Valid ||
                    !float.IsFinite(tether.BaselineAppliedY) || MathF.Abs(tether.BaselineAppliedY-m.AppliedLinearA.y)>.0001f)
                    return "UnverifiedNativeTether";
                var box=f.Pose.Box;
                var foot=box.FootAnkle-f.Pose.Com;
                var lower=box.LowerAnkle-f.LowerCom;
                var nextFoot=state.FootR*(Quaternion.Inverse(box.FootR)*foot);
                var nextLower=state.LowerR*(Quaternion.Inverse(f.LowerR)*lower);
                var error=(nextLower-lower)-(nextFoot-foot)-Position;
                var speed=Vector3.Cross(state.LowerW,nextLower)-Vector3.Cross(f.LowerW,lower)
                    -(Vector3.Cross(state.FootW,nextFoot)-Vector3.Cross(f.Pose.W,foot))-Velocity;
                SpringDelta=tether.Kp*error; DamperDelta=tether.Kd*speed;
                var raw=tether.Raw+SpringDelta+DamperDelta;
                // Above the base cap the production reserve selector depends on the changed anchors.
                // An observed native cap cannot authorize the same reserve on a different trajectory.
                if (!HipPointPairMobility.V(raw) || raw.magnitude>input.Cap || tether.Raw.magnitude>input.Cap)
                    return "StateDependentTetherCap";
                correction=raw-m.AppliedLinearA;
                if (error.sqrMagnitude==0f && speed.sqrMagnitude==0f) correction=Vector3.zero;
                Velocity=(Velocity+correction*box.Dt)*MathF.Max(0f,1f-m.LinearDrag*box.Dt);
                Position+=Velocity*box.Dt;
                return HipPointPairMobility.V(Position) && HipPointPairMobility.V(Velocity) ? null : "InvalidTranslation";
            }
        }

        internal struct Reading
        {
            internal int Local;
            internal float Bottom,Gap,Spread,MaxRay,DeltaY,Acceleration,SpringY,DamperY;
            internal bool Fit,Surface,Strong,Receipt,NativeReady,IdentityHeld,Confirmed;
            internal int ReadyRun;
            internal double IdentitySeconds;
        }
        // The first two requests and the first ordinary feedback expose any zero-effect allocation.
        private readonly struct ApproachIssue
        {
            internal readonly int Local,Eighths;
            internal readonly bool Pulse;
            internal readonly Vector3 Torque,Preparation,LowerDeltaImpulse,TetherDelta;
            internal readonly float RelativeA;
            internal ApproachIssue(int local,Lane lane,bool pulse,Vector3 correction)
            {
                Local=local;Eighths=lane.Eighths;Pulse=pulse && Eighths!=0;Torque=lane.Solve.Torque;
                Preparation=lane.Solve.ExtraTorque;LowerDeltaImpulse=lane.Solve.LowerDeltaImpulse;
                TetherDelta=correction;RelativeA=lane.Solve.RelativeA;
            }
            internal void Append(StringBuilder b,int origin,int seed,Timing timing)
            {
                b.Append(ApproachTag(timing,"ISSUE")).Append("origin-seed-local-eighths=").Append(origin).Append('|').Append(seed).Append('|').Append(Local).Append('|').Append(Eighths)
                    .Append("/stage=").Append(Eighths==0?"Native":(Pulse?"Preparation":"OrdinaryFeedback"))
                    .Append("/relativeA=").Append(N(RelativeA)).Append("/ankleTorqueNm=");
                Vector(b,Torque);b.Append("/preparationAboveOwnFeedbackNm=");Vector(b,Preparation);
                b.Append("/oppositeShinDeltaNms=");Vector(b,LowerDeltaImpulse);b.Append("/tetherDeltaMps2=");Vector(b,TetherDelta);
            }
            private static void Vector(StringBuilder b,Vector3 v) => b.Append(N(v.x)).Append(',').Append(N(v.y)).Append(',').Append(N(v.z));
        }
        internal sealed class Lane
        {
            internal readonly Policy Mode;
            internal readonly int Eighths;
            internal Rot.State Pose;
            internal Rot.Solve Solve;
            internal Translation Move;
            internal RightLandingDwell Overlap,WithIdentity;
            internal Reading Last;
            internal float MinBox=float.NaN,MaxGap,MaxRay,MaxShift,PeakTorque,PeakA,LastCorrection;
            internal int Slots,Extra,Closed,Loss,FirstOverlap,Conditional,Ready,StopAt;
            internal string End;
            private bool _depth;
            internal bool PriorNativeMiss;
            internal Lane(Policy mode,Frame f,int eighths=0) { Mode=mode; Eighths=eighths; Pose=Rot.State.Native(f); }
            internal void Stop(string why,int local) { if (End==null) { End=why;StopAt=local; } }
            internal void Measure(in Tick t,Frame f,bool speed,bool eligible, bool seed,bool poseLead=false)
            {
                var box=f.Pose.Box;
                var foot=Mode==Policy.Native ? t.Foot : Move.Position+Rot.Ankle(f.Pose.Com,t.Foot,box.FootR,Pose.FootR);
                var shin=Mode==Policy.Native ? t.Lower : Rot.Ankle(f.LowerCom,t.Lower,f.LowerR,Pose.LowerR);
                var five=Seq.Five(box,foot,Pose.FootR,f.Up);
                var native=Seq.Five(box,t.Foot,box.FootR,f.Up);
                bool surface=Seq.SameProbes(t,native) && (t.RightIdentity.Reasons & ~(Reject.Center|Reject.Spread))==0;
                float boxMin=Mode==Policy.Native ? t.BoxMin : RightFootTorqueForecast.Clearance(box,foot,Pose.FootR);
                float gap=(foot-shin).magnitude,ray=MathF.Abs(five.Center)+five.Spread*.5f;
                bool inside=FootBoxGeometry.Inside(foot,Pose.FootR,box.Center,box.Half,box.FloorCenter,box.FloorHalf);
                bool fit=surface && five.WithinIdentity && ray<=FootGroundIdentityReading.MaxCenter && inside &&
                    boxMin>=RightReleaseDescent.Low && boxMin<=FootContactGeometryLimits.RecoveryMaxGapMeters && gap<=RightReleaseDescent.Radius;
                bool receipt=HasEntry(t);
                bool strong=Seq.Strong(t),identity=strong && t.QualifiedIdentity;
                bool quietFit=eligible && speed && fit;
                Overlap.Read(t.Local,t.Step.Dt,quietFit);
                WithIdentity.Read(t.Local,t.Step.Dt,quietFit && identity && (!poseLead || receipt));
                // The ordinary owner resets its hold when stance or current identity breaks. During
                // early pose preparation an unqualified selected-plane projection is never an entry sample.
                if (!strong || (poseLead && (!identity || !receipt))) { _depth=false; Ready=0; }
                else
                {
                    if (OrdinaryFootEntry.TooDeep(boxMin)) _depth=true;
                    Ready=quietFit && identity && receipt && t.Entry.NativeInside && t.Entry.LegacyReady && !_depth ? Ready+1 : 0;
                }
                if (FirstOverlap==0 && Overlap.Held) FirstOverlap=t.Local;
                if (!PriorNativeMiss && Conditional==0 && (Loss==0 || poseLead) && WithIdentity.Held && Ready>=OrdinaryFootEntry.RequiredGeometrySamples &&
                    receipt && t.Entry.IdentityHeld && t.Entry.Confirmed && !_depth) Conditional=t.Local;
                Last=new Reading { Local=t.Local,Bottom=boxMin,Gap=gap,Spread=five.Spread,MaxRay=ray,DeltaY=Move.Position.y,
                    Acceleration=LastCorrection,SpringY=Move.SpringDelta.y,DamperY=Move.DamperDelta.y,Fit=fit,Surface=surface,Strong=strong,Receipt=receipt,NativeReady=receipt && t.Entry.LegacyReady,
                    IdentityHeld=receipt && t.Entry.IdentityHeld,Confirmed=receipt && t.Entry.Confirmed,ReadyRun=Ready,IdentitySeconds=WithIdentity.Seconds };
                if (!seed)
                {
                    Closed++;
                    if (!fit && Loss==0) Loss=t.Local;
                    MinBox=float.IsNaN(MinBox)?boxMin:MathF.Min(MinBox,boxMin);
                    MaxRay=MathF.Max(MaxRay,ray);MaxGap=MathF.Max(MaxGap,gap);MaxShift=MathF.Max(MaxShift,Move.Position.magnitude);
                }
                if (gap>=FootContactGeometryLimits.AnchorValidityMeters || (t.Foot-t.Lower).magnitude>=FootContactGeometryLimits.AnchorValidityMeters)
                    Stop("HardAnkleGap",t.Local);
            }
        }

        internal readonly int Seed;
        internal readonly float Ceiling;
        private readonly int _seedLatch;
        internal readonly Lane[] Lanes;
        internal string End;
        internal int StopAt, FirstStrong;
        private Rot.Solve _native;
        private bool _pending,_entrySeen;
        private int _issued;
        private readonly List<(Lane lane, Reading row)> _rows=new();
        internal const int ApproachPulseSteps=2;
        private readonly List<ApproachIssue> _approachIssues;
        private readonly Timing _timing;
        private bool TwoPulse => _timing!=Timing.Crossing;
        internal RightPostPrecontactReplay(in Tick t,Frame f,Timing timing=Timing.Crossing)
        {
            _seedLatch=t.RightOpenDepth;
            Seed=t.Local; Ceiling=RightReleaseVerticalTrace.Ceiling(f);
            _timing=timing;
            if (TwoPulse) _approachIssues=new List<ApproachIssue>(3*(ApproachPulseSteps+1));
            Lanes=TwoPulse
                ? new[]{new Lane(Policy.Native,f),new Lane(Policy.CoupledTether,f,4),new Lane(Policy.CoupledTether,f,5)}
                : new[]{new Lane(Policy.Native,f),new Lane(Policy.FrozenTether,f),new Lane(Policy.CoupledTether,f)};
            foreach (var lane in Lanes) lane.PriorNativeMiss=t.PendingMiss || t.Miss || t.RightOpenDepth>0;
        }
        internal static bool HasEntry(in Tick t) => t.Entry.Local==t.Local && t.Entry.Floor==t.Floor && float.IsFinite(t.Entry.NativeSole) &&
            MathF.Abs(t.Entry.NativeSole-t.BoxMin)<=FootBoxGeometry.SupportPlaneToleranceMeters;
        internal static bool EvaluatingEntry(in Tick t) => Seq.Strong(t) && t.QualifiedIdentity && HasEntry(t);
        internal static string ApproachBoundary(in Tick t,Frame f,bool free,Timing timing,bool reachedStrong)
        {
            if (!free) return t.Active?"Formal":t.Precontact?"Precontact":"Constrained";
            if (timing==Timing.PoseLead)
            {
                if (t.Motion!="STEADY" || t.Phase is not (FootLandingOpportunityAudit.Phase.Approach or FootLandingOpportunityAudit.Phase.Stance) ||
                    t.Gait.Swing!=FootGaitEvidence.Trigger.None) return "SourceApproachEnded";
                if (SpeedAt(t)==Speed.Unknown) return "SourceSpeedOrAgeExit";
                if (!t.Full || !t.RightIdentity.Observed || t.RightIdentity.Collider!=t.Floor ||
                    (t.RightIdentity.Reasons & ~(Reject.Center|Reject.Spread))!=0) return "SelectedGroundLost";
                return null;
            }
            bool waiting=timing==Timing.TwoForecasts && !reachedStrong;
            var speed=SpeedAt(t);
            if (speed==Speed.Unknown || (!waiting && speed!=Speed.Quiet)) return "SourceSpeedOrAgeExit";
            if (!waiting && !Seq.Strong(t)) return "StrongSequenceExit";
            // Preparation in swing may carry fast source motion. A reversal in the actual issued
            // forecast ends this descent before it can be joined to a later, unrelated stance.
            if (waiting && f?.Predicted==true && !(f.Issued.Box<t.BoxMin)) return "DescentEndedBeforeStrong";
            if (!t.Full || !t.RightIdentity.Observed || t.RightIdentity.Collider!=t.Floor ||
                (t.RightIdentity.Reasons & ~(Reject.Center|Reject.Spread))!=0) return "SelectedGroundLost";
            return null;
        }
        internal enum Speed { Unknown, Quiet, Tangential, Normal, Both }
        internal static Speed SpeedAt(in Tick t)
        {
            if (!(t.Age>=0f && t.Age<=StanceLoadAdmission.MaxAgeSeconds) || !(float.IsFinite(t.Gait.Tangent) &&
                t.Gait.Tangent>=0f && float.IsFinite(t.Gait.SignedNormal))) return Speed.Unknown;
            bool tangent=t.Gait.Tangent>FootGaitEvidence.StanceTangent;
            bool normal=MathF.Abs(t.Gait.SignedNormal)>FootGaitEvidence.StanceNormal;
            if (tangent) return normal ? Speed.Both : Speed.Tangential;
            return normal ? Speed.Normal : Speed.Quiet;
        }
        internal static bool SourceSpeed(in Tick t) => SpeedAt(t)==Speed.Quiet;
        internal void Read(in Tick t,Frame f,bool free,bool nextCrossing=false,bool lastApproachSample=false)
        {
            if (End!=null) return;
            if (f==null || !f.Geometry) { Stop("MissingCurrentPose",t.Local); return; }
            if (_pending)
            {
                if (t.Local!=_issued+1 || !(Rot.NativeCornerError(_native,f)<=LandingFootTraction.LandingMargin) ||
                    !(MathF.Abs(t.BoxMin-_native.PredictedBox)<=LandingFootTraction.LandingMargin))
                { Stop("NativeEndpointMismatch",t.Local);return; }
            }
            bool strong=Seq.Strong(t),speed=SourceSpeed(t);
            // The PRE geometry at first native ordinary entry still closes the preceding free solve.
            // The native owner issues FOR_N after this boundary; no shadow free command may follow it.
            bool firstOrdinary=TwoPulse && t.Active && !t.Was && t.Ordinary && !t.Precontact && t.EventFloor==t.Floor;
            bool poseLead=_timing==Timing.PoseLead;
            // One prospective attempt ends with its first actual entry bout. A later turn or
            // second stance cannot rescue a miss attributed to this seed.
            if (poseLead && (free || firstOrdinary))
            {
                var boundary=ApproachBoundary(t,f,true,_timing,FirstStrong!=0);
                if (boundary!=null) { Stop(boundary,t.Local);return; }
            }
            if (poseLead)
            {
                bool entry=EvaluatingEntry(t);
                if (_entrySeen && !entry && free) { Stop("FirstEntryBoutEnded",t.Local);return; }
                _entrySeen|=entry;
            }
            if (strong && FirstStrong==0) FirstStrong=t.Local;
            foreach (var l in Lanes)
            {
                if (l.End!=null) continue;
                if (_pending)
                {
                    if (l.Mode==Policy.Native) l.Pose=Rot.State.Native(f);
                    else
                    {
                        var why=Rot.CloseSolve(l.Solve,f,out l.Pose);
                        if (why!=null) { l.Stop(why,t.Local); continue; }
                    }
                }
                if (t.Miss && t.NativeDepthLatch>0 && t.NativeDepthLatch<=Seed) { l.PriorNativeMiss=true;l.Conditional=0; }
                bool seed=t.Local==Seed;
                l.Measure(t,f,speed,(free || firstOrdinary) && (!TwoPulse || strong),seed,poseLead);
                if (TwoPulse && seed && !l.Last.Fit) l.Loss=t.Local;
                if (TwoPulse || (_rows.Count<72 && (t.Local-Seed<=Rot.PulseSteps+3 || t.Local==FirstStrong || t.Miss ||
                    t.Local==l.FirstOverlap || t.Local==l.Conditional || t.Local==l.Loss))) _rows.Add((l,l.Last));
                if (TwoPulse && l.Mode!=Policy.Native && l.Conditional!=0) l.Stop("ConditionalOrdinary",t.Local);
            }
            _pending=false;
            if (TwoPulse)
            {
                var boundary=ApproachBoundary(t,f,free,_timing,FirstStrong!=0);
                if (boundary!=null) { Stop(boundary,t.Local);return; }
                if (Lanes[1].Conditional!=0 && Lanes[2].Conditional!=0) { Stop("BothAlternativesConditional",t.Local);return; }
                if (lastApproachSample) { Stop("EvidenceLimit",t.Local);return; }
            }
            if (nextCrossing) { Stop("NextCrossing",t.Local); return; }
            if (!free) { Stop(t.Active?"Formal":t.Precontact?"Precontact":"Constrained",t.Local); return; }
            if (FirstStrong>0 && t.Local>FirstStrong && t.Gait.Swing!=FootGaitEvidence.Trigger.None)
            { Stop("SourceSwingAfterStrong",t.Local);return; }
            var invalid=Rot.VerifyNative(f);
            if (invalid!=null) { Stop(invalid,t.Local); return; }
            int index=t.Local-Seed;
            bool pulse=index<(TwoPulse?ApproachPulseSteps:Rot.PulseSteps);
            int crossingShare=index==Rot.PulseSteps-1?2:7;
            // Positive share outside the pulse recomputes ordinary feedback on the lane's current state.
            foreach (var l in Lanes)
            {
                if (l.End!=null) continue;
                var correction=Vector3.zero;
                string reason=l.Mode==Policy.CoupledTether ? l.Move.Advance(f,l.Pose,out correction) : null;
                if (reason==null)
                {
                    int share=l.Mode==Policy.Native?0:(TwoPulse?l.Eighths:crossingShare);
                    reason=Rot.IssueVerified(f,l.Pose,pulse,share,l.Move.Position,out l.Solve);
                }
                if (reason!=null) { l.Stop(reason,t.Local);continue; }
                if (TwoPulse && index<=ApproachPulseSteps) _approachIssues.Add(new ApproachIssue(t.Local,l,pulse,correction));
                l.LastCorrection=correction.magnitude;
                if (pulse && l.Mode!=Policy.Native) l.Slots++;
                if (l.Solve.ExtraTorque.sqrMagnitude>1e-14f) l.Extra++;
                l.PeakTorque=MathF.Max(l.PeakTorque,l.Solve.Torque.magnitude);
                l.PeakA=MathF.Max(l.PeakA,l.Solve.RelativeA);
            }
            _native=Lanes[0].Solve; _issued=t.Local; _pending=true;
            if (Lanes[0].End!=null) Stop(Lanes[0].End,t.Local);
        }
        internal void Stop(string reason,int local)
        {
            if (End!=null) return;
            End=reason; StopAt=local;_pending=false;
            foreach (var lane in Lanes) lane.Stop(reason,local);
        }
        internal void Append(StringBuilder b,int origin)
        {
            string laneTag=TwoPulse ? ApproachTag(_timing,"LANE")+"origin-seed-eighths=" : "\nRIGHT_POST_PRECONTACT_LANE_V042240/origin-seed-policy=";
            string poseTag=TwoPulse ? ApproachTag(_timing,"POSE")+"origin-seed-local-eighths=" : "\nRIGHT_POST_PRECONTACT_POSE_V042240/origin-seed-local-policy=";
            foreach (var l in Lanes)
            {
                b.Append(laneTag).Append(origin).Append('|').Append(Seed).Append('|').Append(TwoPulse?l.Eighths.ToString():l.Mode.ToString())
                    .Append("/seedNativeDepth-priorMiss=").Append(_seedLatch).Append('|').Append(l.PriorNativeMiss)
                    .Append("/fixedComCeilingMm=").Append(Mm(Ceiling))
                    .Append("/firstStrong-slots-extra-endpoints=").Append(FirstStrong).Append('|').Append(l.Slots).Append('|').Append(l.Extra).Append('|').Append(l.Closed)
                    .Append("/firstLoss-speedFit50-receiptedConditional=").Append(l.Loss).Append('|').Append(l.FirstOverlap).Append('|').Append(l.Conditional)
                    .Append("/maxOverlap-maxRealIdentityOverlapMs=").Append(Mm(l.Overlap.Longest)).Append('|').Append(Mm(l.WithIdentity.Longest))
                    .Append("/minBox-maxGap-maxAbsRay-maxComShiftMm=").Append(Mm(l.MinBox)).Append('|').Append(l.Closed>0?Mm(l.MaxGap):"NA")
                    .Append('|').Append(l.Closed>0?Mm(l.MaxRay):"NA").Append('|').Append(l.Closed>0?Mm(l.MaxShift):"NA")
                    .Append("/peakTorqueNm-relativeA=").Append(N(l.PeakTorque)).Append('|').Append(N(l.PeakA))
                    .Append("/end-local=").Append(l.End??"Open").Append('|').Append(l.StopAt);
            }
            if (_approachIssues!=null) foreach (var issue in _approachIssues) issue.Append(b,origin,Seed,_timing);
            foreach (var (l,r) in _rows)
            {
                b.Append(poseTag).Append(origin).Append('|').Append(Seed).Append('|').Append(r.Local).Append('|').Append(TwoPulse?l.Eighths.ToString():l.Mode.ToString())
                    .Append("/bottom-gap-spread-maxAbsRay-comShiftYMm=").Append(Mm(r.Bottom)).Append('|').Append(Mm(r.Gap)).Append('|').Append(Mm(r.Spread)).Append('|').Append(Mm(r.MaxRay)).Append('|').Append(Mm(r.DeltaY))
                    .Append("/tetherDeltaA=").Append(N(r.Acceleration)).Append("/springY-damperYMps2=").Append(N(r.SpringY)).Append('|').Append(N(r.DamperY))
                    .Append("/sameSurface-fit-strong-entry-ready=").Append(r.Surface).Append('|').Append(r.Fit).Append('|').Append(r.Strong).Append('|').Append(r.Receipt).Append('|').Append(r.NativeReady);
                if (TwoPulse) b.Append("/identityHeld-confirmed-readyRun-identityOverlapMs=").Append(r.IdentityHeld).Append('|')
                    .Append(r.Confirmed).Append('|').Append(r.ReadyRun).Append('|').Append(Mm(r.IdentitySeconds));
            }
        }
        private static string N(double v)=>RightFormalLoadAudit.Number(v);
        private static string Mm(double v)=>N(1000d*v);
    }
}
