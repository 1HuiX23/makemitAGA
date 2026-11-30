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
    // All shares start at the same prospective crossing, keep their own state and
    // return to ordinary feedback. A later endpoint can score a share, never select
    // the earlier command or create a collision/identity/impulse.
    internal sealed class RightReleasePoseBudget
    {
        internal sealed class Lane
        {
            internal readonly int Share;
            internal Rot.State State;
            internal Rot.Solve Solve;
            internal bool Pending, IdentityLast;
            internal float IdentitySeconds, MinBox=float.NaN, MaxGap, MaxSpread, MaxLowerShift, PeakTorque, PeakExtra, ExtraImpulse;
            internal int Closed, PulseSlots, ExtraSteps, FirstExtra, ReturnSteps, FirstLoss, FirstProbeLoss, MissingEntry,
                FirstFit, FirstWithFive, ThroughPulse, ThroughPulseWithFive, FirstEnvelopeLoss, StrongFit, FirstNativeHeld, FirstJointHold, FirstTwoReady, Qualified, EndLocal;
            internal OrdinaryFootEntry.Trail Entry;
            internal string End;
            internal Lane(int share,Frame f) { Share=share;State=Rot.State.Native(f); }
            internal void Stop(string why,int local) { End??=why;if (EndLocal==0)EndLocal=local;Pending=false; }
        }
        private struct Row
        {
            internal int Local, Share, Ready;
            internal bool Strong,HasEntry,NativeHeld,NativeIdentity,NativeConfirmed,NativeReady,Identity,Envelope,Inside,Buffered,JointHold,Pulse,Miss;
            internal Vector3 ShinImpulse;
            internal float Hold,ShinDeltaW,Box,Gap,Center,Spread,ShinShift,Torque,Extra,Realized,NativeBox,NativeSpread;
        }
        // A free prediction can end on the first formal PRE, where no new free command exists.
        private readonly struct EndpointPose
        {
            internal readonly int Local,Shared,Source,Floor,Foot,Lower;
            internal readonly Vector3 Com,Ankle,W,ShinCom,ShinAnkle,ShinW,Up;
            internal readonly Quaternion ShoeR,ShinR;
            internal EndpointPose(in Tick t,Frame f)
            {
                Local=t.Local; Shared=t.Step.Sequence; Source=t.Source.Clock.Sequence; Floor=t.Floor;
                Foot=t.Body; Lower=f.Lower; Com=f.Pose.Com; Ankle=t.Foot; W=f.Pose.W; ShoeR=f.Pose.Box.FootR;
                ShinCom=f.LowerCom; ShinAnkle=t.Lower; ShinW=f.LowerW; ShinR=f.LowerR; Up=f.Up;
            }
        }
        private readonly List<EndpointPose> _poses=new();
        internal readonly int Seed;
        internal readonly float SeedCeiling;
        internal readonly bool StrongAtSeed;
        internal Lane[] Lanes;
        internal string End;
        internal int FirstStrong, FirstMissingEntry, FirstHeld, FirstReturn, LastLocal;
        private bool _strong;
        private float _expectedBox;
        private int _pendingNative;
        private Rot.Solve _nativeCheck;
        private readonly List<Row> _firstRows=new(),_landmarks=new();
        internal bool Active => End==null;

        internal RightReleasePoseBudget(in Tick t,Frame f,string seedIssue)
        {
            Seed=LastLocal=t.Local; StrongAtSeed=Seq.Strong(t);
            if (StrongAtSeed) FirstStrong=Seed;
            SeedCeiling=RightReleaseVerticalTrace.Ceiling(f);
            if (seedIssue!=null || !float.IsFinite(SeedCeiling)) { End=seedIssue??"MissingComCeiling";return; }
            if (SeedCeiling<RightReleaseDescent.Low) { End="ComTooLowEvenAtBestOrientation";return; }
            Lanes=new Lane[Rot.ShareDivisions+1];
            for(int k=0;k<Lanes.Length;k++) Lanes[k]=new Lane(k,f);
        }

        internal void Observe(in Tick t,Frame f,bool near)
        {
            if (!Active) return;
            LastLocal=t.Local;
            if (_pendingNative!=0)
            {
                if (t.Local!=_pendingNative+1 || f==null || !f.Geometry)
                { Close("MissingAdjacentEndpoint");return; }
                if (!(MathF.Abs(t.BoxMin-_expectedBox)<=LandingFootTraction.LandingMargin) ||
                    !(Rot.NativeCornerError(_nativeCheck,f)<=LandingFootTraction.LandingMargin))
                { Close("NativeEndpointMismatch");return; }
                _pendingNative=0;
                CloseLanes(t,f,near);
                if (!Active) return;
            }
            if (t.Precontact || t.Active || !t.DescentShoe.Free)
            { Close(t.Precontact?"Precontact":t.Active?"Formal":"Constrained");return; }
            string reason=f==null ? "MissingCurrentReceipt" : Rot.VerifyNative(f);
            if (reason!=null) { Close(reason);return; }
            bool pulse=!_strong && t.Local-Seed<Rot.PulseSteps;
            if (!pulse && FirstReturn==0) FirstReturn=t.Local;
            foreach (var l in Lanes)
            {
                if (l.End!=null) continue;
                var issue=Rot.IssueVerified(f,l.State,pulse,l.Share,out l.Solve);
                if (issue!=null) { l.Stop(issue,t.Local);continue; }
                if (pulse) l.PulseSlots++; else l.ReturnSteps++;
                var extra=l.Solve.ExtraTorque.magnitude;
                if (extra>1e-7f) { if(l.FirstExtra==0)l.FirstExtra=t.Local;l.ExtraSteps++; }
                l.PeakTorque=MathF.Max(l.PeakTorque,l.Solve.Torque.magnitude);
                l.PeakExtra=MathF.Max(l.PeakExtra,extra);
                l.ExtraImpulse+=extra*t.Step.Dt;
                l.Pending=true;
                if (_pendingNative==0)
                { _pendingNative=t.Local;_nativeCheck=l.Solve;_expectedBox=f.Issued.Box; }
            }
            if (_pendingNative==0) Close("NoRunningShare");
        }

        private void CloseLanes(in Tick t,Frame f,bool near)
        {
            bool strong=Seq.Strong(t);
            bool firstStrong=strong && FirstStrong==0;
            if (firstStrong) FirstStrong=t.Local;
            bool wasStrong=_strong; _strong|=strong;
            var native=Seq.Five(f.Pose.Box,t.Foot,f.Pose.Box.FootR,f.Up);
            bool same=Seq.SameProbes(t,native);
            bool usable=same && (t.RightIdentity.Reasons & ~(Reject.Center|Reject.Spread))==0;
            bool receipt=t.Entry.Local==t.Local && t.Entry.Floor==t.Floor && float.IsFinite(t.Entry.NativeSole) &&
                MathF.Abs(t.Entry.NativeSole-t.BoxMin)<=FootBoxGeometry.SupportPlaneToleranceMeters;
            bool mismatch=t.Entry.Floor!=0 && !receipt;
            if (strong && !receipt && FirstMissingEntry==0) FirstMissingEntry=t.Local;
            if (strong && receipt && t.Entry.IdentityHeld && FirstHeld==0) FirstHeld=t.Local;
            string stop=!near || !(t.Age>=0f && t.Age<=StanceLoadAdmission.MaxAgeSeconds) ? "SourceCoverageOrAge" :
                !t.Inside ? "OutsideNativeFootprint" : !usable ? "UnverifiedSurfaceOrProbes" : !Seq.Landing(t) || (wasStrong && !strong) ? "GaitExit" :
                mismatch ? "EntryReceiptMismatch" : null;
            int live=0;
            bool keepPose=firstStrong || t.Local==FirstMissingEntry || t.Local==FirstHeld || t.Local-Seed<=Rot.PulseSteps+1;
            foreach (var l in Lanes)
            {
                if (!l.Pending) continue;
                l.Pending=false;
                string invalid=Rot.CloseSolve(l.Solve,f,out l.State);
                if (invalid!=null) { l.Stop(invalid,t.Local);continue; }
                if (l.Share==0) l.State=Rot.State.Native(f);
                var row=Endpoint(t,f,l,same,receipt,strong);
                if (!row.Buffered && l.FirstLoss==0) l.FirstLoss=t.Local;
                if (!row.Identity && l.FirstProbeLoss==0) l.FirstProbeLoss=t.Local;
                if (!row.Envelope && l.FirstEnvelopeLoss==0) l.FirstEnvelopeLoss=t.Local;
                bool fiveSoFar=l.FirstProbeLoss==0 && l.FirstEnvelopeLoss==0;
                bool hard=row.Gap>=FootContactGeometryLimits.AnchorValidityMeters || (t.Foot-t.Lower).magnitude>=FootContactGeometryLimits.AnchorValidityMeters;
                if (stop==null && !hard && l.FirstLoss==0)
                {
                    if (l.Closed==1) { l.FirstFit=t.Local; if (fiveSoFar) l.FirstWithFive=t.Local; }
                    if (!StrongAtSeed && row.Pulse && (t.Local-Seed==Rot.PulseSteps || strong))
                    { l.ThroughPulse=t.Local; if (fiveSoFar) l.ThroughPulseWithFive=t.Local; }
                    if (firstStrong && row.Identity && row.Envelope) l.StrongFit=t.Local;
                }
                // A seed already in strong stance gives one diagnostic issue; it has no preparation lead.
                string end=stop??(StrongAtSeed ? "StrongAtSeedOneStepOnly" : null);
                if (hard) end="HardAnkleGap";
                if (end==null && t.Precontact) end="Precontact";
                if (end==null && strong) end=EvaluateStrong(t,l,ref row);
                if (end==null && (t.Active || !t.DescentShoe.Free)) end=t.Active?"Formal":"Constrained";
                if (end!=null) l.Stop(end,t.Local); else live++;
                if (t.Local-Seed<=Rot.PulseSteps+1) _firstRows.Add(row);
                else if (firstStrong || t.Local==FirstMissingEntry || t.Local==FirstHeld || t.Local==l.FirstLoss ||
                    t.Local==l.FirstJointHold || t.Local==l.FirstTwoReady || t.Local==l.FirstEnvelopeLoss ||
                    t.Local==l.FirstProbeLoss || end!=null) _landmarks.Add(row);
                keepPose |= t.Local==l.FirstJointHold || t.Local==l.FirstTwoReady || end!=null;
            }
            if (keepPose) _poses.Add(new EndpointPose(t,f));
            if (live==0) Close(stop??(StrongAtSeed?"StrongAtSeedOneStepOnly":t.Precontact?"Precontact":t.Active?"Formal":"Compared"));
        }
        private Row Endpoint(in Tick t,Frame f,Lane l,bool same,bool receipt,bool strong)
        {
            var box=f.Pose.Box;
            var foot=l.Share==0 ? t.Foot : Rot.Ankle(f.Pose.Com,t.Foot,box.FootR,l.State.FootR);
            var shin=l.Share==0 ? t.Lower : Rot.Ankle(f.LowerCom,t.Lower,f.LowerR,l.State.LowerR);
            var five=Seq.Five(box,foot,l.State.FootR,f.Up);
            var r=new Row { Local=t.Local,Share=l.Share,NativeBox=t.BoxMin,NativeSpread=t.RightIdentity.Observed?t.RightIdentity.Spread:float.NaN,
                Box=l.Share==0 ? t.BoxMin : RightFootTorqueForecast.Clearance(box,foot,l.State.FootR),Gap=(foot-shin).magnitude,Center=five.Center,Spread=five.Spread,
                ShinShift=(shin-t.Lower).magnitude,Torque=l.Solve.Torque.magnitude,Extra=l.Solve.ExtraTorque.magnitude,Realized=l.Solve.RelativeA,
                ShinImpulse=l.Solve.LowerDeltaImpulse,ShinDeltaW=(l.State.LowerW-f.LowerW).magnitude,
                NativeIdentity=t.QualifiedIdentity,NativeConfirmed=receipt && t.Entry.Confirmed,NativeReady=receipt && t.Entry.LegacyReady,
                Strong=strong,HasEntry=receipt,NativeHeld=receipt && t.Entry.IdentityHeld,Miss=t.Miss,
                Pulse=l.ReturnSteps==0,Identity=same && (t.RightIdentity.Reasons & ~(Reject.Center|Reject.Spread))==0 && five.WithinIdentity,
                Envelope=five.OnPlane && MathF.Abs(five.Center)+five.Spread*.5f<=FootGroundIdentityReading.MaxCenter,
                Inside=FootBoxGeometry.Inside(foot,l.State.FootR,box.Center,box.Half,box.FloorCenter,box.FloorHalf) };
            r.Buffered=r.Inside && r.Box>=RightReleaseDescent.Low && r.Box<=FootContactGeometryLimits.RecoveryMaxGapMeters && r.Gap<=RightReleaseDescent.Radius;
            l.Closed++;l.MinBox=float.IsNaN(l.MinBox)?r.Box:MathF.Min(l.MinBox,r.Box);l.MaxGap=MathF.Max(l.MaxGap,r.Gap);
            l.MaxSpread=MathF.Max(l.MaxSpread,r.Spread);l.MaxLowerShift=MathF.Max(l.MaxLowerShift,r.ShinShift);
            return r;
        }
        private static string EvaluateStrong(in Tick t,Lane l,ref Row r)
        {
            // Same floor and strong sample, first valid sample starts at zero as in the owner.
            bool identity=r.Identity && t.QualifiedIdentity;
            l.IdentitySeconds=identity && l.IdentityLast ? l.IdentitySeconds+t.Step.Dt : 0f;
            l.IdentityLast=identity;
            r.Hold=l.IdentitySeconds;
            if (r.NativeHeld && l.FirstNativeHeld==0) l.FirstNativeHeld=t.Local;
            r.JointHold=r.NativeHeld && t.QualifiedIdentity && r.Identity &&
                l.IdentitySeconds+1e-6f>=FootGaitEvidence.PhaseConfirmSeconds;
            if (r.JointHold && l.FirstJointHold==0) l.FirstJointHold=t.Local;
            if (!r.HasEntry)
            {
                l.MissingEntry++; l.Entry.ReadySamples=0;
                // A real rejection can be followed by a new same-floor receipt. No
                // held time or ready sample is granted by the absent native entry.
                return null;
            }
            var e=t.Entry;e.IdentityHeld=r.JointHold;
            e.LegacyReady &= r.Identity && r.Envelope && t.QualifiedIdentity;
            var d=l.Entry.Observe(e,e.NativeInside && r.Inside,r.Box);
            r.Ready=l.Entry.ReadySamples;
            if (r.Ready>=OrdinaryFootEntry.RequiredGeometrySamples && l.FirstTwoReady==0) l.FirstTwoReady=t.Local;
            if (d==OrdinaryFootEntry.Decision.Miss) return "ConditionalDepthMiss";
            if (d!=OrdinaryFootEntry.Decision.Ordinary) return null;
            if (l.FirstLoss!=0) return "OrdinaryWithPriorMarginLoss";
            l.Qualified=t.Local;return "ConditionalOrdinary";
        }
        internal void Close(string reason)
        {
            if (!Active)return;
            End=reason;
            if (Lanes!=null)
                foreach(var l in Lanes) if (l.End==null) l.Stop(reason,LastLocal);
            _pendingNative=0;
        }

        internal enum Stage { First, FirstWithFive, Pulse, PulseWithFive, Strong, Ordinary }
        internal int Least(Stage stage)
        {
            if (Lanes==null) return -1;
            foreach(var l in Lanes)
            {
                int reached=stage switch { Stage.First=>l.FirstFit,Stage.FirstWithFive=>l.FirstWithFive,Stage.Pulse=>l.ThroughPulse,
                    Stage.PulseWithFive=>l.ThroughPulseWithFive,Stage.Strong=>l.StrongFit,_=>l.Qualified };
                if(reached!=0)return l.Share;
            }
            return -1;
        }
        internal bool NeedNativeInput(int issue,int next)
        {
            if (Lanes==null || issue<Seed || next!=issue+1) return false;
            if (issue==Seed || next==FirstStrong || next==FirstMissingEntry || next==FirstHeld || issue==FirstStrong || issue==FirstHeld || issue==FirstReturn) return true;
            foreach(var l in Lanes)
                if (l.Closed>0 && (next==l.Qualified || next==l.FirstJointHold || next==l.FirstTwoReady ||
                    (next==l.EndLocal && l.End!="RunEnd"))) return true;
            return next<=LastLocal && issue-Seed<Rot.PulseSteps+6;
        }
        private static string Mm(float x)=>RightFormalLoadAudit.Number(1000d*x);
        private static string N(float x)=>RightFormalLoadAudit.Number(x);
        internal void Append(StringBuilder b,int origin)
        {
            b.Append("\nRIGHT_RELEASE_BUDGET_WINDOW_V042230/origin-seed=").Append(origin).Append('|').Append(Seed)
                .Append("/strongAtSeed=").Append(StrongAtSeed).Append("/ceilingMm=").Append(Mm(SeedCeiling)).Append("/sharesDivisor=").Append(Rot.ShareDivisions)
                .Append("/leastFirst-pulse-firstStrong-ordinary=").Append(Least(Stage.First)).Append('|').Append(Least(Stage.Pulse)).Append('|').Append(Least(Stage.Strong)).Append('|').Append(Least(Stage.Ordinary))
                .Append("/leastFirstWithFive-pulseWithFive=").Append(Least(Stage.FirstWithFive)).Append('|').Append(Least(Stage.PulseWithFive))
                .Append("/firstReturn-strong-missingEntry-nativeHeld=").Append(FirstReturn).Append('|').Append(FirstStrong).Append('|').Append(FirstMissingEntry).Append('|').Append(FirstHeld)
                .Append("/end=").Append(End??"Open").Append("/authority=SEPARATE_CONDITIONAL_TRAJECTORIES_NO_CONTACT");
            if (Lanes==null)return;
            foreach(var l in Lanes)
            {
                b.Append("\nRIGHT_RELEASE_BUDGET_SHARE_V042230/origin-seed-share=").Append(origin).Append('|').Append(Seed).Append('|').Append(l.Share)
                    .Append("/pulse-extra-return-closed=").Append(l.PulseSlots).Append('|').Append(l.ExtraSteps).Append('|').Append(l.ReturnSteps).Append('|').Append(l.Closed)
                    .Append("/firstExtra-loss-probeLoss=").Append(l.FirstExtra).Append('|').Append(l.FirstLoss).Append('|').Append(l.FirstProbeLoss)
                    .Append("/firstFiveFit-pulseFiveFit-firstEnvelopeLoss=").Append(l.FirstWithFive).Append('|').Append(l.ThroughPulseWithFive).Append('|').Append(l.FirstEnvelopeLoss)
                    .Append("/firstFit-pulseFit-strongFit-qualified=").Append(l.FirstFit).Append('|').Append(l.ThroughPulse).Append('|').Append(l.StrongFit).Append('|').Append(l.Qualified)
                    .Append("/missingEntries-firstNativeHeld-jointHeld-twoReady=").Append(l.MissingEntry).Append('|').Append(l.FirstNativeHeld).Append('|').Append(l.FirstJointHold).Append('|').Append(l.FirstTwoReady)
                    .Append("/minBox-maxGap-maxSpread-maxShinShiftMm=").Append(Mm(l.MinBox)).Append('|').Append(l.Closed>0?Mm(l.MaxGap):"NA").Append('|').Append(l.Closed>0?Mm(l.MaxSpread):"NA").Append('|').Append(l.Closed>0?Mm(l.MaxLowerShift):"NA")
                    .Append("/peakTorque-peakDeltaTorque-sumAbsDeltaAngularImpulse=").Append(N(l.PeakTorque)).Append('|').Append(N(l.PeakExtra)).Append('|').Append(N(l.ExtraImpulse))
                    .Append("/end-local=").Append(l.End??"Open").Append('|').Append(l.EndLocal);
            }
            foreach(var r in _firstRows)AppendRow(b,origin,r);
            foreach(var r in _landmarks)AppendRow(b,origin,r);
            foreach(var p in _poses)
            {
                b.Append("\nRIGHT_RELEASE_BUDGET_ENDPOINT_V042230/origin-next=").Append(origin).Append('|').Append(p.Local)
                    .Append("/shared-source-foot-lower-floor=").Append(p.Shared).Append('|').Append(p.Source).Append('|').Append(p.Foot).Append('|').Append(p.Lower).Append('|').Append(p.Floor)
                    .Append("/shoeCom-ankle-w-r="); V(b,p.Com).Append('|'); V(b,p.Ankle).Append('|'); V(b,p.W).Append('|'); Q(b,p.ShoeR);
                b.Append("/shinCom-ankle-w-r="); V(b,p.ShinCom).Append('|'); V(b,p.ShinAnkle).Append('|'); V(b,p.ShinW).Append('|'); Q(b,p.ShinR);
                b.Append("/up="); V(b,p.Up);
            }
        }
        private static StringBuilder V(StringBuilder b,Vector3 v) =>
            b.Append(N(v.x)).Append(',').Append(N(v.y)).Append(',').Append(N(v.z));
        private static void Q(StringBuilder b,Quaternion q) =>
            b.Append(N(q.x)).Append(',').Append(N(q.y)).Append(',').Append(N(q.z)).Append(',').Append(N(q.w));
        private static void AppendRow(StringBuilder b,int origin,in Row r)
        {
            b.Append("\nRIGHT_RELEASE_BUDGET_STEP_V042230/origin-next-share=").Append(origin).Append('|').Append(r.Local).Append('|').Append(r.Share)
                .Append("/nativeBox-trialBox-gapMm=").Append(Mm(r.NativeBox)).Append('|').Append(Mm(r.Box)).Append('|').Append(Mm(r.Gap))
                .Append("/nativeSpread-trialCenter-trialSpreadMm=").Append(Mm(r.NativeSpread)).Append('|').Append(Mm(r.Center)).Append('|').Append(Mm(r.Spread))
                .Append("/inside-buffered-identity-envelope=").Append(r.Inside).Append('|').Append(r.Buffered).Append('|').Append(r.Identity).Append('|').Append(r.Envelope)
                .Append("/strong-receipt-nativeHeld-jointHeld-ready-nativeMiss=").Append(r.Strong).Append('|').Append(r.HasEntry).Append('|').Append(r.NativeHeld).Append('|').Append(r.JointHold).Append('|').Append(r.Ready).Append('|').Append(r.Miss)
                .Append("/nativeIdentity-confirmed-ready-projectedJointIdentityMs=").Append(r.NativeIdentity).Append('|').Append(r.NativeConfirmed).Append('|').Append(r.NativeReady).Append('|').Append(Mm(r.Hold))
                .Append("/pulse-tau-extra-relA-shinShiftMm=").Append(r.Pulse).Append('|').Append(N(r.Torque)).Append('|').Append(N(r.Extra)).Append('|').Append(N(r.Realized)).Append('|').Append(Mm(r.ShinShift)).Append("/deltaShinW-deltaShinImpulseXYZ=").Append(N(r.ShinDeltaW)).Append('|'); V(b,r.ShinImpulse);
        }
    }
}
