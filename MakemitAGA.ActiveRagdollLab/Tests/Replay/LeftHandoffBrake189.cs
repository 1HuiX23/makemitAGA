using System;
using System.Globalization;
using System.Text;
using UnityEngine;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffAudit;
using Height = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffHeight;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // Historical v189 same-state comparison against the recorded height controller.
    internal static partial class LeftHandoffBrake
    {
        internal enum Status { Complete, NoOrdinary, Censored, FormalEvidence, Input, PeerActive, NativeReceipt,
            Budget, HardGap, SoleBand, Clock, Identity, Callback }
        internal struct Trial
        {
            internal Decision Choice;
            internal Height.Offset Lower;
            internal Vector3 BaseGap, BaseKnee, Gap, Knee;
            internal float KneeY, FootY, ParentComp, FootAmendment, DeltaA, DeltaV, UnbrakedGapY, Min, Pred;
            internal float RawKneeNorm, RawFootNorm;
        }
        internal struct Read
        {
            internal float XZ, BaseY, TrialY, BaseGap, Gap, Knee, Min, Pred;
            internal bool BaseGate, Gate, BaseStrict, Strict;
        }
        internal struct Outcome
        {
            internal Status State;
            internal bool NativeJoined, BaseGate, Gate, BaseStrict, Strict, Changed;
            internal int Commands, Reads;
        }
        private static Vector3 WithY(Vector3 v,float y) { v.y=y; return v; }
        private static bool Within(Vector3 v,float cap) => HipPointPairMobility.V(v) && v.magnitude<=cap+.00001f;
        private static bool InBand(float y,float low) => y>=low && y<=StanceLoadAdmission.MaxGapMeters;
        private static bool FreePeer(in Height.Peer p) => !p.Foot.Active && !p.Foot.Precontact && !p.Loaded && !p.Normal;
        private static bool Evidence(in Audit.Row r) => r.Formal && r.HasLiveLoad && r.Frame.CurrentGait && r.Strong &&
            r.Gait.Hits==5 && r.Gait.Same && r.Gait.Surface==r.Authorized && r.Gate!=null &&
            (r.Phase==Audit.Phase.Ordinary ? r.Base=="AWAIT_FRESH_FORMAL_CALLBACK" :
                r.Phase==Audit.Phase.Formal && r.Base=="READY" && r.Geometry=="GATE");
        private static bool Same(Vector3 a,Vector3 b) => a.x==b.x && a.y==b.y && a.z==b.z;
        private static bool Recorded(in Height.Law k,Vector3 before,Vector3 net,float cap) =>
            Same(before,k.Issued) && net.x==before.x && net.z==before.z && k.Cap==cap && Within(net,cap) &&
            k.Raw.magnitude<=k.Selected && Within(k.Raw,cap);

        // Only the PRE inputs and the preceding simulated Lower state enter this decision.
        // The future geometry, callback, load schedule and native impulse are not predictors.
        internal static Status Issue(in Audit.Row r,in Trial previous,out Trial t,float aim=Height.GuardGap)
        {
            t=default;
            if (!Evidence(r)) return Status.FormalEvidence;
            if (Height.Check(r,true)!=Height.Status.Captured) return Status.Input;
            var h=r.Height; var k=h.Knee; var a=h.Ankle; var d=r.Actuation;
            if (!FreePeer(h.Right)) return Status.PeerActive;
            if (d.Policy!=LeftHandoffActuation.Mode.Height || !d.Planned || !d.Known || d.Input!=Height.Status.Captured ||
                (d.State!=LeftHandoffActuation.Result.Applied && d.State!=LeftHandoffActuation.Result.Unchanged) ||
                !Recorded(k,d.KneeBase,d.KneeNet,d.KneeCap) || !Recorded(a,d.FootBase,d.FootNet,d.FootCap))
                return Status.NativeReceipt;

            float dt=r.Frame.Step.Dt, damping=Mathf.Max(0f,1f-k.Drag*dt);
            float kr=damping*dt*dt, ar=Mathf.Max(0f,1f-a.Drag*dt)*dt*dt;
            if (!(kr>0f && ar>0f)) return Status.Input;
            var old=previous.Lower;
            float footDy=(d.FootNet.y-a.Issued.y)*ar, kneeDy=(d.KneeNet.y-k.Issued.y)*kr;
            t.Min=h.FreeSole+footDy; t.Pred=h.FreeProjected+2f*footDy;
            if (!InBand(t.Min,0f) || !InBand(t.Pred,0f) || !float.IsFinite(d.NextMin) || !float.IsFinite(d.NextPred) ||
                MathF.Abs(t.Min-d.NextMin)>.000001f || MathF.Abs(t.Pred-d.NextPred)>.000001f) return Status.SoleBand;
            t.BaseGap=WithY(h.FreeDelta,h.FreeDelta.y+footDy-kneeDy);
            t.BaseKnee=WithY(h.FreeKnee,h.FreeKnee.y+kneeDy);
            if (WithY(r.Delta,r.Delta.y-old.Y).magnitude>=a.Hard ||
                WithY(h.KneeGap,h.KneeGap.y+old.Y).magnitude>=k.Hard) return Status.HardGap;

            // A different Lower state changes both the native knee feedback and the shoe's
            // parent feed-forward. Offset the latter in the same actuator's net command.
            float rawKnee=k.Raw.y-k.Kp*old.Y-k.Kd*old.V;
            t.ParentComp=a.Kp*old.Y+a.Kd*old.V+previous.DeltaV/dt;
            float rawAnkle=a.Raw.y+t.ParentComp;
            t.RawKneeNorm=WithY(k.Raw,rawKnee).magnitude;
            t.RawFootNorm=WithY(a.Raw,rawAnkle).magnitude;
            if (!(t.RawKneeNorm<=k.Cap+.00001f && t.RawFootNorm<=a.Cap+.00001f)) return Status.Budget;
            t.FootY=d.FootNet.y; t.FootAmendment=t.FootY-rawAnkle;
            float hard=k.Hard-.000001f;
            if (XZ2(t.BaseKnee)>=hard*hard) return Status.HardGap;
            float kneeRoom=VerticalRoom(hard,t.BaseKnee);
            float coast=old.Advance(0f,dt,damping).Y;
            float lo=Mathf.Max(-k.LimitY,d.KneeNet.y+(-kneeRoom-t.BaseKnee.y-coast)/kr);
            float hi=Mathf.Min( k.LimitY,d.KneeNet.y+( kneeRoom-t.BaseKnee.y-coast)/kr);
            if (!(lo<=hi)) return Status.HardGap;
            float room=VerticalRoom(Height.GuardGap,t.BaseGap);
            float unbraked=d.KneeNet.y;
            if (old.Y!=0f || old.V!=0f || previous.DeltaV!=0f)
            {
                float rawGap=t.BaseGap.y-old.Advance(rawKnee-d.KneeNet.y,dt,damping).Y;
                unbraked=Mathf.Clamp(rawKnee+Mathf.Max(0f,(rawGap-room)/kr),lo,hi);
            }
            t.UnbrakedGapY=t.BaseGap.y-old.Advance(unbraked-d.KneeNet.y,dt,damping).Y;
            t.Choice=ChooseKneeY(WithY(t.BaseGap,t.UnbrakedGapY),unbraked,kr,lo,hi,aim,out float chosen);
            t.KneeY=chosen; t.DeltaA=chosen-d.KneeNet.y;
            t.Lower=old.Advance(t.DeltaA,dt,damping); t.DeltaV=t.Lower.V-old.V;
            t.Gap=WithY(t.BaseGap,t.BaseGap.y-t.Lower.Y); t.Knee=WithY(t.BaseKnee,t.BaseKnee.y+t.Lower.Y);
            if (!Within(WithY(k.Issued,chosen),k.Cap)) return Status.Budget;
            if (!(t.Knee.magnitude<k.Hard && t.Gap.magnitude<a.Hard)) return Status.HardGap;
            return Status.Complete;
        }

        // from's own solve must close unloaded with a readable zero callback. to is a PRE.
        // A first full load scheduled for to's upcoming solve is allowed only at the endpoint.
        internal static Status ReadNext(in Audit.Row from,in Audit.Row to,in Trial t,bool endpoint,out Read value)
        {
            value=default;
            if (!to.Frame.Follows(from.Frame) || from.Next!=to.Frame.Local || from.Origin!=to.Origin) return Status.Clock;
            if (!from.Hit || from.Nonzero!=0 || from.Unread!=0 || from.Exit!=0) return Status.Callback;
            if (to.Phase!=Audit.Phase.Formal || !Evidence(to)) return Status.FormalEvidence;
            if (Height.Check(to,false,endpoint)!=Height.Status.Captured) return Status.Input;
            var a=from.Height; var b=to.Height;
            if (!FreePeer(b.Right)) return Status.PeerActive;
            if (a.Lower!=b.Lower || a.Hips.Parent!=b.Hips.Parent || a.Hips.Left!=b.Hips.Left || a.Hips.Right!=b.Hips.Right ||
                !b.Right.Foot.Follows(a.Right.Foot)) return Status.Identity;
            var gap=WithY(to.Delta,to.Delta.y-t.Lower.Y);
            value.XZ=Mathf.Sqrt(XZ2(to.Delta)); value.BaseY=to.Delta.y; value.TrialY=gap.y;
            value.BaseGap=to.Delta.magnitude; value.Gap=gap.magnitude;
            value.Knee=WithY(b.KneeGap,b.KneeGap.y+t.Lower.Y).magnitude;
            value.Min=to.Min; value.Pred=to.Pred;
            if (!(value.Gap<a.Ankle.Hard && value.Knee<a.Knee.Hard && value.BaseGap<a.Ankle.Hard && b.KneeGap.magnitude<a.Knee.Hard))
                return Status.HardGap;
            bool admitted=InBand(value.Min,-StanceLoadAdmission.MaxPenetrationMeters) && InBand(value.Pred,-StanceLoadAdmission.MaxPenetrationMeters);
            bool clear=InBand(value.Min,0f) && InBand(value.Pred,0f);
            value.BaseGate=admitted && value.BaseGap<=StanceLoadAdmission.MaxAnchorMeters;
            value.Gate=admitted && value.Gap<=StanceLoadAdmission.MaxAnchorMeters;
            value.BaseStrict=clear && value.BaseGap<=Height.GuardGap;
            value.Strict=clear && value.Gap<=Height.GuardGap;
            return Status.Complete;
        }

        private static string N(float v) => float.IsFinite(v) ? v.ToString("G8",CultureInfo.InvariantCulture) : "NA";
        private static string Mm(float v) => N(v*1000f);
        private static string Mm3(Vector3 v) => Mm(v.x)+"|"+Mm(v.y)+"|"+Mm(v.z);

        internal static Outcome AppendWindow(StringBuilder log,int origin,int handoff,Audit.Row[] rows,int count,int omitted,string end,float aim=Height.GuardGap)
        {
            var result=new Outcome { State=handoff>0 ? Status.Censored : Status.NoOrdinary };
            int start=-1;
            for (int i=0;i<count;i++)
            {
                ref var r=ref rows[i];
                if (handoff>0 && r.Phase==Audit.Phase.Ordinary && r.Frame.Local==handoff && r.Origin==origin) start=i;
                // Native-only evidence. This is never copied into the simulated candidate.
                result.NativeJoined |= r.Origin==origin && r.Formal && r.HasLiveLoad && r.LiveLoaded && r.GateEligible &&
                    r.Loads==Audit.Load.Full && r.Authorized!=0 && r.Authorized==r.Frame.Floor &&
                    r.Next==r.Frame.Local+1 && r.Hit && r.Nonzero>0 && float.IsFinite(r.Impulse);
            }
            bool baseGate=true, gate=true, baseStrict=true, strict=true;
            Trial before=default;
            for (int j=0;start>=0 && j<2;j++)
            {
                int i=start+j;
                if (i>=count) { result.State=Status.Censored; break; }
                ref var r=ref rows[i];
                var state=Issue(r,before,out var t,aim);
                log.Append("\nLEFT_HANDOFF_BRAKE_PRE_V041890/origin=").Append(origin).Append("/local=").Append(r.Frame.Local)
                    .Append("/dt=").Append(N(r.Frame.Step.Dt)).Append("/issue=").Append(state)
                    .Append("/heightCheck=").Append(Height.Check(r,true)).Append("/native=").Append(r.Actuation.State);
                if (r.Height.State==Height.Status.Captured)
                    log.Append("/freeFootMinusLowerXYZmm=").Append(Mm3(r.Height.FreeDelta))
                        .Append("/freeLowerMinusUpperXYZmm=").Append(Mm3(r.Height.FreeKnee));
                if (state==Status.Budget || state==Status.Complete)
                    log.Append("/trialRawKneeNorm-footNorm=").Append(N(t.RawKneeNorm)).Append('|').Append(N(t.RawFootNorm))
                        .Append("/baseKneeCap-footCap=").Append(N(r.Height.Knee.Cap)).Append('|').Append(N(r.Height.Ankle.Cap));
                if (state!=Status.Complete) { result.State=state; break; }
                result.Commands++; result.Changed |= t.DeltaA!=0f;
                log.Append("/decision=").Append(t.Choice).Append("/baseNextAnkleXYZmm=").Append(Mm3(t.BaseGap)).Append("/baseNextKneeXYZmm=").Append(Mm3(t.BaseKnee))
                    .Append("/unbrakedNextAnkleYmm=").Append(Mm(t.UnbrakedGapY)).Append("/trialNextAnkleXYZmm=").Append(Mm3(t.Gap))
                    .Append("/trialNextKneeXYZmm=").Append(Mm3(t.Knee)).Append("/baseKneeY-trialKneeY-footY=")
                    .Append(N(r.Actuation.KneeNet.y)).Append('|').Append(N(t.KneeY)).Append('|').Append(N(t.FootY))
                    .Append("/deltaA-parentChangeA-footAmendA=").Append(N(t.DeltaA)).Append('|').Append(N(t.ParentComp)).Append('|').Append(N(t.FootAmendment))
                    .Append("/lowerDeltaMm-Mps=").Append(Mm(t.Lower.Y)).Append('|').Append(N(t.Lower.V))
                    .Append("/trialKneeNorm-footNorm=").Append(N(WithY(r.Actuation.KneeNet,t.KneeY).magnitude)).Append('|').Append(N(r.Actuation.FootNet.magnitude))
                    .Append("/soleMin-predMm=").Append(Mm(t.Min)).Append('|').Append(Mm(t.Pred));
                if (i+1>=count) { result.State=Status.Censored; break; }
                ref var next=ref rows[i+1];
                state=ReadNext(r,next,t,j==1,out var read);
                log.Append("\nLEFT_HANDOFF_BRAKE_READ_V041890/origin=").Append(origin).Append("/from-to=").Append(r.Frame.Local).Append('|').Append(next.Frame.Local)
                    .Append("/state=").Append(state);
                if (state!=Status.Complete) { result.State=state; break; }
                result.Reads++;
                log.Append("/measuredBaseXYZmm=").Append(Mm3(next.Delta)).Append("/forecastErrorBaseXYZmm=").Append(Mm3(next.Delta-t.BaseGap))
                    .Append("/xzMm=").Append(Mm(read.XZ)).Append("/measuredXZ=")
                    .Append(read.XZ>StanceLoadAdmission.MaxAnchorMeters ? "OVER_GATE" : read.XZ>Height.GuardGap ? "OVER_GUARD" : "IN_GUARD")
                    .Append("/baseY-trialYmm=").Append(Mm(read.BaseY)).Append('|').Append(Mm(read.TrialY))
                    .Append("/baseGap-trialGap-trialKneeMm=").Append(Mm(read.BaseGap)).Append('|').Append(Mm(read.Gap)).Append('|').Append(Mm(read.Knee))
                    .Append("/soleMin-predMm=").Append(Mm(read.Min)).Append('|').Append(Mm(read.Pred))
                    .Append("/base5-trial5-baseStrict-trialStrict=").Append(read.BaseGate).Append('|').Append(read.Gate).Append('|').Append(read.BaseStrict).Append('|').Append(read.Strict);
                baseGate &= read.BaseGate; gate &= read.Gate; baseStrict &= read.BaseStrict; strict &= read.Strict;
                before=t;
            }
            if (result.Reads==2)
            { result.State=Status.Complete; result.BaseGate=baseGate; result.Gate=gate; result.BaseStrict=baseStrict; result.Strict=strict; }
            bool complete=result.State==Status.Complete;
            log.Append("\nLEFT_HANDOFF_BRAKE_WINDOW_V041890/origin=").Append(origin).Append("/handoff=").Append(handoff)
                .Append("/state=").Append(result.State).Append("/issued-read=").Append(result.Commands).Append('|').Append(result.Reads)
                .Append("/changedDuringIssued=").Append(result.Changed).Append("/observedNativeJoined=").Append(result.NativeJoined)
                .Append("/pairBase5-trial5-baseStrict-trialStrict=");
            if (complete) log.Append(result.BaseGate).Append('|').Append(result.Gate).Append('|').Append(result.BaseStrict).Append('|').Append(result.Strict);
            else log.Append("NA");
            log.Append("/aimMm=").Append(Mm(aim)).Append("/tailEnd-omitted=").Append(end).Append('|').Append(omitted);
            return result;
        }
    }
}
