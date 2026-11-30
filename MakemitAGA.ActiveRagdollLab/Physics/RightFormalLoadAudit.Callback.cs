using System;
using System.Text;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // Preserve the unclamped terms and the actual vector cap. Another owner can later
    // publish a net tether for this step, so give that difference its own column.
    internal struct RightCallbackAnkle
    {
        internal bool Known;
        internal float Spring, Damper, Transport, Limit, Other;
        internal static RightCallbackAnkle Read(in RightAnkleLandingSequence.Tether cmd,int local,float netY,float scale)
        {
            var v=cmd.VerticalTerms;
            float raw=cmd.Raw.y, sum=(v.x+v.y)+v.z;
            if (local<=0 || cmd.IssuedLocal!=local || !float.IsFinite(scale) || scale<0f ||
                !float.IsFinite(raw) || !float.IsFinite(sum) || !float.IsFinite(cmd.BaselineAppliedY) ||
                !float.IsFinite(netY) || MathF.Abs(raw-sum)>1e-5f*MathF.Max(1f,MathF.Abs(raw))) return default;
            return new RightCallbackAnkle { Known=true, Spring=v.x*scale, Damper=v.y*scale, Transport=v.z*scale,
                Limit=(cmd.BaselineAppliedY-raw)*scale, Other=(netY-cmd.BaselineAppliedY)*scale };
        }
        internal void Append(StringBuilder b,float units)
        {
            if (!Known) { b.Append("NA"); return; }
            b.Append(RightFormalLoadAudit.Number(Spring*units)).Append('|').Append(RightFormalLoadAudit.Number(Damper*units))
                .Append('|').Append(RightFormalLoadAudit.Number(Transport*units)).Append('|').Append(RightFormalLoadAudit.Number(Limit*units))
                .Append('|').Append(RightFormalLoadAudit.Number(Other*units));
        }
    }

    internal sealed partial class RightLandingPhaseAudit
    {
        private void RememberApproach(in Frame entry)
        {
            _active.OrdinaryEntry=entry;
            // Either foot can visit this PRE first. Never use an earlier window or skip a gap.
            bool atEntry=RightFirstReadyRescue.Same(_last.Frame,entry);
            if (atEntry) _active.EntryPose=_last;
            var prior=atEntry ? _previous : _last;
            if (!entry.Follows(prior.Frame)) return;
            _active.BeforeEntry=prior;
            var issued=atEntry ? _preceding : _issued;
            if (RightFirstReadyRescue.Same(issued.Frame,prior.Frame)) _active.BeforeCommand=issued;
        }

        internal void AppendApproach(StringBuilder b,int origin,in Frame entry)
        {
            b.Append("\nRIGHT_CALLBACK_APPROACH_V042090/left-entry=").Append(origin).Append('|').Append(entry.Local);
            for (int j=0;j<_count;j++)
            {
                var w=_windows[j];
                if (w.Origin!=origin || !RightFirstReadyRescue.Same(w.OrdinaryEntry,entry)) continue;
                AppendPose(b,"/before=",w.BeforeEntry);
                AppendPose(b,"/entry=",w.EntryPose);
                b.Append("/beforeShoe-knee-commonAy=");
                if (!w.BeforeCommand.Frame.ClockValid) { b.Append("NA"); return; }
                var cmd=w.BeforeCommand.TethersAndCommon;
                b.Append(N(cmd.x)).Append('|').Append(N(cmd.y)).Append('|').Append(N(cmd.z));
                b.Append("/shoeSpring-damper-parent-cap-otherAy="); w.BeforeCommand.AnkleY.Append(b,1f);
                return;
            }
            b.Append("/before=NA/entry=NA/beforeShoe-knee-commonAy=NA");
        }
        private static void AppendPose(StringBuilder b,string name,in Point p)
        {
            b.Append(name);
            if (!p.Frame.ClockValid) { b.Append("NA"); return; }
            b.Append(p.Frame.Local).Append('|').Append(p.Frame.Source.Sequence).Append('|').Append(Mm(p.Frame.Age))
                .Append('|').Append(Mm(p.RawSole)).Append('|').Append(Mm(p.GoalSole)).Append('|').Append(Mm(p.Sole))
                .Append('|').Append(Mm(p.HipReferenceBias)).Append('|').Append(Mm(p.HipBias))
                .Append('|').Append(Mm(p.KneeGoalBias)).Append('|').Append(Mm(p.KneeBias))
                .Append('|').Append(Mm(p.Lower-p.SourceAnkle)).Append('|').Append(Mm(p.Shoe-p.SourceAnkle));
        }
    }

    internal sealed partial class RightFormalLoadAudit
    {
        private static string FormalReceipt(in Step s)
        {
            if (s.Next<=0) return "Unclosed";
            if (s.Exit>0 || s.Rejected>0 || s.Unread>0) return "Ambiguous";
            if (!s.HasReading) return "NoMatchingReading";
            if (s.Joined) return "Joined";
            if (s.Nonzero>0) return s.Impulse==0d ? "NetZero" : "Nonzero";
            return "Zero";
        }

        private void AppendCallbackWindow(StringBuilder b,int left,int index)
        {
            ref var w=ref _windows[index];
            int start=index*DetailLimit, count=Math.Min(w.Seen,DetailLimit);
            b.Append("\nRIGHT_CALLBACK_WINDOW_V042090/left-entry=").Append(left).Append('|').Append(w.First.Local)
                .Append("/epoch-root-body-floor-continuity=").Append(w.First.Step.Epoch).Append('|').Append(w.First.Root)
                .Append('|').Append(w.First.Body).Append('|').Append(w.First.Floor).Append('|').Append(w.First.Continuity)
                .Append("/firstCallback-ready-eligible-full-joined=").Append(w.FirstCallback).Append('|').Append(w.FirstReady)
                .Append('|').Append(w.FirstEligible).Append('|').Append(w.FirstFull).Append('|').Append(w.FirstJoined)
                .Append("/firstBaseReady=").Append(w.FirstBaseReady)
                .Append("/joinedSteps-signedNs=").Append(w.Joined).Append('|').Append(w.Joined>0 ? Number(w.JoinedImpulse) : "NA")
                .Append("/outcome=").Append(Outcome(w)).Append("/end-local=").Append(w.End ?? "OPEN").Append('|').Append(w.EndLocal)
                .Append("/anyShoeWrite=").Append(w.AnyRightWrite)
                .Append("/prefixTruncated=").Append(w.Seen>count && (w.FirstJoined==0 || w.FirstJoined>_details[start+count-1].Frame.Local));
            LandingPhase.AppendApproach(b,left,w.First);
            for (int n=0;n<count;n++)
            {
                ref var s=ref _details[start+n];
                if (!s.Frame.ClockValid || w.FirstJoined>0 && s.Frame.Local>w.FirstJoined) break;
                Step next=n+1<count ? _details[start+n+1] : w.Boundary;
                bool adjacent=s.Next>0 && s.Next==next.Frame.Local && next.Frame.Follows(s.Frame);
                b.Append("\nRIGHT_CALLBACK_STEP_V042090/entry-local-shared-source=").Append(w.First.Local).Append('|').Append(s.Frame.Local)
                    .Append('|').Append(s.Frame.Step.Sequence).Append('|').Append(s.Frame.Source.Sequence)
                    .Append("/dt-ageMs=").Append(Mm(s.Frame.Step.Dt)).Append('|').Append(Mm(s.Frame.Age))
                    .Append("/base-gate-ready-mask=").Append(s.Base??"NA").Append('|').Append(s.Gate??"NA").Append('|').Append(s.Gate==null ? "NA" : s.Ready.ToString())
                    .Append('|').Append(s.LoadsKnown ? ((int)s.Loads).ToString() : "NA")
                    .Append("/min-pred-gapY-gapXZmm=").Append(Mm(s.Min)).Append('|').Append(Mm(s.Pred))
                    .Append('|').Append(Mm(s.GapY)).Append('|').Append(Mm(s.GapXZ))
                    .Append("/receipt-enter-stay-exit-unread-rejected-nonzero-Ns=").Append(FormalReceipt(s)).Append('|').Append(s.Enter)
                    .Append('|').Append(s.Stay).Append('|').Append(s.Exit).Append('|').Append(s.Unread).Append('|').Append(s.Rejected)
                    .Append('|').Append(s.Nonzero).Append('|').Append(s.HasReading ? Number(s.Impulse) : "NA")
                    .Append("/next-min-pred-gapMm=");
                if (adjacent) b.Append(next.Frame.Local).Append('|').Append(Mm(next.Min)).Append('|').Append(Mm(next.Pred)).Append('|').Append(Mm(next.Frame.Gap));
                else b.Append("NA");
                if (adjacent) b.Append("/nextShared-source-ageMs=").Append(next.Frame.Step.Sequence).Append('|').Append(next.Frame.Source.Sequence).Append('|').Append(Mm(next.Frame.Age));
                b.Append("/shoeWriteAttempt=").Append(s.ShoeWriteAttempt);
                var sample=_near==null ? default : _near[start+n];
                var i=sample.Input; var p=sample.Parts;
                bool match=sample.Captured && s.Frame.Local==i.Local && s.Frame.Step.Matches(i.Step) &&
                    s.Frame.Source.Matches(i.Source) && s.Frame.Body==i.Foot;
                b.Append("/forecast=").Append(match ? i.State.ToString() : "Missing");
                if (!match) continue;
                b.Append("/upper-shin-shoe=").Append(i.Upper).Append('|').Append(i.Lower).Append('|').Append(i.Foot);
                if (!p.FootKnown || s.ShoeWriteAttempt) continue;
                b.Append("/shoeCoast-tether-cornerMm=").Append(Mm(p.FootCoast)).Append('|').Append(Mm(p.FootTether)).Append('|').Append(Mm(p.SoleRotation))
                    .Append("/spring-damper-parent-cap-otherMm=");
                p.AnkleY.Append(b,1000f);
                b.Append("/free-nextMinusFreeMm=").Append(Mm(i.FreeSole)).Append('|').Append(adjacent ? Mm(next.Min-i.FreeSole) : "NA");
                if (p.LowerKnown) b.Append("/shinCoast-common-spring-damper-parent-rotationMm=").Append(Mm(p.LowerCoast)).Append('|')
                    .Append(Mm(p.LowerCommon)).Append('|').Append(Mm(p.LowerSpring)).Append('|').Append(Mm(p.LowerDamper))
                    .Append('|').Append(Mm(p.LowerFeedforward)).Append('|').Append(Mm(p.LowerRotation));
            }
        }
    }
}
