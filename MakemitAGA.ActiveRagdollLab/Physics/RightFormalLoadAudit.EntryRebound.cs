using System;
using System.Text;
using Height = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffHeight;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class RightFormalLoadAudit
    {
        private readonly bool _entryRebound;
        private const int ReboundPrefix=6;

        internal static bool EntryInBand(float min,float predicted) =>
            RightNearGroundCandidate.InBand(min) && RightNearGroundCandidate.InBand(predicted);

        // The entry producer reads the authorized floor before its first callback. Only the
        // original PRE can use that reading. Later solves require fresh gate or observer geometry.
        private static bool ReboundGeometry(in Step s,bool atOrigin=false) => s.Frame.ClockValid && s.Formal && s.Authorized!=0 &&
            s.Authorized==s.Frame.Floor && !s.GeometryReadFault && (s.Geometry is "GATE" or "OBSERVER" || (atOrigin && s.Geometry=="ENTRY")) &&
            float.IsFinite(s.Min) && float.IsFinite(s.Pred);

        private void AppendReboundStep(StringBuilder b,int entry,int index,in Step s,Step? next)
        {
            b.Append("\nRIGHT_CALLBACK_REBOUND_STEP_V042300/entry-local=").Append(entry).Append('|').Append(s.Frame.Local)
                .Append("/shared-source=").Append(s.Frame.Step.Sequence).Append('|').Append(s.Frame.Source.Sequence)
                .Append("/min-projected-gapMm=").Append(Mm(s.Min)).Append('|').Append(Mm(s.Pred)).Append('|').Append(Mm(s.Frame.Gap))
                .Append("/base-gate-ready=").Append(s.Base??"NA").Append('|').Append(s.Gate??"NA").Append('|').Append(s.Gate!=null ? s.Ready.ToString() : "NA")
                .Append("/strong-identity-five-inside=").Append(s.Strong).Append('|').Append(s.Identity).Append('|').Append(s.FivePoints).Append('|').Append(s.Inside)
                .Append("/receipt-write=").Append(FormalReceipt(s)).Append('|').Append(s.ShoeWriteAttempt);
            if (_near==null) return;
            ref var captured=ref _near[index];
            ref var input=ref captured.Input;
            if (s.ShoeWriteAttempt || !captured.Captured || !captured.Parts.FootKnown || input.State!=Height.Status.Captured ||
                input.Local!=s.Frame.Local || input.Foot!=s.Frame.Body || !input.Step.Matches(s.Frame.Step) || !input.Source.Matches(s.Frame.Source)) return;
            b.Append("/coast-tether-cornerMm=").Append(Mm(captured.Parts.FootCoast)).Append('|').Append(Mm(captured.Parts.FootTether)).Append('|').Append(Mm(captured.Parts.SoleRotation))
                .Append("/spring-damper-parent-cap-otherMm=");
            captured.Parts.AnkleY.Append(b,1000f);
            b.Append("/issuedNext-min-projectedMm=").Append(Mm(input.FreeSole)).Append('|').Append(Mm(input.FreeProjected));
            if (next.HasValue) b.Append("/measuredNext-minusIssuedMm=").Append(Mm(next.Value.Min-input.FreeSole)).Append('|').Append(Mm(next.Value.Pred-input.FreeProjected));
        }

        // Only the first pair defines a rebound. The following readings and sealed ground
        // receipts describe its course independently, including entries that recover unaided.
        private void AppendEntryRebounds(StringBuilder b)
        {
            int ordinary=0, unknownEntry=0, inBand=0, missingNext=0, releasedBeforeNext=0, high=0, joined=0;
            for (int j=0;j<_count;j++)
            {
                ref var w=ref _windows[j];
                if (w.Kind!=Start.Ordinary || w.Motion!="STEADY") continue;
                ordinary++;
                int start=j*DetailLimit, count=Math.Min(w.Seen,DetailLimit);
                ref var first=ref _details[start];
                if (count==0 || !RightFirstReadyRescue.Same(first.Frame,w.First) || !ReboundGeometry(first,atOrigin:true))
                { unknownEntry++; continue; }
                if (!EntryInBand(first.Min,first.Pred)) continue;
                inBand++;
                if (count==1 && first.Next>0 && first.Next==w.Boundary.Frame.Local && w.Boundary.Frame.Follows(first.Frame) && !w.Boundary.Formal)
                { releasedBeforeNext++; continue; }
                if (count<2 || first.Next!=_details[start+1].Frame.Local || !_details[start+1].Frame.Follows(first.Frame) ||
                    !ReboundGeometry(_details[start+1]))
                { missingNext++; continue; }
                ref var second=ref _details[start+1];
                if (second.Min<=StanceLoadAdmission.MaxGapMeters && second.Pred<=StanceLoadAdmission.MaxGapMeters) continue;
                high++;
                if (w.Joined>0) joined++;
                int returned=0, logged=0;
                for (int k=0;k<count && k<=ReboundPrefix;k++)
                {
                    ref var step=ref _details[start+k];
                    if (!ReboundGeometry(step,atOrigin:k==0) || (k>0 && (_details[start+k-1].Next!=step.Frame.Local || !step.Frame.Follows(_details[start+k-1].Frame)))) break;
                    if (k>0 && returned==0 && EntryInBand(step.Min,step.Pred)) returned=step.Frame.Local;
                    Step? next=null;
                    if (k+1<count && step.Next==_details[start+k+1].Frame.Local && _details[start+k+1].Frame.Follows(step.Frame) &&
                        ReboundGeometry(_details[start+k+1])) next=_details[start+k+1];
                    AppendReboundStep(b,w.First.Local,start+k,step,next);
                    logged++;
                    if (step.Joined) break;
                }
                b.Append("\nRIGHT_CALLBACK_REBOUND_WINDOW_V042300/entry=").Append(w.First.Local)
                    .Append("/epoch-root-foot-floor=").Append(w.First.Step.Epoch).Append('|').Append(w.First.Root).Append('|').Append(w.First.Body).Append('|').Append(w.First.Floor)
                    .Append("/firstReceipt=").Append(FormalReceipt(first)).Append("/riseMm=").Append(Mm(second.Min-first.Min))
                    .Append("/prefix-read-returnedInBand=").Append(logged).Append('|').Append(returned)
                    .Append("/firstReady-firstJoined-joinedSteps-signedNs=").Append(w.FirstReady).Append('|').Append(w.FirstJoined).Append('|').Append(w.Joined).Append('|').Append(w.Joined>0 ? Number(w.JoinedImpulse) : "NA")
                    .Append("/anyPhysicalShoeWrite=").Append(w.AnyRightWrite).Append("/end=").Append(w.End??"OPEN").Append('|').Append(w.EndLocal).Append("/outcome=").Append(Outcome(w));
            }
            b.Append("\nRIGHT_CALLBACK_REBOUND_SUMMARY_V042300/ordinary-unknownEntry-inBand-missingNext-rebound-joined=")
                .Append(ordinary).Append('|').Append(unknownEntry).Append('|').Append(inBand).Append('|').Append(missingNext).Append('|').Append(high).Append('|').Append(joined)
                .Append("/releasedBeforeNext=").Append(releasedBeforeNext).Append("/formalWindowsDropped=").Append(_dropped).Append("/authority=READ_ONLY");
        }
    }
}
