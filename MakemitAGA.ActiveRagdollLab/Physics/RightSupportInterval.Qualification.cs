using System.Text;
using View = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace.View;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class RightSupportInterval
    {
        // The native first-opportunity series ends exactly where it always did. Its
        // marker survives independently until the next genuine formal entry for the load join.
        private Window _watch;
        internal bool WantsControlBody => _watch!=null || _post.WantsControlBody;
        internal bool WantsReleaseAngle => _watch?.Qualification.WantsAngle==true;
        internal bool WantsIssuedShoe => _watch?.Issued.Open==true;
        internal bool WantsQualification => _watch?.Qualification.WantsSample==true;

        private void ObserveQualification(in View v,FootTransitionSource history)
        {
            var w=_watch;
            if (w==null) return;
            ref readonly var t=ref v.Foot;
            if (!SamePlane(t,w.Center,w.Half)) { CloseQualification("FloorChanged"); return; }
            int lower=t.DescentShoe.LowerBody!=0 ? t.DescentShoe.LowerBody : t.RightControlLower;
            if (lower==0 || w.ControlLower==0 || lower!=w.ControlLower)
            { CloseQualification(lower==0 || w.ControlLower==0 ? "ControlBodyUnknown" : "ControlBodyChanged",t.Local); return; }
            var q=w.Qualification;
            bool inPrefix=t.Local==w.LastLocal;
            bool tail=q.WantsTail || w.Issued.Open;
            var source=w.Source;
            if (!inPrefix && tail)
            {
                w.TailSource??=w.Source.Continue();
                w.TailSource.Read(history,t.Source,w.Center,w.Half);
                source=w.TailSource;
            }
            if (q.WantsSample)
            {
                if (inPrefix || q.WantsTail) q.Observe(t,source.NearSoFar,inPrefix);
                if (_open[(int)Origin.FormalRelease]!=w) q.EndNative(t.Local,w.End);
            }
            if (w.Issued.Open) w.Issued.Observe(t,source.NearSoFar);
            if (t.Precontact && w.FirstPrecontact==0) w.FirstPrecontact=t.Local;
            if (t.Miss && w.NativeFirstMiss==0) w.NativeFirstMiss=t.Local;
            if (t.Active)
            {
                w.NextFormal=new Point(v);
                w.NextKind=t.Ordinary ? "Ordinary" : t.Recovery ? "Recovery" : "Unclassified";
                CloseQualification("NativeFormal",t.Local);
            }
        }
        private void CloseQualification(string reason,int local=0)
        {
            if (_watch==null) return;
            var w=_watch;
            w.Qualification.Close(local!=0 ? local : w.Qualification.LastObserved,reason);
            w.Issued.Close(reason);
            w.ControlEnd=reason; _watch=null;
        }

        private static void AppendQualification(StringBuilder b,Window w,RightFormalLoadAudit ledger)
        {
            var q=w.Qualification;
            q.Append(b,w.Start.Local);
            w.Issued.Append(b,w.Start.Local);
            w.Issued.Vertical.Append(b,w.Start.Local);
            var budget=w.Issued.Budget;
            budget?.Append(b,w.Start.Local);
            b.Append("\nRIGHT_RELEASE_QUALIFICATION_CONTROL_V042210/origin-nativeFirstMiss-nextFormal=").Append(w.Start.Local)
                .Append('|').Append(w.NativeFirstMiss).Append('|').Append(w.NextFormal.Local)
                .Append("/motion-origin-next=").Append(w.Start.Motion??"NA").Append('|').Append(w.NextFormal.Motion??"NA")
                .Append("/candidateExposure=").Append(q.FirstIssue!=0 ? "ConditionallyShifted" : q.Attempt!=0 ? "UnverifiedCommand" : "NoOffsetObserved")
                .Append("/ruleCoverage=").Append(q.RuleCoverage).Append("/firstNativePrecontact=").Append(w.FirstPrecontact)
                .Append("/positionEnd=").Append(q.End??"Open").Append("/kind=").Append(w.NextKind??"None")
                .Append("/nextActualOutcome-steps-Ns=");
            if (w.NextKind=="Ordinary" || w.NextKind=="Recovery")
                AppendLoad(b,ledger,w.NextFormal,w.NextKind=="Ordinary" ? RightFormalLoadAudit.Start.Ordinary : RightFormalLoadAudit.Start.Recovery);
            else b.Append("NA|NA|NA");
            b.Append("/firstIssuedCross-firstEligibleSeed-firstShadowTorque=").Append(w.Issued.FirstCross).Append('|').Append(w.Issued.Seed).Append('|').Append(w.Issued.FirstExtra);
            b.Append("/budgetSeed-firstStrong-minOrdinaryShare=").Append(budget?.Seed??0).Append('|').Append(budget?.FirstStrong??0)
                .Append('|').Append(budget?.Least(RightReleasePoseBudget.Stage.Ordinary)??-1)
                .Append("/budgetEnd=").Append(budget?.End??(budget==null?"NoObservedSeed":"Open"));
            b.Append("/shoePoseExposure=").Append(w.Issued.Exposure);
            b.Append("/shoePoseEnd=").Append(w.Issued.TrialEnd??(w.Issued.Seed==0 ? "NoObservedEligibleSeed" : "Open"));
            b.Append("/end=").Append(w.ControlEnd??"Open").Append("/authority=NATIVE_LEDGER_ONLY");
        }
    }
}
