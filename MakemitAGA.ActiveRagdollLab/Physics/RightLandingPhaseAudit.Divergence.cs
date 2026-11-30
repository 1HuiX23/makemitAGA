using System;
using System.Text;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class RightLandingPhaseAudit
    {
        internal void AppendMissDivergence(StringBuilder b,int origin,in Frame entry)
        {
            for (int j=0;j<_count;j++)
            {
                var w=_windows[j];
                if (w.Origin!=origin || !RightFirstReadyRescue.Same(w.MissedEntry,entry)) continue;
                bool matched=RightFirstReadyRescue.Same(w.EntryPose.Frame,entry) && w.EntryPose.Fresh && w.EntryPose.Heights;
                w.Divergence.Append(b,origin,entry,matched,RightFirstReadyRescue.Same(w.Rising.Through,entry),"FirstMiss");
                return;
            }
            b.Append("\nRIGHT_APPROACH_RISE_TRACE_V042110/left-entry=").Append(origin).Append('|').Append(entry.Local)
                .Append("/decision=FirstMiss/coverage=MissingWindow");
        }

        // Start at the first consecutive source-down/shin-up/shoe-up pair feeding the current
        // >5 mm interval, even when it starts below the mark. Preserve both ends of a long interval.
        private sealed class DivergenceTrace
        {
            private const int Half=4;
            private struct Transition
            {
                internal Point Before, After;
                internal Issued Prior;
            }
            private readonly Transition[] _rows=new Transition[Half*2];
            private int _count;
            private bool _high;
            private static int Index(int ordinal) => ordinal<Half ? ordinal : Half+(ordinal-Half)%Half;
            private void Reset() { _count=0; _high=false; }
            internal void Observe(in Point before,in Point after,bool measured,in Issued prior)
            {
                if (!measured) { Reset(); return; }
                bool high=after.Bias>BiasMark;
                bool opposite=after.SourceAnkle<before.SourceAnkle && after.Lower>before.Lower && after.Shoe>before.Shoe;
                if (_high && !high) Reset();
                if (!_high && !opposite && !(_count>0 && high)) { Reset(); return; }
                if (_count==0 && !opposite) return;
                _rows[Index(_count++)]=new Transition { Before=before, After=after, Prior=prior };
                _high=high;
            }
            internal void Append(StringBuilder b,int origin,in Frame entry,bool atEntry,bool continuous,string decision="Ordinary")
            {
                bool joined=atEntry && _count>0 && RightFirstReadyRescue.Same(_rows[Index(_count-1)].After.Frame,entry);
                b.Append("\nRIGHT_APPROACH_RISE_TRACE_V042110/left-entry=").Append(origin).Append('|').Append(entry.Local)
                    .Append("/decision=").Append(decision).Append("/coverage=").Append(!atEntry ? "MissingEntryPose" : !joined ? "NoMeasuredDivergence" :
                        _high && continuous ? "ThroughHighEntry" : "BelowMarkAtEntry")
                    .Append("/transitions-retained-omitted=").Append(_count).Append('|').Append(Math.Min(_count,_rows.Length))
                    .Append('|').Append(Math.Max(0,_count-_rows.Length));
                if (!joined) return;
                for (int j=0;j<Math.Min(Half,_count);j++) AppendRow(b,origin,entry.Local,_rows[j]);
                for (int j=Math.Max(Half,_count-Half);j<_count;j++) AppendRow(b,origin,entry.Local,_rows[Index(j)]);
            }
            private static void AppendRow(StringBuilder b,int origin,int entry,in Transition row)
            {
                ref readonly var a=ref row.Before; ref readonly var z=ref row.After; ref readonly var cmd=ref row.Prior;
                b.Append("\nRIGHT_APPROACH_RISE_STEP_V042110/left-entry-from-to=").Append(origin).Append('|').Append(entry).Append('|')
                    .Append(a.Frame.Local).Append('|').Append(z.Frame.Local).Append("/sourceBefore-after=").Append(a.Frame.Source.Sequence)
                    .Append('|').Append(z.Frame.Source.Sequence).Append("/dtMs=").Append(N(a.Frame.Step.Dt*1000f))
                    .Append("/fromGait-preview-toGait-preview-ordinary=").Append(a.Gait).Append('|').Append(a.Preview)
                    .Append('|').Append(z.Gait).Append('|').Append(z.Preview).Append('|').Append(z.Ordinary)
                    .Append("/endBias-sole-goalSole-projectedSole-gapYMm=").Append(Mm(z.Bias)).Append('|').Append(Mm(z.Sole))
                    .Append('|').Append(Mm(z.GoalSole)).Append('|').Append(Mm(z.Pred)).Append('|').Append(Mm(z.GapY));
                AppendRiseChange(b,"/dyMm=",a,z);
                b.Append("/precedingCommand=");
                if (!RightFirstReadyRescue.Same(cmd.Frame,a.Frame)) { b.Append("NA"); return; }
                b.Append(cmd.Frame.Local).Append("/ankle-knee-hipTransportAy=").Append(N(cmd.TethersAndCommon.x)).Append('|')
                    .Append(N(cmd.TethersAndCommon.y)).Append('|').Append(N(cmd.TethersAndCommon.z))
                    .Append("/kneeSpring-damper-parentAy=").Append(N(cmd.KneeTerms.x)).Append('|').Append(N(cmd.KneeTerms.y))
                    .Append('|').Append(N(cmd.KneeTerms.z)).Append("/ankleSpring-damper-parent-limit-otherAy=");
                cmd.AnkleY.Append(b,1f);
            }
        }
    }
}
