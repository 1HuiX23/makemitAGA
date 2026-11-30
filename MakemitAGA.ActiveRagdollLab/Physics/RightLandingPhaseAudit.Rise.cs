using System.Text;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class RightLandingPhaseAudit
    {
        // Retain the onset of the interval still present at entry. An earlier high swing may
        // have ended completely. A missing PRE or stale source starts a left-censored interval.
        private struct Rise
        {
            internal Point Earlier, Before, Start, OppositeBefore, Opposite;
            internal Frame Through;
            internal float LastBias;
            internal bool Censored;

            internal void Observe(in Point earlier,in Point previous,in Point point,bool measured)
            {
                if (!point.Heights || !point.Fresh || !(point.Bias>BiasMark))
                {
                    if (Start.Frame.Local!=0) this=default;
                    return;
                }
                if (!measured || !Start.Frame.ClockValid)
                {
                    this=default;
                    Start=point;
                    Censored=!measured || previous.Bias>BiasMark;
                    if (measured)
                    {
                        Before=previous;
                        if (previous.Frame.Follows(earlier.Frame) && earlier.Fresh && earlier.Heights) Earlier=earlier;
                    }
                }
                Through=point.Frame; LastBias=point.Bias;
                if (!Opposite.Frame.ClockValid && measured && point.SourceAnkle<previous.SourceAnkle &&
                    point.Lower>previous.Lower && point.Shoe>previous.Shoe)
                { OppositeBefore=previous; Opposite=point; }
            }
        }

        private static void AppendRiseChange(StringBuilder b,string field,in Point a,in Point z)
        {
            b.Append(field);
            if (!a.Fresh || !z.Fresh || !a.Heights || !z.Heights || !z.Frame.Follows(a.Frame)) { b.Append("NA"); return; }
            float hip=z.RawHip-a.RawHip, knee=z.RawKnee-a.RawKnee;
            b.Append(a.Frame.Local).Append('|').Append(z.Frame.Local).Append('|').Append(Mm(hip))
                .Append('|').Append(Mm(hip+(z.HipReferenceBias-a.HipReferenceBias))).Append('|').Append(Mm(hip+(z.HipBias-a.HipBias)))
                .Append('|').Append(Mm(knee)).Append('|').Append(Mm(knee+(z.KneeGoalBias-a.KneeGoalBias)))
                .Append('|').Append(Mm(knee+(z.KneeBias-a.KneeBias))).Append('|').Append(Mm(z.SourceAnkle-a.SourceAnkle))
                .Append('|').Append(Mm(z.Lower-a.Lower)).Append('|').Append(Mm(z.Shoe-a.Shoe));
        }

        internal void AppendRise(StringBuilder b,int origin,in Frame entry,float sole)
        {
            b.Append("\nRIGHT_APPROACH_RISE_V042100/left-entry=").Append(origin).Append('|').Append(entry.Local)
                .Append("/formalEntrySoleMm=").Append(Mm(sole));
            for (int j=0;j<_count;j++)
            {
                var w=_windows[j];
                if (w.Origin!=origin || !RightFirstReadyRescue.Same(w.OrdinaryEntry,entry)) continue;
                ref var rise=ref w.Rising;
                bool atEntry=RightFirstReadyRescue.Same(w.EntryPose.Frame,entry) && w.EntryPose.Fresh && w.EntryPose.Heights;
                bool continuous=atEntry && RightFirstReadyRescue.Same(rise.Through,entry);
                b.Append("/entryBiasMm=").Append(atEntry ? Mm(w.EntryPose.Bias) : "NA")
                    .Append("/coverage=").Append(continuous ? (rise.Censored ? "LeftCensored" : "MeasuredCrossing") :
                        atEntry ? "BelowBiasMark" : "MissingEntryPose");
                if (!rise.Start.Frame.ClockValid) { w.Divergence.Append(b,origin,entry,atEntry,continuous); return; }
                b.Append("/start-through-release=").Append(rise.Start.Frame.Local).Append('|').Append(rise.Through.Local)
                    .Append('|').Append(w.Release.Local).Append("/startShared-source=").Append(rise.Start.Frame.Step.Sequence)
                    .Append('|').Append(rise.Start.Frame.Source.Sequence).Append("/throughEntry=").Append(continuous)
                    .Append("/startBias-throughBiasMm=").Append(Mm(rise.Start.Bias)).Append('|').Append(Mm(rise.LastBias));
                // Each tuple is from|to|hip(raw,control,actual)|knee(raw,control,actual)|ankle(source,shin,shoe), in mm.
                AppendRiseChange(b,"/beforeOnsetDyMm=",rise.Earlier,rise.Before);
                AppendRiseChange(b,"/onsetDyMm=",rise.Before,rise.Start);
                AppendRiseChange(b,"/firstOppositeDyMm=",rise.OppositeBefore,rise.Opposite);
                w.Divergence.Append(b,origin,entry,atEntry,continuous);
                return;
            }
            b.Append("/coverage=MissingWindow");
        }
    }
}
