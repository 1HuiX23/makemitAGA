using System.Collections.Generic;
using System.Text;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class LeftLoadedAnkleAudit
    {
        private sealed partial class LeadSequence
        {
            // Release and the 30 mm gate are observed native outcomes. A prediction cannot
            // create support, and a horizon, lost receipt or STOP cannot establish either outcome.
            internal void AppendTurn(StringBuilder b,HashSet<(int Epoch,int Shared,int Root,int Lower,int Shoe,int Floor)> printed)
            {
                int gates=0, samePre=0, nativeReleases=0, throughGate=0, throughRelease=0;
                for (int n=0;n<_count;n++)
                {
                    var w=_windows[n];
                    var replay=new Replay { After=w.OriginAnkle };
                    string cut=null;
                    for (int h=0;h<w.Count;h++)
                    {
                        ref var row=ref w.Rows[h];
                        ref var i=ref row.Read.Interval;
                        var stamp=i.Pre.Frame;
                        if (printed.Add((stamp.Step.Epoch,stamp.Step.Sequence,stamp.Root,i.Pre.Lower,stamp.Body,stamp.Floor)))
                            Rolling.AppendTurnInput(b,row.Read,row.Native);
                        if (cut==null && replay.FirstOver==0) cut=Step(b,w,h,ref replay);
                    }
                    bool complete=w.Count>0 && replay.Count==w.Count && cut==null;
                    bool release=w.Released && !w.Gate;
                    if (w.Released && w.Gate) samePre++;
                    if (w.Gate) gates++;
                    if (release) nativeReleases++;
                    if (complete && replay.FirstOver==0)
                    {
                        if (w.Gate) throughGate++;
                        if (release) throughRelease++;
                    }
                    string result=w.Count==0 ? "NoSubsequentSolve" : replay.FirstOver!=0 ? "OverLimit" :
                        !complete ? "Incomplete" : w.Gate ? "WithinAtNativeGate" :
                        release ? "WithinThroughNativeRelease" : "PrefixOnly";
                    b.Append("\nLEFT_SUPPORT_RISE_TURN_WINDOW_V042340/lane=").Append(_turn)
                        .Append("/entry-origin-last=").Append(w.Entry).Append('|').Append(w.Start.Local).Append('|').Append(w.Last.Local)
                        .Append("/rateMps-originMm-forecastMm=").Append(N(w.Rate)).Append('|').Append(Mm(w.OriginAnkle.magnitude)).Append('|')
                        .Append(Mm(w.OriginAnkle.magnitude+w.Rate*w.Start.Step.Dt*LeftTurnLoadPrefix.Lookahead))
                        .Append("/nativeOutcome=").Append(w.Gate ? (w.Released ? "GateAtRelease" : "Gate") : release ? "Release" : "Unverified")
                        .Append("/closure-solves-replayed=").Append(w.End??"Active").Append('|').Append(w.Count).Append('|').Append(replay.Count)
                        .Append("/cut-pre=").Append(cut??"None").Append('|').Append(cut!=null ? w.Rows[replay.Count].Read.Interval.Pre.Frame.Local : 0)
                        .Append("/firstOver-joint=").Append(replay.FirstOver).Append('|').Append(replay.FirstOverJoint)
                        .Append("/lastAnkleMm=").Append(replay.Count>0 ? Mm(replay.After.magnitude) : "NA")
                        .Append("/result=").Append(result);
                }
                b.Append("\nLEFT_SUPPORT_RISE_TURN_SUMMARY_V042340/lane=").Append(_turn)
                    .Append("/saved-omitted=").Append(_count).Append('|').Append(_omitted)
                    .Append("/nativeGates-within-nativeReleases-within=").Append(gates).Append('|').Append(throughGate).Append('|')
                    .Append(nativeReleases).Append('|').Append(throughRelease)
                    .Append("/gatesAtRelease=").Append(samePre)
                    .Append("/authority=READ_ONLY/held=NATIVE_FOOT_CONTACT_PELVIS_ROTATION_OTHER_COMMANDS");
            }
        }
    }
}
