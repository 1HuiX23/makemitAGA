using System;
using System.Linq;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Physics;
using Post = MakemitAGA.ActiveRagdollLab.Physics.RightPostPrecontactAudit;
using Trace = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;

namespace ARL.Contracts
{
    internal static partial class FootTransitionContracts
    {
        private const string PreparationTotals="RIGHT_POST_PRECONTACT_PREPARATION_SUMMARY_V042320";
        private const string BoutCounts="steadyMisses-saved-omitted-open-outsideBouts";

        private static void Preparation231Bouts()
        {
            var rows=LeftLoadedBrakeContracts.Fixture("RightMissBouts231").ToArray();
            var audit=new Post();
            int steps=0;
            foreach (var s in rows.Where(r=>r[0]=="S"))
            {
                int origin=int.Parse(s[1]), preview=int.Parse(s[3]), floor=int.Parse(s[8]);
                Trace.Tick previous=default;
                foreach (var r in rows.Where(x=>x[0]=="T" && x[1]==s[1]))
                {
                    steps++;
                    int n=int.Parse(r[2]);float dt=PrepNumber(r[5])*.001f;
                    var f=LeftReleaseContactContracts.Sample(n,int.Parse(r[3]),int.Parse(r[4]),int.Parse(s[6]),dt);
                    var t=new Trace.Tick { Local=n,Body=f.Body,Floor=floor,EventFloor=floor,Step=f.Step,Motion=r[7],
                        RightFloorHalf=new Vector3(4f,1f,4f),Phase=Enum.Parse<Phase>(r[8]),BoxMin=PrepNumber(r[10])*.001f,
                        Age=PrepNumber(r[6])*.001f,Inside=bool.Parse(r[14]),QualifiedIdentity=bool.Parse(r[15]),
                        Miss=bool.Parse(r[23]),NativeDepthLatch=int.Parse(r[24]),RightOpenDepth=int.Parse(r[25]),
                        DescentShoe=new RightReleaseDescent.ShoeReading(int.Parse(s[7]),0f,0f,bool.Parse(r[22])) };
                    t.Source.Clock=f.Source;t.Source.Root=int.Parse(s[5]);t.Step.Epoch=t.Source.Clock.Epoch=int.Parse(s[4]);
                    t.Gait=new FootGaitEvidence(5,true,floor,PrepNumber(r[13])*.001f,Vector3.up,PrepNumber(r[12]),PrepNumber(r[11]));
                    t.RightIdentity=FootGroundIdentityReading.Read(5,true,floor,false,1f,PrepNumber(r[16])*.001f,PrepNumber(r[17])*.001f);
                    Check.That(t.Full && RightReleaseIssuedSequence.Strong(t)==bool.Parse(r[9]) &&
                        t.QualifiedIdentity==t.RightIdentity.Qualified,"actual identity and stance "+n);
                    if (bool.Parse(r[18])) t.Entry=new OrdinaryFootEntry.Sample { Local=n,Floor=floor,Confirmed=bool.Parse(r[21]),
                        IdentityHeld=bool.Parse(r[19]),LegacyReady=bool.Parse(r[20]),NativeSole=t.BoxMin,NativeInside=t.Inside };
                    if (n==origin)
                    {
                        previous=t;previous.Local--;previous.Step.Sequence--;previous.Step.FixedTime-=dt;
                        Preview(ref previous,preview);
                        ClosePreview(ref t,preview,Enum.Parse<RightFootPrecontact.End>(s[2]));
                    }
                    audit.Observe(previous,t);previous=t;
                }
                audit.Cut("EndOfExcerpt");
            }
            var report=PostText(audit);
            var bouts=Records(report,Preparation);
            Check.That(steps==94 && Val(Records(report,PreparationTotals).Single(),BoutCounts)=="4|4|0|0|0" &&
                bouts.Select(b=>Val(b,"origin-miss")).SequenceEqual(new[]{"2901|2915","2901|2936","4856|4882","5643|5666"}),
                "four native steady misses, two distinct strong bouts in one continuous free segment");
            Check.That(Val(bouts[0],"lastClear-firstDeep-latch")=="2909|2910|2912" &&
                Val(bouts[0],"firstNativeBandPair-openDepthAtPair")=="2917|2912" &&
                Val(bouts[0],"firstHeightNeutral-entryTiming")=="2915|AtOrBeforeMiss","first bout keeps its own latch and geometric pair");
            Check.That(Val(bouts[1],"lastClear-firstDeep-latch")=="2933|2934|2936" &&
                Val(bouts[1],"strongStart-ownerAtMiss-heldAtMiss")=="2936|True|False" &&
                Val(bouts[1],"firstHeld-firstLostQualifiedAfterMiss")=="0|2937" &&
                Val(bouts[1],"end-local")=="StrongEnded|2939","later bout has its own depth, first source identity loss and end");
            Check.That(bouts.Skip(1).All(b=>Val(b,"firstHeightNeutral-entryTiming")=="0|NoObservedOverlap"),
                "later three bouts keep the observed identity and support gates");
        }

        private static void Preparation232Limits()
        {
            var audit=new Post();
            var previous=LeadTick(1); Preview(ref previous,1);
            int limit=Trace.MaxPerSideKind*2;
            for (int j=0;j<limit+4;j++)
            {
                int n=2+j*2;
                var weak=LeadTick(n,shoe:-3f);weak.Phase=Phase.Swing;weak.IssuedShoe=null;
                if (j==0) ClosePreview(ref weak,1,RightFootPrecontact.End.Timeout);
                audit.Observe(previous,weak);
                var miss=LeadTick(n+1,shoe:-4f);miss.Phase=Phase.Stance;miss.Miss=true;miss.IssuedShoe=null;
                audit.Observe(weak,miss);previous=miss;
            }
            string live=PostText(audit);
            Check.That(Val(Records(live,PreparationTotals).Single(),BoutCounts)==$"{limit+4}|{limit}|3|1|0",
                "capacity never hides the open witness or changes the denominator");
            audit.Cut("RunEnd");audit.Cut("RunEnd");
            var outside=LeadTick(previous.Local+1);outside.Miss=true;audit.Observe(previous,outside);
            var end=PostText(audit);var bouts=Records(end,Preparation);
            Check.That(Val(Records(end,PreparationTotals).Single(),BoutCounts)==$"{limit+5}|{limit}|4|0|1" &&
                bouts.Length==limit,"sealed, omitted, and outside-scope events reconcile even after a second stop");
            Check.That(bouts.All(b=>Val(b,"lastClear-firstDeep-latch").Split('|')[1]=="2"),
                "a low trajectory spanning several independent strong bouts retains the real initial crossing");
        }
    }
}
