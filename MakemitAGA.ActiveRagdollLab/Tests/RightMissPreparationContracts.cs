using System;
using System.Globalization;
using System.Linq;
using System.Text;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Physics;
using Post = MakemitAGA.ActiveRagdollLab.Physics.RightPostPrecontactAudit;
using Trace = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;

namespace ARL.Contracts
{
    internal static partial class FootTransitionContracts
    {
        private const string Preparation="RIGHT_POST_PRECONTACT_PREPARATION_V042310";
        private static float PrepNumber(string s) => float.Parse(s,CultureInfo.InvariantCulture);

        private static void PreparationHistory()
        {
            var all=LeftLoadedBrakeContracts.Fixture("RightPreparation230").ToArray();
            int cases=0,steps=0;
            foreach (var w in all.Where(r=>r[0]=="M"))
            {
                cases++;
                int origin=int.Parse(w[1]), miss=int.Parse(w[7]), floor=int.Parse(w[6]);
                var pose=all.Single(r=>r[0]=="P" && r[1]==w[1]);
                var audit=new Post.MissPreparation();
                foreach (var r in all.Where(r=>r[0]=="T" && r[1]==w[1]))
                {
                    steps++;
                    int n=int.Parse(r[2]), shared=int.Parse(r[3]), source=int.Parse(r[4]);
                    var f=LeftReleaseContactContracts.Sample(n,shared,source,int.Parse(w[4]),PrepNumber(r[5])*.001f);
                    var t=new Trace.Tick { Local=n,Body=f.Body,Floor=floor,Step=f.Step,Motion=r[7],
                        Phase=Enum.Parse<Phase>(r[8]),BoxMin=PrepNumber(r[10])*.001f,Inside=bool.Parse(r[14]),
                        QualifiedIdentity=bool.Parse(r[15]),Miss=bool.Parse(r[21]),NativeDepthLatch=int.Parse(r[22]),RightOpenDepth=int.Parse(r[25]),
                        DescentShoe=new RightReleaseDescent.ShoeReading(int.Parse(w[5]),0f,0f,true) };
                    t.Source.Clock=f.Source;t.Source.Root=int.Parse(w[3]);t.Step.Epoch=t.Source.Clock.Epoch=int.Parse(w[2]);
                    t.Gait=new FootGaitEvidence(5,true,floor,PrepNumber(r[13])*.001f,Vector3.up,PrepNumber(r[12]),PrepNumber(r[11]));
                    t.RightIdentity=FootGroundIdentityReading.Read(5,true,floor,false,1f,PrepNumber(r[23])*.001f,PrepNumber(r[24])*.001f);
                    Check.That(t.Full && RightReleaseIssuedSequence.Strong(t)==bool.Parse(r[9]) &&
                        t.QualifiedIdentity==t.RightIdentity.Qualified,"native probe and source flags "+n);
                    if (bool.Parse(r[16])) t.Entry=new OrdinaryFootEntry.Sample { Local=n,Floor=floor,NativeInside=t.Inside,
                        NativeSole=t.BoxMin,IdentityHeld=bool.Parse(r[17]),LegacyReady=bool.Parse(r[18]),Confirmed=bool.Parse(r[19]) };
                    if (n==miss)
                    {
                        t.ChainHeight=new RightLandingChainHeight { Sole=RightLandingChainHeight.SoleState.Closed,
                            Epoch=t.Step.Epoch,Shared=shared,Source=source,Root=t.Source.Root,Body=t.Body,Lower=int.Parse(w[5]),Floor=floor,
                            Minimum=new Vector3(0,PrepNumber(pose[6])*.001f,PrepNumber(pose[3])*.001f),
                            Ankle=new Vector3(0,0,PrepNumber(pose[4])*.001f),Lever=new Vector3(0,PrepNumber(pose[5])*.001f,0) };
                    }
                    audit.Read(t,bool.Parse(r[20]));
                }
                var b=new StringBuilder();audit.Append(b,origin);string s=b.ToString();
                Check.That(Val(s,"origin-miss")==origin+"|"+miss && Val(s,"lastClear-firstDeep-latch")==w[8]+"|"+w[9]+"|"+(miss==4695 ? 4694 : miss),"native depth and latch");
                Check.That(Val(s,"strongStart-ownerAtMiss-heldAtMiss")==w[10]+"|True|False" && Val(s,"end-local")=="StrongEnded|"+w[12],"same observed strong bout");
                Check.That(Val(s,"firstHeightNeutral-entryTiming")==w[11]+(w[11]=="0" ? "|NoObservedOverlap" : "|AfterMiss"),"first prospective owner overlap");
                if (miss==4695)
                {
                    Check.That(Val(s,"firstNativeBandPair-openDepthAtPair")=="4697|4694","native first depth latch still holds through the real pair");
                    var heights=Val(s,"nativePairMinMm").Split('|');
                    Check.Near(PrepNumber(heights[0]),-.528025f,.00002f,"first physical sole");
                    Check.Near(PrepNumber(heights[1]),-.638119f,.00002f,"second physical sole");
                }
                else Check.That(Val(s,"firstNativeBandPair-openDepthAtPair")=="0|NA","no physical sole pair under the preserved owner gates");
                Check.Near(PrepNumber(Val(s,"sole-selectedAtShoe-selectedAtShinMm").Split('|')[1]),PrepNumber(pose[4])+PrepNumber(pose[5]),.0001f,"same measured shoe anchor");
            }
            Check.That(cases==5 && steps==116,"five distinct steady misses and all retained contiguous steps");
        }

        private static void PreparationBoundaries()
        {
            string Run(string change)
            {
                var t=LeadTick(1);var audit=new Post.MissPreparation();
                t.Gait=GaitReceipt(false);t.Phase=Phase.Swing;
                if (change!="clipped") audit.Read(t,true);
                for (int i=2;i<=5;i++)
                {
                    t=LeadTick(i);t.Phase=Phase.Stance;t.Gait=GaitReceipt(true);
                    t.QualifiedIdentity=true;t.RightIdentity=FootGroundIdentityReading.Read(5,true,t.Floor,false,1f,0f,0f);
                    t.Miss=i==3;t.Entry.IdentityHeld=(change=="ready" && i>=3) || (change=="missingEarlier" && i==4);
                    if (change=="gap" && i>=4)t.Step.Sequence++;
                    if ((change=="missing" && i==4) || (change=="missingEarlier" && i==2))t.Entry=default;
                    if (change=="foreign" && i==4)t.RightIdentity.Collider++;
                    if (change=="pose" && i==3)t.ChainHeight.Shared--;
                    if (change=="stop" && i==4){ audit.Finish("RunEnd",3);break; }
                    if (i==5)t.Phase=Phase.Swing;
                    audit.Read(t,!(change=="owned" && i==4));
                }
                var b=new StringBuilder();audit.Append(b,1);return b.ToString();
            }
            foreach(var reason in new[]{"clipped","gap","missing","foreign","stop","owned"})
                Check.That(Val(Run(reason),"firstHeightNeutral-entryTiming")=="0|Incomplete","no negative inference across "+reason);
            Check.That(Val(Run("missingEarlier"),"firstHeightNeutral-entryTiming")=="4|ObservedAfterMissEarlierUnknown","a later positive does not certify the missing prefix");
            Check.That(Val(Run("pose"),"sole-selectedAtShoe-selectedAtShinMm").EndsWith("|NA|NA"),"unmatched chain cannot supply a shoe angle");
            Check.That(Val(Run("ready"),"firstHeightNeutral-entryTiming")=="3|AtOrBeforeMiss","two measured opportunity samples with real held identity");
            var post=new Post();var last=PostTick(1);Preview(ref last,1);
            for (int i=2;i<=5;i++)
            {
                var t=LeadTick(i);if(i==2)ClosePreview(ref t,1,RightFootPrecontact.End.Timeout);
                t.Miss=i==4;post.Observe(last,t);last=t;
            }
            post.Cut("RunEnd");
            Check.That(Records(PostText(post),Preparation).Single().Contains("origin-miss=2|4/"),"normal release-observe-seal path");
        }

        private static void PreparationAllocation()
        {
            var a=LeadTick(2);var b=LeadTick(3);b.Miss=true;
            for(int pass=0;pass<2;pass++)
            {
                int hits=0;long start=GC.GetAllocatedBytesForCurrentThread();
                for (int i=0;i<1024;i++)
                {
                    var seen=new Post.MissPreparation();seen.Read(a,true);seen.Read(b,true);
                    if (seen.Tracking) hits++;
                    seen.Finish("RunEnd",3);
                }
                long bytes=GC.GetAllocatedBytesForCurrentThread()-start;
                if(pass!=0) Check.That(bytes==0 && hits==1024,"entry diagnostics allocate zero managed bytes in the measured path");
            }
        }

        private static void SecondSolveControls()
        {
            var rows=LeftLoadedBrakeContracts.Fixture("RightPreparation230").Where(r=>r[0]=="H").ToArray();
            var hard=rows.Where(r=>RightReturnBudget.SlowReturn(PrepNumber(r[4])*.001f,PrepNumber(r[6])*.001f) &&
                RightReturnBudget.AboveStart(PrepNumber(r[7])*.001f)).ToArray();
            var failed=hard.Single(r=>r[2]=="5580");
            float Delta(string[] r)=>PrepNumber(r[6])-PrepNumber(r[4]);
            var controls=hard.Where(r=>int.Parse(r[13])>0).ToArray();
            Check.That(rows.Length==4 && hard.Length==3 && controls.Length==2 && int.Parse(failed[13])==0,"two protected native loads pass the old H2 trigger");
            Check.That(controls.Min(Delta)<Delta(failed) && Delta(failed)<controls.Max(Delta) &&
                controls.Min(r=>PrepNumber(r[8]))<PrepNumber(failed[8]) && PrepNumber(failed[8])<controls.Max(r=>PrepNumber(r[8])),
                "both predicted descent and issued vertical shoe command fall between the native positives");
            foreach (var r in hard)
            {
                float h5=PrepNumber(r[4])+3*Delta(r);
                Check.That(h5>1000f*StanceLoadAdmission.MaxGapMeters && int.Parse(r[3])==int.Parse(r[2])+2,
                    "constant H2 descent to H5 would flag all three before later receipts");
            }
            foreach (var r in rows.Where(r=>r[1]=="230"))
                Check.Near(Delta(r),PrepNumber(r[9])+PrepNumber(r[10])+PrepNumber(r[11]),.00005f,"native shoe coast+tether+corner matches the PRE forecast");
            Check.That(controls.All(r=>r[9]=="NA" && r[10]=="NA" && r[11]=="NA" && int.Parse(r[12])>int.Parse(r[3]) && PrepNumber(r[14])>0),
                "archived positive controls do not supply an individual component split");
        }
    }
}
