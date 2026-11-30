using System;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Physics;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit;
using Budget = MakemitAGA.ActiveRagdollLab.Physics.RightReturnBudget;
using Height = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffHeight;
using Near = MakemitAGA.ActiveRagdollLab.Physics.RightNearGroundCandidate;

namespace ARL.Contracts
{
    internal static partial class RightReturnContracts
    {
        private static string[][] Archive213()
        {
            using var reader=new StreamReader(typeof(RightReturnContracts).Assembly.GetManifestResourceStream("ARL.Contracts.RightReturn213"));
            return reader.ReadToEnd().Split('\n',StringSplitOptions.RemoveEmptyEntries)
                .Where(l=>l[0]!='#').Select(l=>l.Split('\t')).ToArray();
        }

        private static Audit.Step Pose213(string[] p)
        {
            var r=ArchiveRow(p);
            r.Geometry=p[26]; r.Inside=bool.Parse(p[27]); r.Strong=bool.Parse(p[28]); r.Identity=bool.Parse(p[29]);
            r.FivePoints=bool.Parse(p[30]); r.Eligible=bool.Parse(p[31]);
            return r;
        }

        // Use the printed forecasts alone for the seed decision. Missing laws cannot issue a command.
        private static void ArchivedRecheckSeeds()
        {
            var data=Archive213();
            var windows=data.Where(p=>p[0]=="W").ToArray();
            var low=windows.Where(p=>Budget.LowEntry(F(p[2])*.001f)).ToArray();
            var clean=low.Where(p=>!bool.Parse(p[3])).ToArray();
            Check.That(windows.Length==13 && low.Length==11 && clean.Length==8 && clean.Count(p=>I(p[7])>0)==3 &&
                clean.Count(p=>p[9]=="READABLE_ZERO_ONLY")==4,"213 B all ordinary steady windows and their native controls");
            foreach (var w in clean)
            {
                int entry=I(w[1]);
                foreach (var policy in Enum.GetValues<Budget.Policy>())
                {
                    var lane=new Budget.Lane();
                    foreach (var p in data.Where(p=>p[0]=="P" && p[1]==w[1]))
                    {
                        var r=Pose213(p);
                        var input=new Height.Input { Local=r.Frame.Local,Foot=r.Frame.Body,Step=r.Frame.Step,Source=r.Frame.Source,
                            State=Height.Status.Captured,FreeSole=F(p[15])*.001f,FreeProjected=F(p[16])*.001f };
                        lane.Visit(r,float.IsFinite(input.FreeSole),input,policy);
                    }
                    lane.Close(true);
                    int expected=entry switch { 2749 when policy==Budget.Policy.Free=>2753,
                        2749 when policy==Budget.Policy.Recheck=>2754,5102=>5104,5947=>5949,_=>0 };
                    Check.That(lane.Seed==expected && !lane.Altered,"213 B recorded seed only "+entry+" "+policy);
                    if (entry==2749 && policy!=Budget.Policy.Free)
                        Check.That(lane.Vetoes==1 && lane.FirstVeto==2753 && lane.SeedFromVeto==(expected>0?2753:0),
                            "2749 differentiates a projection veto and the adjacent rebound");
                    if (I(w[7])>0)
                        Check.That(lane.Reason==Budget.End.NativeAdmission && lane.Last==I(w[5]) && F(w[8])>0,
                            "native first admission and later measured positive "+entry);
                    if (entry==3511) Check.That(lane.Reason==Budget.End.Evidence && lane.Last==3512,"lost five-point evidence");
                    if (entry==3529) Check.That(lane.Reason==Budget.End.NativeNonzero && lane.NonzeroLocal==3529 &&
                        I(w[7])==0,"a partial nonzero is not full load");
                }
            }
        }

        private static Height.Law RecordedLaw(string[] c,int at)
        {
            var value=new Vector3(F(c[at]),F(c[at+1]),F(c[at+2]));
            return new Height.Law { Issued=value,Raw=value,Cap=F(c[at+3]),Selected=F(c[at+4]),Kp=400,Kd=40,Drag=.25f,Hard=.030f };
        }

        // The two 193 gap lengths on this PRE determine the signed Y via |d+u|²-|d|².
        // With no nonzero 193 offset, test both vertical extremes and a horizontal gap.
        private static Vector3 ArchiveFreeAnkle(string[] c,float unknownDirection)
        {
            double gap=double.Parse(c[13],CultureInfo.InvariantCulture);
            double y=unknownDirection*gap;
            if (c[14]!="NA")
            {
                double shift=double.Parse(c[14],CultureInfo.InvariantCulture), shiftedGap=double.Parse(c[15],CultureInfo.InvariantCulture);
                y=(shiftedGap*shiftedGap-gap*gap-shift*shift)/(2*shift);
            }
            return .001f*new Vector3((float)Math.Sqrt(Math.Max(0,gap*gap-y*y)),(float)y,0);
        }

        // Conditional replay: native poses, both issued command vectors and their caps are recorded.
        // The unprinted knee/peer/footprint inputs are explicit fixtures; no observed contact is inferred.
        private static Height.Input ConditionalInput213(in Audit.Step r,string[] p,string[] command,float knee,float ankleDirection)
        {
            var input=RightNearGroundContracts.Input(r,F(p[15])*.001f,F(p[16])*.001f);
            input.FreeKnee=Vector3.right*knee;
            input.Knee=input.Ankle=default;
            if (command!=null)
            {
                input.Knee=RecordedLaw(command,3); input.Ankle=RecordedLaw(command,8);
                input.FreeDelta=ArchiveFreeAnkle(command,ankleDirection);
                input.Right.Loaded=bool.Parse(command[16]); input.Hips.Known=bool.Parse(command[17]);
            }
            if (!float.IsFinite(input.FreeSole)) input.State=Height.Status.Endpoint;
            return input;
        }

        private static Budget.Lane Conditional213(string[][] data,int entry,Budget.Policy policy,float knee,float ankleDirection)
        {
            var commands=data.Where(p=>p[0]=="C" && I(p[1])==entry).ToDictionary(p=>I(p[2]));
            var lane=new Budget.Lane();
            foreach (var p in data.Where(p=>p[0]=="P" && I(p[1])==entry))
            {
                var r=Pose213(p);
                commands.TryGetValue(r.Frame.Local,out var c);
                var input=ConditionalInput213(r,p,c,knee,ankleDirection);
                lane.Visit(r,true,input,policy);
                if (lane.Reason!=Budget.End.Open) break;
            }
            return lane;
        }

        private static void ArchivedStop214()
        {
            var data=Archive213();
            var audit=new Audit(withNearGround:true,landingPhase:true);
            var commands=data.Where(p=>p[0]=="C").ToDictionary(p=>I(p[2]));
            foreach (var window in data.Where(p=>p[0]=="P").GroupBy(p=>I(p[1])))
            {
                Audit.Step last=default;
                foreach (var p in window)
                {
                    var r=Pose213(p);
                    commands.TryGetValue(r.Frame.Local,out var c);
                    var input=ConditionalInput213(r,p,c,0f,0f);
                    // Each archived solve has exactly one matched, readable ENTER or STAY.
                    Check.That(r.Enter+r.Stay==1 && r.Exit+r.Rejected+r.Unread==0 && r.Next==r.Frame.Local+1,"213 closed callbacks");
                    string phase=r.Enter==1 ? "ENTER" : "STAY";
                    float impulse=(float)r.Impulse;
                    r.Next=r.Enter=r.Stay=r.Nonzero=0; r.Impulse=0;
                    audit.Pre(r,r.Frame.Local==window.Key ? Audit.Start.Ordinary : Audit.Start.None);
                    audit.AttachNearGround(r.Frame.Step,r.Frame.Local,input,default);
                    audit.Callback(r.Frame,r.Frame.Floor,false,phase,impulse);
                    last=r;
                }
                var boundary=RightNearGroundContracts.Row(LeftReleaseContactContracts.Next(last.Frame,last.Frame.Step.Dt));
                boundary.Formal=false; boundary.Authorized=0; boundary.Life="RELEASE_ON_STRONG_STANCE_EXIT"; audit.Pre(boundary);
            }
            audit.Seal();
            var b=new StringBuilder(); audit.Append(b);
            var lines=b.ToString().Split('\n');
            Check.That(lines.Single(l=>l.StartsWith("RIGHT_RETURN_COHORT_V042140/scope=AllOrdinarySteady/")).Contains(
                "windows-low-lowNoShoeWrite-withShoeWrite=8|8|8|0/leftLinks=0/lowNoWrite-nativeZero-nativeJoined=4|3"),"unlinked native denominator");
            foreach (var policy in new[]{"210","213","214"})
            {
                string expected=policy=="213" ? "2|2|1|1" : "3|3|2|2";
                var totals=lines.Single(l=>l.StartsWith("RIGHT_RETURN_POLICY_V042140/scope=AllOrdinarySteady/policy="+policy+"/"));
                Check.That(totals.Contains("seeded-altered-pairs-cleanZeroPairs="+expected+"/nativePositive-altered-unresolved=3|0|0/nativePositiveUntouched=3/"),
                    "conditional pairs versus the actual positive controls "+policy);
            }
            var review=lines.Single(l=>l.StartsWith("RIGHT_RETURN_RECHECK_STEP_V042140/entry-local-shared-source=2749|2754|"));
            Check.That(review.Contains("/priorVeto-free-projMm=2753|") && review.Contains("/priorReadableZero=True/") &&
                review.Contains("/reboundSeed=True/"),"compact-visible decision at the actual successor");
            var shared=lines.Single(l=>l.StartsWith("RIGHT_RETURN_RECHECK_WINDOW_V042140/entry=5947/"));
            Check.That(shared.Contains("/detailPolicies=210|210|210/") && shared.Contains("/p214=Pair|5949|5952|3|True|5951|5952/") &&
                shared.Contains("/nativeJoinedSteps-Ns=0|NA/"),"conditional 5947 pair keeps the real zero outcome");
            var first=lines.Single(l=>l.StartsWith("RIGHT_RETURN_STEP_V042100/entry-local-shared-source=5947|5949|"));
            Check.That(first.Contains("/freeKneeXYZmm=") && first.Contains("/freeAnkleXYZmm="),"shared trace retains both full forecast vectors");
        }

        private static void ArchivedRecheckBudgets()
        {
            var data=Archive213();
            foreach (float knee in new[]{0f,.02990f})
            foreach (float ankleDirection in new[]{-1f,0f,1f})
            {
                var early=Conditional213(data,2749,Budget.Policy.Free,knee,ankleDirection);
                var projected=Conditional213(data,2749,Budget.Policy.Projected,knee,ankleDirection);
                var deferred=Conditional213(data,2749,Budget.Policy.Recheck,knee,ankleDirection);
                Check.That(early.Reason==Budget.End.Pair && early.First==2755 && early.Second==2756 &&
                    projected.Seed==0 && !projected.Altered && deferred.Reason==Budget.End.Pair &&
                    deferred.Seed==2754 && deferred.First==2756 && deferred.Second==2757,"one-PRE recheck recovers the later conditional corridor");
                Check.Near(deferred.Read.Min*1000,1.34887f,.001f,"2757 conditional sole");
                var shortfall=Conditional213(data,5102,Budget.Policy.Recheck,knee,ankleDirection);
                Check.That(shortfall.Seed==5104 && shortfall.Commands==1 && shortfall.Last==5105 &&
                    shortfall.Reason==Budget.End.BudgetRejected && shortfall.Trial.State==Near.Status.Range,"no extra preparation at 5105");
                var late=Conditional213(data,5947,Budget.Policy.Recheck,knee,ankleDirection);
                Check.That(late.Seed==5949 && late.SeedFromVeto==0 && late.Reason==Budget.End.Pair &&
                    late.First==5951 && late.Second==5952 && late.Commands==3,"unprinted knee conditioned on available room");
                Check.Near(late.Read.Projected*1000,1.94996f,.001f,"5952 velocity-projected clearance");
                Check.Near(late.Read.Gap*1000,3.97518f,.001f,"5952 ankle gap");
            }
            var blocked=Conditional213(data,5947,Budget.Policy.Recheck,.031f,0f);
            Check.That(blocked.Seed==5949 && !blocked.Altered && blocked.Reason==Budget.End.BudgetRejected &&
                blocked.Trial.State==Near.Status.KneeOrAnkleGap,"an unavailable knee budget cannot be counted as a 5947 pair");
        }

        private static Budget.Lane Vetoed(in Audit.Step veto)
        {
            var lane=Prefix(2);
            var i=Input(veto,2); i.FreeProjected=Budget.StartAbove;
            lane.Visit(veto,true,i,Budget.Policy.Recheck);
            Check.That(lane.Seed==0 && lane.FirstVeto==62,"projection veto at the native PRE");
            return lane;
        }

        private static void RecheckBoundaries()
        {
            foreach (string test in new[]{"rise","flat","projectionEquality","projectionMissing","freeEquality","priorStillRising",
                "ordinary","noGate","firstReady","nonzero","mixed","write","clock","stale","identity","vetoIdentity","foreign","noInput","release"})
            {
                var prior=Row(2);
                if (test=="nonzero") { prior.Nonzero=1; prior.Impulse=.025; }
                if (test=="mixed") prior.Rejected=1;
                if (test=="write") prior.ShoeWriteAttempt=true;
                if (test=="vetoIdentity") prior.Identity=false;
                var lane=Vetoed(prior);
                var next=Row(3);
                if (test=="firstReady") next=RightNearGroundContracts.Ready(next);
                if (test=="priorStillRising") next.Min=prior.Min;
                if (test=="noGate") next.Gate="WAIT_ANCHOR";
                if (test=="clock") next.Frame.Local++;
                if (test=="stale") next.Frame.Age=.101f;
                if (test=="identity") next.Identity=false;
                if (test=="freeEquality") next.Min=Budget.StartAbove-.0001f;
                var i=Input(next,3);
                i.FreeSole=next.Min+.0004f; i.FreeProjected=.0036f;
                if (test=="flat") i.FreeSole=next.Min;
                if (test=="ordinary") i.FreeSole=next.Min-.0002f;
                if (test=="freeEquality") i.FreeSole=Budget.StartAbove;
                if (test=="projectionEquality") i.FreeProjected=Budget.StartAbove;
                if (test=="projectionMissing") i.FreeProjected=float.NaN;
                if (test=="foreign") i.Source.Sequence++;
                if (test=="release") lane.Close(true);
                else lane.Visit(next,test!="noInput",i,Budget.Policy.Recheck);
                Check.That(lane.Seed==(test=="rise" || test=="ordinary" ? 63 : 0) &&
                    lane.SeedFromVeto==(test=="rise"?62:0),"rebound eligibility "+test);
                var expected=test switch {
                    "clock"=>Budget.End.Clock,"nonzero"=>Budget.End.NativeNonzero,"mixed"=>Budget.End.ContactUnknown,
                    "write"=>Budget.End.NativeIntervention,"stale" or "identity" or "vetoIdentity"=>Budget.End.Evidence,
                    "foreign" or "noInput" or "projectionMissing"=>Budget.End.MissingReceipt,"release"=>Budget.End.NoSlowReturn,
                    "firstReady"=>Budget.End.NativeAdmission,_=>Budget.End.Open };
                Check.That(lane.Reason==expected,"causal cutoff "+test);
                if (test=="flat" || test=="noGate" || test=="projectionEquality")
                {
                    var later=Row(4); var j=Input(later,4); j.FreeSole=j.FreeProjected=.0045f;
                    lane.Visit(later,true,j,Budget.Policy.Recheck);
                    Check.That(lane.Seed==0 && lane.Reviews==1,"an unused review expires "+test);
                }
            }
            var repeated=Vetoed(Row(2));
            var nextVeto=Row(3); var second=Input(nextVeto,3); second.FreeProjected=Budget.StartAbove;
            repeated.Visit(nextVeto,true,second,Budget.Policy.Recheck);
            var rebound=Row(4); var follow=Input(rebound,4); follow.FreeSole=follow.FreeProjected=.0037f;
            // The rebound's own impulse is unknowable until its solve closes.
            rebound.Stay=rebound.Nonzero=1; rebound.Impulse=.025;
            repeated.Visit(rebound,true,follow,Budget.Policy.Recheck);
            Check.That(repeated.Vetoes==2 && repeated.Reviews==2 && repeated.SeedFromVeto==63 && repeated.Seed==64 &&
                repeated.Altered && repeated.Reason==Budget.End.Open,"each fresh veto can enable only its successor");
            var end=Row(5); repeated.Visit(end,true,Input(end,5),Budget.Policy.Recheck);
            Check.That(repeated.Reason==Budget.End.NativeNonzero && repeated.NonzeroLocal==64 && repeated.Second==0,
                "a later native contact cannot verify an altered trajectory");
        }

        private static void ReturnCohorts()
        {
            var audit=new Audit(withNearGround:true,landingPhase:true);
            void Window(int local,string motion,Audit.Start kind,float min,bool written=false)
            {
                var f=LeftReleaseContactContracts.Sample(local,local+20,local+30);
                var r=RightNearGroundContracts.Row(f); r.Motion=motion; r.Min=min;
                audit.Pre(r,kind); audit.AttachNearGround(f.Step,f.Local,RightNearGroundContracts.Input(r),default);
                if (written) audit.NoteFirstReady(f.Step,f.Local,RightFirstReadyRescue.Result.Applied);
                audit.Callback(f,f.Floor,false,"STAY",0f);
                var release=RightNearGroundContracts.Row(LeftReleaseContactContracts.Next(f));
                release.Formal=false; release.Authorized=0; release.Life="RELEASE_ON_STRONG_STANCE_EXIT";
                audit.Pre(release);
            }
            var right=LeftReleaseContactContracts.Sample(60,80,90);
            var left=right; left.Body=-41;
            audit.NoteLeftRelease(50,left); audit.NoteLeftRelease(51,left); audit.NoteRightOpportunity(right,false);
            Window(60,"STEADY",Audit.Start.Ordinary,.001f);
            Window(65,"STEADY",Audit.Start.Ordinary,.014f);
            Window(70,"STEADY",Audit.Start.Ordinary,.001f,true);
            Window(75,"TURN",Audit.Start.Ordinary,.001f);
            Window(80,"STEADY",Audit.Start.Recovery,.001f);
            audit.Seal(); var b=new StringBuilder(); audit.Append(b);
            var lines=b.ToString().Split('\n');
            var all=lines.Single(s=>s.StartsWith("RIGHT_RETURN_COHORT_V042140/scope=AllOrdinarySteady/"));
            var linked=lines.Single(s=>s.StartsWith("RIGHT_RETURN_COHORT_V042140/scope=LeftLinkedOrdinary/"));
            Check.That(all.Contains("windows-low-lowNoShoeWrite-withShoeWrite=3|2|1|1/leftLinks=2") &&
                linked.Contains("windows-low-lowNoShoeWrite-withShoeWrite=1|1|1|0/leftLinks=2"),"overlap, multiple links, high entry and native write");
            Check.That(lines.Count(s=>s.StartsWith("RIGHT_RETURN_RECHECK_WINDOW_V042140/"))==3 &&
                lines.Count(s=>s.StartsWith("RIGHT_RETURN_WINDOW_V042100/left-entry="))==2 &&
                lines.Count(s=>s.StartsWith("RIGHT_RETURN_POLICY_V042140/") && s.Contains("/noLoadCredit=True"))==6,
                "one three-way comparison per native window and separate per-policy denominators");
            var writtenWindow=lines.Single(s=>s.StartsWith("RIGHT_RETURN_RECHECK_WINDOW_V042140/entry=70/"));
            Check.That(writtenWindow.Contains("/nativeShoeWrite=True/") && writtenWindow.Contains("/p214=NativeIntervention|0|"),
                "release closes the actual competing shoe write");
        }
    }
}
