using System;
using System.Collections.Generic;
using System.Linq;
using MakemitAGA.ActiveRagdollLab.Physics;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;
using Near = MakemitAGA.ActiveRagdollLab.Physics.RightNearGroundCandidate;
using Pre = MakemitAGA.ActiveRagdollLab.Physics.RightFootPrecontact;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit;
using Rescue = MakemitAGA.ActiveRagdollLab.Physics.RightFirstReadyRescue;
using Policy = MakemitAGA.ActiveRagdollLab.Physics.RightBeforeFirstAudit.Policy;

namespace ARL.Contracts
{
    internal static partial class RightBeforeFirstContracts
    {
        private static void ShallowTests()
        {
            Check.Run("202 chronological 201 B0/B01/B02 inventory across all 30 ordinary steady windows", SteadyCohort);
            Check.Run("202 precontact emitter requires the exact verified shallow lower exit and immediate formal entry", ShallowEmitter);
            Check.Run("202 4234 observed baseline and one B write, without substituting historical endpoints after divergence", RecordedShallow);
            Check.Run("202 small-pulse coast replay of eight uncontaminated 201 windows, delayed pairs and native positive control", RecordedCoast);
            Check.Run("202 coast horizon uses each actual timestep and rejects missing contact, altered identity and excess drift", CoastBoundaries);
            Check.Run("202 shallow owner and history rejection, post-write censoring, and protected oversize recheck", ShallowBoundaries);
        }

        private static IEnumerable<string[]> FixtureWindow(string[] w,string[][] records)
        {
            int start=Array.IndexOf(records,w)+1;
            for (int j=start;j<records.Length && records[j][0] is "P" or "X";j++) yield return records[j];
        }
        private static void SteadyCohort()
        {
            var data=RowsFrom("RightSteady201").ToArray();
            int total=0, beforeFirst=0, afterFirst=0, joined=0, steps=0, oversize=0, noHigh=0, unlinked=0, infeasible=0, shallow=0;
            foreach (var w in data.Where(p=>p[0]=="W"))
            {
                var rows=FixtureWindow(w,data).Where(p=>p[0]=="P").ToArray();steps+=rows.Length;total++;
                var d=data.Single(x=>x[0]=="D" && x[1]==w[1] && x[2]==w[2]);
                var native=w[5].Split('|');bool anyReady=rows.Any(x=>I(x[7].Split('|')[1])>0);
                Check.That(anyReady==(I(native[0])>0),"native first independently found in scheduled PREs");
                int nativeCount=rows.Count(x=>x[8]=="255" && x[7].EndsWith("|True") && F(x[10])!=0f);
                Check.That(nativeCount==I(native[3]),"same-solve signed load in each formal window");
                if (nativeCount>0) joined++; else if (anyReady) afterFirst++; else
                {
                    beforeFirst++;
                    switch (d[8])
                    {
                        case "OUTSIDE_0_90_MM": oversize++; break;
                        case "NO_THREE_HIGH_PRE": noHigh++; break;
                        case "SHOE_ONLY": unlinked++; break;
                        case "NO_FEASIBLE_SHIFT": infeasible++; break;
                    }
                }
                if (d[4]=="NearGroundExit|"+(I(w[2])-1) && w[4]!="0")
                {
                    shallow++;Check.That(w[1]=="201B01" && w[2]=="4234" && d[5]=="21" && d[6]=="21|0" &&
                        d[7]=="21|0|0" && d[9]=="4237" && d[12]=="TWO_CONDITIONAL_PRE","only adjacent lower-exit example");
                }
            }
            Check.That((total,steps,joined,afterFirst,beforeFirst)==(30,272,12,5,13) &&
                (oversize,noHigh,unlinked,infeasible,shallow)==(6,4,2,1,1),"all misses and original positive controls");
        }

        private static Pre.EntryProof LiveExit(string variant,float low)
        {
            var w=new Pre();w.Select(Pre.Mode.PreviousStepExpiryReview);
            w.Evaluate(Approach(39,.017f),false,out _);
            // A genuine expiry extends a native near-ground episode before it leaves the lower edge.
            for (int n=40;n<=50;n++)
            {
                var s=Approach(n,n==40 ? .014f : n<46 ? .009f : .0002f);
                s.ControlMin=-.008f; s.Predicted=s.Min-.001f;
                var end=w.Evaluate(s,false,out bool want);
                if (n==40) {Check.That(want,"precontact starts");w.Open();}
                if (end==Pre.End.Timeout) Check.That(w.TryExtendAtExpiry(end),"real extension budget");
                else Check.That(end==Pre.End.None,"continued native auxiliary solve "+n+" "+end);
                w.CountSolve();w.CheckUnloaded(n,false);
                var callback=RowAt(n).Frame;
                if (variant=="foreignCallback" && n==42) callback.Body++;
                w.Callback(n,s.Support,variant=="unread" && n==43 ? float.NaN : n==41 ? .02f : 0f,0f,callback);
            }
            var endPose=Approach(51,low);endPose.ControlMin=-.008f;
            var reason=w.Evaluate(endPose,false,out _);w.Close(reason,51);
            var entry=Approach(variant=="skip" ? 53 : 52,variant=="highEntry" ? .0021f : .0003f);
            entry.Predicted=variant=="badPred" ? -.0031f : .000079f;
            if (variant=="foot") entry.Body++;
            if (variant=="floor") entry.Support++;
            if (variant=="swing") entry.Swing=true;
            if (variant=="stale") entry.Age=.2f;
            if (variant=="lift") entry.Lift=true;
            w.Evaluate(entry,false,out _);
            var f=RowAt(entry.Local).Frame;var proof=w.ProofAtEntry(f);w.AfterFormalEvent();
            Check.That(!w.ProofAtEntry(f).MatchesShallowExit(f,40),"consumed link");return proof;
        }
        private static void ShallowEmitter()
        {
            foreach (var kind in new[]{"valid","skip","foot","floor","swing","stale","lift","foreignCallback","unread","highEntry","badPred"})
            foreach (float low in new[]{-.000001043081f,-.000002f,MathF.BitDecrement(-.000002f),-.000001f,.0081f})
            {
                var proof=LiveExit(kind,low);var f=RowAt(52).Frame;
                Check.That(proof.MatchesShallowExit(f,40)==(kind=="valid" && low>=-.000002f && low<-.000001f),"closed band, identity and cut "+kind+" "+low);
                Check.That(!proof.Matches(f,40) && !proof.MatchesShallowExit(f,39),"original scope and linked origin");
            }
        }

        private static void RecordedShallow()
        {
            var data=RowsFrom("RightSteady201").ToArray();
            var w=data.Single(p=>p[0]=="W" && p[1]=="201B01" && p[2]=="4234");
            var source=data.Single(p=>p[0]=="G");float low=F(source[3].Split('|')[0])*.001f;
            foreach (string arm in new[]{ArmA,ArmB})
            {
                var historical=arm==ArmA ? Policy.ObserveShallowExit : Policy.ApplyShallowExit;
                var a=new Audit(beforeFirst:true,earlyPolicy:historical);
                var shoe=new Shoe();Frame prior=default;Near.Trial? previous=null;bool peer=false;
                foreach (var p in FixtureWindow(w,data))
                {
                    var r=ArchivedRow(p,w[3].Split('|'));var f=r.Frame;
                    if (p[0]=="X") {a.Pre(r);continue;}
                    r.LinkedPrecontact=I(w[4]);
                    // The episode/entry geometry and timing are recorded. Callback identity is tested at the emitter separately.
                    var proof=f.Local==4234 ? new Pre.EntryProof(f,4212,Pre.End.NearGroundExit,4233,21,21,21,true,low) : default;
                    a.Pre(r,f.Local==4234 ? Audit.Start.Ordinary : Audit.Start.None,proof);
                    var input=ArchivedInput(r,p,ref peer);input.Ankle.Drag=.25f;
                    if (p[19]!="NA") { var free=p[19].Split('|');input.FreeSole=F(free[0])*.001f;input.FreeProjected=F(free[1])*.001f; }
                    var trial=ArchivedTrial(p[16],f.Step.Dt);
                    var follow=previous.HasValue ? ArchivedTrial(p[17],f.Step.Dt,previous.Value.End) : null;
                    var seed=trial.HasValue ? new Rescue.SeedReceipt(f,trial.Value) : (Rescue.SeedReceipt?)null;
                    var carried=previous.HasValue && follow.HasValue ? new RightBeforeFirstAudit.FollowReceipt(prior,f,previous.Value.End,follow.Value) : (RightBeforeFirstAudit.FollowReceipt?)null;
                    var action=a.CompleteShoe(f.Step,f.Local,input,historical,Rescue.ForArm(arm),shoe,seed,carried);
                    if (f.Local==4237)
                    {
                        Check.Near(trial.Value.End.FootY*1000f,-.805069804f,.00001f,"measured small seed");
                        Check.That(action==(arm==ArmA ? Rescue.Result.Observed : Rescue.Result.Applied),"owner check at original PRE");
                        if (arm==ArmB) break; // no native B endpoint for the newly issued command
                    }
                    ArchivedHit(a,r,p);prior=f;previous=trial;
                }
                var report=Report(a);var edge=Event(report,"RIGHT_SHALLOW_EXIT_V");
                Check.That(Get(edge,"candidate-cleanPrior")=="4237|3" && shoe.Checks==1 && shoe.PreWrites==(arm==ArmA ? 0 : 1),"single original-owner port");
                if (arm==ArmA) { Has(report,"/geometry=TWO_CONDITIONAL_PRE");Has(edge,"/nativeOutcome=NoFirst");Has(edge,"/first-full-joined-count-signedNs=0|0|0|0|0"); }
                else { Has(edge,"/nativeOutcome=Unknown");Check.That(shoe.Published==1,"exactly one physical publication"); }
            }
        }

        private static void RecordedCoast()
        {
            var data=RowsFrom("RightSteady201").ToArray();int studied=0,delayed=0;
            var masks=new Dictionary<int,int> {{2667,6},{3451,6},{4954,0},{5130,0},{3490,0},{4243,4},{4812,6},{4876,0}};
            foreach (var w in data.Where(x=>x[0]=="W" && masks.ContainsKey(I(x[2]))))
            {
                var ids=w[3].Split('|'); int o=I(w[2]);var d=data.Single(x=>x[0]=="D" && x[1]==w[1] && x[2]==w[2]);
                var link=d.Skip(3).Take(5).ToArray();var a=new Audit(beforeFirst:true,earlyPolicy:Policy.ApplyShallowExit);var shoe=new Shoe();bool peer=false;
                foreach (var p in FixtureWindow(w,data))
                {
                    var r=ArchivedRow(p,ids);var f=r.Frame;
                    if (p[0]=="X") {a.Pre(r);continue;}
                    r.LinkedPrecontact=I(w[4]);var e=link[1].Split('|');
                    var proof=f.Local==o ? new Pre.EntryProof(f,I(w[4]),Enum.Parse<Pre.End>(e[0]),I(e[1]),I(link[2]),I(link[3].Split('|')[0]),I(link[4].Split('|')[0])) : default;
                    a.Pre(r,f.Local==o ? Audit.Start.Ordinary : Audit.Start.None,proof);
                    var input=ArchivedInput(r,p,ref peer);input.Ankle.Drag=.25f;
                    var trial=ArchivedTrial(p[16],f.Step.Dt);
                    var seed=trial.HasValue ? new Rescue.SeedReceipt(f,trial.Value) : (Rescue.SeedReceipt?)null;
                    a.CompleteShoe(f.Step,f.Local,input,Policy.ApplyShallowExit,Rescue.Mode.Off,shoe,seed,null);
                    ArchivedHit(a,r,p);
                }
                var report=Report(a);var coast=Event(report,"RIGHT_CAPPED_COAST_V");
                Check.That(shoe.PreWrites==0 && Get(coast,"state-count-bandMask")=="Complete|3|"+masks[o],"same reference and no writes "+o+" "+coast);
                if (masks[o]==6) delayed++;
                if (o==4243)
                {
                    var x=Get(coast,"nativeFirstLost-writeAt-windowJoined-signedNs").Split('|');
                    Check.That(x[1]=="0" && x[2]=="14","prior oversize is not sufficient to alter a natural positive");
                    Check.Near(F(x[3]),81.7521439f,.00003f,"same-floor signed sum");
                }
                studied++;
            }
            Check.That(studied==8 && delayed==3,"two before-first misses plus one window that later had a native first");
        }

        private static void CoastBoundaries()
        {
            foreach (var k in new[]{"mixed","noOwner","missing","nonzero","stale","overRange","release","nativeFirst"})
            {
                var mode=Policy.ApplyShallowExit;var a=new Audit(beforeFirst:true,earlyPolicy:mode);var foot=new Shoe();
                for (int n=40;n<=45;n++)
                {
                    var r=RowAt(n);r.LinkedPrecontact=32;
                    r.Frame.Step.Dt=n==43 ? (k=="overRange" ? .091f : .012f) : n==44 ? .024f : .020f;
                    if (n==44 && k=="release") {r.Formal=false;r.Authorized=0;a.Pre(r);break;}
                    if (n==44 && k=="nativeFirst") {r=RightNearGroundContracts.Ready(r);r.Min=r.Pred=-.0029f;}
                    if (n==44 && k=="stale") r.Frame.Age=.101f;
                    a.Pre(r,n==40 ? Audit.Start.Ordinary : Audit.Start.None,n==40 ? Proof(r.Frame,32) : default);
                    var i=Input(r,n==42 ? .00325f : .001f);i.Ankle.Drag=.25f;
                    foot.WrongOwner=n==42 && k=="noOwner";
                    a.CompleteShoe(r.Frame.Step,n,i,mode,Rescue.Mode.Off,foot,null,null);
                    if (!(n==43 && k=="missing")) Hit(a,r,n==43 && k=="nonzero" ? .02f : 0f);
                }
                var text=Report(a);var row=Event(text,"RIGHT_CAPPED_COAST_V");
                string expected=k switch {"noOwner"=>"NoOwner|0", "missing" or "nonzero"=>"Receipt|1", "stale"=>"Geometry|1",
                    "overRange"=>"Range|1","release"=>"WindowEnded|1", _=>"Complete|3"};
                Check.That(Get(row,"state-count-bandMask").StartsWith(expected+"|") && foot.PreWrites==0,"conditional cut "+k+" "+row);
                if (k=="nativeFirst") Check.That(Get(row,"nativeFirstLost-writeAt-windowJoined-signedNs").StartsWith("1|0|"),"protected native first geometry loss");
                if (k!="mixed") continue;
                float v=-.9f/.020f,y=-.9f; v*=1f-.25f*.012f; y+=v*.012f;
                var h2=Get(row,"H2").Split('|');var native=RowAt(44);
                Check.Near(F(h2[1]),native.Min*1000f+y,.00002f,"free drift through the actual second dt");
                Check.Near(F(h2[2]),native.Pred*1000f+y+v*.024f,.00002f,"projection over the destination dt");
            }
        }

        private static void ShallowBoundaries()
        {
            foreach (var kind in new[]{"valid","dirty","unread","linked","entryFive","gap","missing","wrongOwner","badSeed","oversize","afterWrite"})
            {
                var mode=Policy.ApplyShallowExit;var a=new Audit(beforeFirst:true,earlyPolicy:mode);var foot=new Shoe();
                for (int j=0;j<7;j++)
                {
                    int n=40+j;var r=RowAt(n);r.LinkedPrecontact=kind=="linked" ? 33 : 32;
                    var proof=new Pre.EntryProof(r.Frame,32,Pre.End.NearGroundExit,39,7,7,7,true,-.0000015f);
                    if (kind=="afterWrite") proof=Proof(r.Frame,r.LinkedPrecontact);
                    if (j==0) {r.Geometry="ENTRY";r.Gate="NO_AUTHORIZED_CONTACT"; if(kind=="entryFive")r.FivePoints=false;}
                    if (j==3 && kind=="gap") r.Frame.Gap=.00501f;
                    a.Pre(r,j==0 ? Audit.Start.Ordinary : Audit.Start.None,j==0 ? proof : default);
                    var i=Input(r,j==3 ? kind is "oversize" or "afterWrite" ? .00315f : .0023f : .001f);
                    foot.WrongOwner=kind=="wrongOwner";if (kind=="missing" && j==3)i.State=MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffHeight.Status.MissingReceipt;
                    Rescue.SeedReceipt? seed=null;
                    if (kind=="badSeed" && j==3)
                    {
                        var inconsistent=Near.Plan(r,i,default,false);inconsistent.FootY-=1f;
                        seed=new Rescue.SeedReceipt(r.Frame,inconsistent);
                    }
                    a.CompleteShoe(r.Frame.Step,n,i,mode,Rescue.Mode.Off,foot,seed,null);
                    if (j==4 && kind=="afterWrite") a.BeforeFirst.NotePhysical(r.Frame.Step,n,Rescue.Result.Applied);
                    Hit(a,r,j==1 ? kind=="dirty" ? .01f : kind=="unread" ? float.NaN : 0f : 0f);
                }
                var report=Report(a);
                Check.That(foot.PreWrites==(kind=="valid" ? 1 : 0) && foot.PostWrites==0,"admitted evidence "+kind);
                if(kind=="oversize") Check.That(!report.Contains("\nRIGHT_SHOE_RECHECK_V"),"new scope cannot arm existing recheck");
                if(kind=="wrongOwner")Has(report,"/nativeOutcome=OwnerUnavailable");
                if(kind=="afterWrite")Has(report,"/state-count-bandMask=Physical|1|");
            }
        }
    }
}
