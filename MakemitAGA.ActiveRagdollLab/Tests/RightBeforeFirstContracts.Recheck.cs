using System;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Physics;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit;
using H = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffHeight;
using Near = MakemitAGA.ActiveRagdollLab.Physics.RightNearGroundCandidate;
using Rescue = MakemitAGA.ActiveRagdollLab.Physics.RightFirstReadyRescue;

namespace ARL.Contracts
{
    internal static partial class RightBeforeFirstContracts
    {
        private static void RecheckTests()
        {
            Check.Run("200 single consecutive recheck from the new original command, live owner and closed previous solve", RecheckBoundaries);
            Check.Run("200 original must fail only the cap and the recheck cap includes its exact upper bound", TriggerAndCap);
            Check.Run("200 one-step recheck and native-first actuator share one physical write", RecheckArbitration);
            Check.Run("200 post-first extra band records only valid same-state geometry and never spends its command", PostCapBand);
            Check.Run("200 recheck counters survive 64 windows and allocate no hot managed bytes", RecheckAllocation);
            Check.Run("200 chronological decisions on thirteen real runs preserve known positive controls", RecheckHistory);
            Check.Run("200 replays 199 B physical impulses and the 3976 post-first read-only candidate", Recorded199);
        }

        private static void RecheckBoundaries()
        {
            string[] cases={"eligible","uncached","staleSeed","heldSource","duplicate","wrongFirstOwner","wrongNextOwner",
                "nextOverCap","nextHold","missingHook","noHit","unread","exit","unmatched","release","restart","floor","body",
                "continuity","epoch","gap","turn","anchor","age","full","missingInput","coupled","budget","badEndpoint",
                "foreignArm","noLink","writeFault","publishFault"};
            foreach (string arm in new[]{ArmA,ArmB})
            foreach (string kind in cases)
            {
                var audit=Actuator(arm);var foot=new Shoe { WrongOwner=kind=="wrongFirstOwner" };
                BeginSelection(audit,foot,arm,scoped:kind!="noLink",freeAtChoice:.00315f);
                var trigger=RowAt(42);
                if (kind!="noHit") Hit(audit,trigger,kind=="unread" ? float.NaN : 0f);
                if (kind=="exit") audit.Callback(trigger.Frame,trigger.Authorized,false,"EXIT",float.NaN);
                if (kind=="unmatched") audit.UnmatchedCallback();
                Check.That(foot.PreWrites==0 && foot.Published==0,"oversized original never writes");
                if (kind=="release") Release(audit,43);
                var row=RowAt(kind=="gap" ? 44 : 43);
                if (kind=="heldSource") { row.Frame.Source=trigger.Frame.Source;row.Frame.Step.SourceSequence=trigger.Frame.Source.Sequence; }
                if (kind=="floor") row.Authorized=++row.Frame.Floor;
                if (kind=="body") row.Frame.Body++;
                if (kind=="continuity") row.Frame.Continuity++;
                if (kind=="epoch") { row.Frame.Source.Epoch++;row.Frame.Step.Epoch++; }
                if (kind=="turn") row.Motion="TURN";
                if (kind=="anchor") row.Gate="WAIT_ANCHOR";
                if (kind=="age") row.Frame.Age=.101f;
                if (kind=="full") row=RightNearGroundContracts.Full(row);
                audit.Pre(row,kind=="restart" ? Audit.Start.Recovery : Audit.Start.None);
                var i=Input(row,kind=="nextOverCap" ? .00305f : kind=="nextHold" ? .001f : .002725f);
                i.Ankle.Raw=i.Ankle.Issued=new Vector3(-3f,3f,4f);
                var trial=Near.Plan(row,i,default,false);
                if (kind=="missingInput") i.State=H.Status.MissingReceipt;
                if (kind=="coupled") trial.End.LowerY=.0002f;
                if (kind=="budget") trial.FootY=-200f;
                if (kind=="badEndpoint") trial.Min=.004f;
                Rescue.SeedReceipt? seed=kind=="uncached" ? null : new Rescue.SeedReceipt(
                    kind=="staleSeed" ? trigger.Frame : row.Frame,kind=="staleSeed" ? default : trial);
                foot.WrongOwner=kind=="wrongNextOwner";
                foot.WriteFault=kind=="writeFault"; foot.PublishFault=kind=="publishFault";
                foot.Ready=row.Ready;
                Rescue.Result action=Rescue.Result.None;
                if (kind!="missingHook")
                    action=audit.CompleteShoe(row.Frame.Step,row.Frame.Local,i,Policy200(kind=="foreignArm" ? "retired" : arm),Rescue.ForArm(kind=="foreignArm" ? "retired" : arm),foot,seed,null);
                if (kind=="duplicate")
                {
                    audit.Pre(trigger,Audit.Start.Ordinary); audit.Pre(row);
                    Check.That(audit.CompleteShoe(row.Frame.Step,row.Frame.Local,i,Policy200(arm),Rescue.ForArm(arm),foot,seed,null)==Rescue.Result.None,"same solve never issues twice");
                }
                Hit(audit,row);
                var later=RowAt(row.Frame.Local+1);audit.Pre(later);Drive(audit,foot,later,Input(later,.00225f),arm);Hit(audit,later);
                Release(audit,later.Frame.Local+1);
                bool eligible=kind is "eligible" or "uncached" or "staleSeed" or "heldSource" or "duplicate" or "wrongNextOwner" or "writeFault" or "publishFault";
                bool sent=eligible && kind!="wrongNextOwner" && arm==ArmB;
                Check.That(foot.PreWrites==(sent ? 1 : 0) && foot.PostWrites==0,"one adjacent solve only: "+arm+" "+kind);
                var report=Report(audit);
                if (kind=="noLink") { Check.That(!report.Contains("\nRIGHT_SHOE_RECHECK_V"),"no entry proof");continue; }
                var detail=Event(report,"RIGHT_SHOE_RECHECK_V");
                string state=kind switch {
                    "wrongFirstOwner"=>"TriggerOwnerUnavailable","nextOverCap"=>"StillOverCap","nextHold"=>"NoShift",
                    "missingHook" or "foreignArm"=>"MissedCommand","noHit" or "unread" or "exit" or "unmatched"=>"PriorSolveUnknown",
                    "release" or "restart" or "floor" or "body" or "continuity" or "epoch" or "gap"=>"WindowEnded",
                    "turn" or "anchor" or "age" or "full"=>"HighEnded","missingInput" or "coupled" or "budget" or "badEndpoint"=>"InvalidCandidate",_=>"Qualified"};
                Check.That(Get(detail,"result")==state,kind+" "+detail);
                if (!eligible) continue;
                var expected=kind=="wrongNextOwner" ? Rescue.Result.OwnerUnavailable : arm==ArmA ? Rescue.Result.Observed :
                    kind=="writeFault" ? Rescue.Result.WriteFault : kind=="publishFault" ? Rescue.Result.PublishFault : Rescue.Result.Applied;
                Check.That(action==expected && foot.Checks==2,"both owner checks or sticky fault: "+kind);
                if (action==Rescue.Result.Applied)
                {
                    Check.That(foot.Original.x==-3f && foot.Net.x==-3f && foot.Net.z==4f && foot.Original.y==3f &&
                        foot.Net.y<3f && foot.Published==1,"use the new shoe command, retain tangents");
                    Check.Near(foot.Net.y,trial.FootY,1e-5f,"use zero-offset plan from 43");
                }
            }
        }

        private static void TriggerAndCap()
        {
            foreach (string arm in new[]{ArmA,ArmB})
            foreach (string kind in new[]{"ok","overModel","shin","wrongFoot","overBudget","badFootprint","ownerCheckMissing"})
            foreach (float drop in new[]{.00030f,.00090f,MathF.BitIncrement(.00090f)})
            {
                var a=Actuator(arm);var shoe=new Shoe();
                for (int n=40;n<=43;n++)
                {
                    var row=RowAt(n);row.LinkedPrecontact=33;
                    a.Pre(row,n==40 ? Audit.Start.Ordinary : Audit.Start.None,n==40 ? Proof(row.Frame,33) : default);
                    var i=Input(row,n<42 ? .001f : n==42 ? .00315f : .00195f+drop);
                    var trial=Near.Plan(row,i,default,false);
                    if (n==42)
                    {
                        if (kind=="overModel") trial.End.FootY=-.0031f;
                        if (kind=="shin") trial.KneeY+=1f;
                        if (kind=="wrongFoot") i.Foot++;
                        if (kind=="overBudget") trial.FootY=-300f;
                        if (kind=="badFootprint") i.FreeFootprint=default;
                    }
                    if (n==43) trial.End.FootY=-drop;
                    var seed=new Rescue.SeedReceipt(row.Frame,trial);
                    if (n==42 && kind=="ownerCheckMissing")
                        a.BeforeFirst.Visit(row.Frame.Step,n,i,seed);
                    else a.CompleteShoe(row.Frame.Step,n,i,Policy200(arm),Rescue.ForArm(arm),shoe,seed,null);
                    Hit(a,row);
                }
                Release(a,44);
                bool accepted=kind=="ok" && drop<=.00090f;
                Check.That(shoe.PreWrites==(arm==ArmB && accepted ? 1 : 0),"original qualification and inclusive next cap");
                var text=Report(a);
                if (kind=="ok" || kind=="ownerCheckMissing")
                {
                    var row=Event(text,"RIGHT_SHOE_RECHECK_V");
                    string result=kind=="ownerCheckMissing" ? "MissingOwnerCheck" : accepted ? "Qualified" : "StillOverCap";
                    Check.That(Get(row,"result")==result,"coverage for "+kind+" "+drop);
                }
                else Check.That(!text.Contains("\nRIGHT_SHOE_RECHECK_V"),"the initial cap must be the only failure: "+kind);
            }
        }

        private static void RecheckArbitration()
        {
            foreach (string arm in new[]{ArmA,ArmB})
            {
                var a=Actuator(arm);var shoe=new Shoe();
                BeginSelection(a,shoe,arm,freeAtChoice:.00315f);Hit(a,RowAt(42));
                var test=RowAt(43);a.Pre(test);Drive(a,shoe,test,Input(test,.002725f),arm);Hit(a,test);
                // A later original hold can still make the shared 1/2 actuator eligible on the control arm.
                var hold=RowAt(44);a.Pre(hold);Drive(a,shoe,hold,Input(hold),arm);Hit(a,hold);
                var ready=RightNearGroundContracts.Ready(RowAt(45));a.Pre(ready);Drive(a,shoe,ready,Input(ready,.00228f),arm);Hit(a,ready);
                var joined=RightNearGroundContracts.Full(RowAt(46));a.Pre(joined);Drive(a,shoe,joined,Input(joined),arm);Hit(a,joined,5.5f);
                Release(a,47);
                Check.That(shoe.PreWrites==(arm==ArmB ? 1 : 0) && shoe.PostWrites==(arm==ArmA ? 1 : 0) && shoe.Published==1,"one physical command across both paths");
                string text=Report(a);
                Has(text,"/band=Additional/scoped-withheld-written-ownerMiss-fault=0|0|0|0|0");
                Has(text,arm==ArmA ? "/windowJoined-noJoin-unknown-postFirst=0|0|0|1" : "/windowJoined-noJoin-unknown-postFirst=1|0|0|0");
            }
        }

        private static void PostCapBand()
        {
            foreach (string arm in new[]{ArmA,ArmB})
            foreach (var sample in new[]{(.00050f,true),(MathF.BitIncrement(.00050f),true),(.00090f,true),
                (MathF.BitIncrement(.00090f),true),(.00070f,false)})
            {
                var (drop,validGeometry)=sample;
                var a=Actuator(arm);var shoe=new Shoe();
                for (int n=50;n<=53;n++)
                {
                    var row=n==53 ? RightNearGroundContracts.Ready(RowAt(n)) : RowAt(n);
                    a.Pre(row,n==50 ? Audit.Start.Ordinary : Audit.Start.None);
                    var i=Input(row,n==53 ? .00195f+drop : .001f);
                    var t=Near.Plan(row,i,default,false);
                    if (n==53)
                    {
                        Check.That(t.State==Near.Status.Shift,"native-first candidate");
                        t.End.FootY=-drop;
                        if (!validGeometry) t.Gap=float.NaN;
                    }
                    shoe.Ready=row.Ready;
                    a.CompleteShoe(row.Frame.Step,n,i,Policy200(arm),Rescue.ForArm(arm),shoe,new Rescue.SeedReceipt(row.Frame,t),null);
                    Hit(a,row);
                }
                Release(a,54);
                string h2=Event(Report(a),"RIGHT_SHOE_H2_FORECAST_");
                bool recorded=validGeometry && drop>.00050f && drop<=.00090f;
                Check.That((Get(h2,"postFirstOver050-offset-min-projected-gapMm")!="NA")==recorded &&
                    shoe.PostWrites==(drop<=.00050f ? 1 : 0) && shoe.PreWrites==0,"the post-first physical cap and read-only interval are independent");
            }
        }

        private static void RecheckAllocation()
        {
            static void RunWindow(Audit a,Shoe shoe,string arm,int w)
            {
                int n=20+8*w;
                BeginSelection(a,shoe,arm,n,freeAtChoice:.00315f);Hit(a,RowAt(n+2));
                var next=RowAt(n+3);a.Pre(next);Drive(a,shoe,next,Input(next,.002725f),arm);Hit(a,next);
                var first=RightNearGroundContracts.Ready(RowAt(n+4));a.Pre(first);Drive(a,shoe,first,Input(first),arm);Hit(a,first);
                var second=RightNearGroundContracts.Full(RowAt(n+5));a.Pre(second);Drive(a,shoe,second,Input(second),arm);Hit(a,second,2f);
                Release(a,n+6);
            }
            foreach (string arm in new[]{ArmA,ArmB})
            {
                var warm=Actuator(arm);var port=new Shoe();
                for (int i=0;i<88;i++) RunWindow(warm,port,arm,i);
                var a=Actuator(arm);var shoe=new Shoe();
                long allocated=Check.HotPathBytes(()=>{for (int i=0;i<80;i++) RunWindow(a,shoe,arm,i);});
                Check.That(allocated==0,"recheck hot path allocated "+allocated+" bytes on "+arm);
                var summary=Event(Report(a),"RIGHT_SHOE_RECHECK_SUMMARY_");
                Check.That(Get(summary,"controls-writes-ownerMiss-fault")==(arm==ArmA ? "80|0|0|0" : "0|80|0|0") &&
                    Get(summary,"immediateJoined-signedNs")=="80|160" && shoe.Checks==160,"outcomes counted beyond retained details");
            }
        }
    }
}
