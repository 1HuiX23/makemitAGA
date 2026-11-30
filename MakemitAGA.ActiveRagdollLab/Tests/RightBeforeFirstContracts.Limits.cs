using System;
using System.Collections.Generic;
using System.Linq;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Physics;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit;
using H = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffHeight;
using Near = MakemitAGA.ActiveRagdollLab.Physics.RightNearGroundCandidate;
using Policy = MakemitAGA.ActiveRagdollLab.Physics.RightBeforeFirstAudit.Policy;
using Rescue = MakemitAGA.ActiveRagdollLab.Physics.RightFirstReadyRescue;

namespace ARL.Contracts
{
    internal static partial class RightBeforeFirstContracts
    {
        private const string ArmA=PelvisDynamicReceiverIsolation.DynamicHipArmA, ArmB=PelvisDynamicReceiverIsolation.DynamicHipArmB;
        private static void LimitTests()
        {
            Check.Run("199 drop caps, scope, cap controls and native-first arbitration", Limits);
            Check.Run("199 forecast freezes the actual first command and separately reads geometry, impulse and release", Forecasts);
            Check.Run("199 chronological comparison of both caps in eleven archived runs", WiderHistory);
            Check.Run("199 replays the three separately recorded physical 198B command paths", ChangedSolves198);
        }
        private static string Event(string text,string prefix) => text.Split('\n').Single(s=>s.StartsWith(prefix));
        // The 199 fixtures exercise the original split drop limits independently of the live arm names.
        private static Policy Policy199(string arm) => arm==ArmA ? Policy.Apply050 : Policy.Apply090;
        private static Audit Actuator199(string arm) => new Audit(withNearGround:true,withHighClearance:true,
            firstReady:Rescue.Mode.Apply,beforeFirst:true,earlyPolicy:Policy199(arm));
        private static Rescue.Result Drive199(Audit a,Shoe foot,in Audit.Step row,in H.Input input,string arm)
        {
            foot.Ready=row.Ready;
            var seed=a.AttachNearGround(row.Frame.Step,row.Frame.Local,input,default,out var follow);
            return a.CompleteShoe(row.Frame.Step,row.Frame.Local,input,Policy199(arm),Rescue.Mode.Apply,foot,seed,follow);
        }
        private static void Limits()
        {
            foreach (var arm in new[]{ArmA,ArmB})
            foreach (float drop in new[]{.00030f,.00050f,MathF.BitIncrement(.00050f),.00073f,.00090f,MathF.BitIncrement(.00090f)})
            foreach (bool scoped in new[]{true,false})
            {
                var a=Actuator199(arm);var shoe=new Shoe();
                for (int n=40;n<=42;n++)
                {
                    var r=RowAt(n); r.LinkedPrecontact=32;
                    a.Pre(r,n==40 ? Audit.Start.Ordinary : Audit.Start.None,n==40 && scoped ? Proof(r.Frame,32) : default);
                    var i=Input(r,n==42 ? .00195f+drop : .001f);
                    i.Ankle.Raw=i.Ankle.Issued=new Vector3(3f,2f,-4f);
                    var trial=Near.Plan(r,i,default,false);
                    // The boundary being checked is the candidate's float displacement; avoid
                    // rounding it once more through the synthetic free-position subtraction.
                    if (n==42) { Check.That(trial.State==Near.Status.Shift,"real one-shoe plan"); trial.End.FootY=-drop; }
                    shoe.Ready=0;
                    a.CompleteShoe(r.Frame.Step,n,i,Policy199(arm),Rescue.Mode.Apply,shoe,new Rescue.SeedReceipt(r.Frame,trial),null);
                    Hit(a,r);
                }
                bool extra=drop>.00050f && drop<=.00090f;
                bool apply=scoped && drop<=(arm==ArmA ? .00050f : .00090f);
                bool held=scoped && arm==ArmA && extra;
                Check.That(shoe.PreWrites==(apply ? 1 : 0),"inclusive cap, no clamping or out-of-scope issue");
                // A capped window may still acquire a later hold and use its independent post-first rule.
                var h=RowAt(43);a.Pre(h);Drive199(a,shoe,h,Input(h),arm);Hit(a,h);
                var one=RightNearGroundContracts.Ready(RowAt(44));a.Pre(one);Drive199(a,shoe,one,Input(one,.00228f),arm);Hit(a,one);
                var two=RightNearGroundContracts.Full(RowAt(45));a.Pre(two);Drive199(a,shoe,two,Input(two),arm);Hit(a,two,-2f);
                Release(a,46);
                var text=Report(a);
                Check.That(shoe.PostWrites==(apply ? 0 : 1),"no second physical writer");
                if (held)
                {
                    Has(text,"/scope=ADJACENT_VERIFIED/action=WITHHELD_AT_CAP");
                    Has(text,"/band=Additional/scoped-withheld-written-ownerMiss-fault=1|1|0|0|0/immediateJoined=0/windowJoined-noJoin-unknown-postFirst=0|0|0|1");
                }
                if (apply) Has(text,"/band="+(extra ? "Additional" : "Common")+"/scoped-withheld-written-ownerMiss-fault=1|0|1|0|0");
            }
            foreach (bool owns in new[]{true,false})
            {
                var control=Actuator199(ArmA);var portA=new Shoe { WrongOwner=!owns };
                for (int n=60;n<=64;n++)
                {
                    var r=RowAt(n);r.LinkedPrecontact=52;
                    if (n==63) r=RightNearGroundContracts.Ready(r);
                    if (n==64) r=RightNearGroundContracts.Full(r);
                    control.Pre(r,n==60 ? Audit.Start.Ordinary : Audit.Start.None,n==60 ? Proof(r.Frame,52) : default);
                    Drive199(control,portA,r,Input(r,n==62 ? .00268f : .001f),ArmA);
                    Hit(control,r,n==64 ? 2f : 0f);
                }
                Release(control,65);
                Check.That(portA.Checks==1 && portA.PreWrites+portA.PostWrites+portA.Published==0,"single read-only A owner check");
                var report=Report(control);
                Has(report,owns ? "/action=WITHHELD_AT_CAP/" : "/action=OwnerUnavailable/");
                Has(report,"/band=Additional/scoped-withheld-written-ownerMiss-fault="+
                    (owns ? "1|1|0|0|0/immediateJoined=1/windowJoined-noJoin-unknown-postFirst=1|0|0|0" :
                            "1|0|0|1|0/immediateJoined=0/windowJoined-noJoin-unknown-postFirst=0|0|0|0"));
            }
            // Expanding the pre-first cap does not change the older post-first 0.50 mm cap.
            var late=Actuator199(ArmB);var port=new Shoe();
            for (int n=50;n<=53;n++)
            {
                var r=n==53 ? RightNearGroundContracts.Ready(RowAt(n)) : RowAt(n);
                late.Pre(r,n==50 ? Audit.Start.Ordinary : Audit.Start.None);Drive199(late,port,r,Input(r,n==53 ? .00268f : .001f),ArmB);Hit(late,r);
            }
            Check.That(port.PreWrites+port.PostWrites==0,"0.73 mm remains over the post-first limit");
        }

        private static void Forecasts()
        {
            foreach (string arm in new[]{ArmA,ArmB})
            foreach (string test in new[]{"joined","rebound","missedHook","badInput","foreignInput","invalidLaw","noFootprint","gapNaN","interrupted",
                "release","releaseUnread","H1unread","H1impulse","H1cancel","badGeom","changedDt","zeroH2","openH2","unreadH2","duplicate"})
            {
                var a=Actuator(arm);var shoe=new Shoe();BeginSelection(a,shoe,arm);Hit(a,RowAt(42));
                var one=RightNearGroundContracts.Ready(RowAt(43));a.Pre(one);
                var i=Input(one,.002404f,.002858f);i.FreeDelta=Vector3.up*.004512f;
                if (test=="badInput") i.State=H.Status.Pulse;
                if (test=="foreignInput") i.Foot--;
                if (test=="invalidLaw") i.Ankle.Cap=-1;
                if (test=="noFootprint") i.FreeFootprint=default;
                if (test=="gapNaN") i.FreeDelta=new Vector3(float.NaN,0f,0f);
                if (test!="missedHook") Drive(a,shoe,one,i,arm);
                if (test=="duplicate") Drive(a,shoe,one,Input(one,.001f,.001f),arm);
                if (test=="H1cancel") { Hit(a,one,2f);Hit(a,one,-2f); }
                else Hit(a,one,test is "H1unread" or "releaseUnread" ? float.NaN : test=="H1impulse" ? 1f : 0f);
                if (test is "release" or "releaseUnread") Release(a,44);
                else if (test=="interrupted") a.Pre(RowAt(45),Audit.Start.Recovery);
                else
                {
                    var two=test=="rebound" ? RowAt(44) : RightNearGroundContracts.Full(RowAt(44));
                    if (test=="rebound") {two.Min=.002404f;two.Pred=.002858f;two.Frame.Gap=.004512f;}
                    if (test=="badGeom") two.Geometry="OBSERVER";
                    if (test=="changedDt") two.Frame.Step.Dt*=.5f;
                    a.Pre(two);Drive(a,shoe,two,Input(two),arm);
                    Hit(a,two,test=="unreadH2" ? float.NaN : test is "zeroH2" or "rebound" ? 0f : -2f);
                    if (test!="openH2") Release(a,45);
                }
                var row=Event(Report(a),"RIGHT_SHOE_H2_FORECAST_");
                string result=test switch {
                    "badInput" or "foreignInput" or "invalidLaw" or "noFootprint" or "gapNaN" or "missedHook"=>"NoForecast",
                    "interrupted"=>"OpenFirst","release"=>"Release","H1unread" or "releaseUnread"=>"FirstCallbackUnknown","H1impulse" or "H1cancel"=>"FirstImpulse",
                    "badGeom"=>"NoGateGeometry","changedDt"=>"DifferentStepLength",_=>"Compared" };
                Check.That(Get(row,"comparison")==result,"H2 readback "+test);
                if (result=="Compared")
                {
                    var forecast=Get(row,"forecastH2-min-projected-gapMm").Split('|');
                    Check.Near(F(forecast[0]),2.404f,1e-5f,"post-pulse actual state, no seed added twice");
                    Check.Near(F(forecast[1]),2.858f,1e-5f,"projected clearance fixed at the first PRE");
                    Check.Near(F(forecast[2]),4.512f,1e-5f,"3D ankle separation");
                    if (test=="rebound") Has(row,"/actualMinusForecastMm=0|0|0/");
                }
                else Check.That(Get(row,"actualMinusForecastMm")=="NA","unscored endpoint");
                if (result=="NoForecast") Check.That(Get(row,"forecastH2-min-projected-gapMm")=="NA","missing capture stays unknown");
                if (test is "joined" or "duplicate") Check.Near(F(Get(row,"H2JoinedSignedNs")),-2f,0f,"closed signed floor impulse");
                if (test is "openH2" or "zeroH2" or "rebound" or "release" or "releaseUnread" or "unreadH2")
                    Check.That(Get(row,"H2JoinedSignedNs")=="NA","prediction never supplies load credit");
                Check.That(shoe.PreWrites==1 && shoe.PostWrites==0,"read-only after the physical pulse");
            }
        }

        private static void ArchivedHit(Audit audit,in Audit.Step row,string[] p)
        {
            var cb=p[9].Split('|');float ns=F(p[10]);
            Check.That(I(cb[0])+I(cb[1])==1 && I(cb[2])+I(cb[4])+I(cb[5])==0 && I(cb[3])==(ns==0 ? 0 : 1),"matched solve");
            audit.Callback(row.Frame,row.Frame.Floor,false,cb[0]=="1" ? "ENTER" : "STAY",ns);
        }
        private static void WiderHistory()
        {
            var cases=new Dictionary<(string,int),bool> {
                {("193B",5716),true},{("194B",4736),true},{("194B",4800),true},{("195A",2697),false},{("195A",2761),true},
                {("195B",2820),false},{("195B",4805),true},{("195B",5766),true},{("197B",5911),true},{("198A",2745),true},{("198A",5124),true}};
            var links=RowsFrom("RightAdjacentPrecontact193198").ToDictionary(p=>(p[0],I(p[1])));
            int windows=0,loggedPhysical=0,common=0,additional=0,coasted=0,nextRight=0,origin=0,prior=0;
            string run=null;string[] ids=null,native=null; bool logged=false,peer=false;
            Audit a=null,b=null,shadow=null;Shoe pa=null,pb=null;
            int aWrite=0,bWrite=0; Near.Trial? previous=null;LeftReleaseContact.Frame last=default;
            foreach (var p in RowsFrom("RightBeforeFirst193196","RightBeforeFirst197","RightBeforeFirst198"))
            {
                if (p[0]=="W")
                {
                    windows++;run=p[1];origin=I(p[2]);ids=p[3].Split('|');prior=I(p[4]);native=p[5].Split('|');
                    logged=p.Length>6 && p[6]!="NA"; if (logged) {loggedPhysical++;continue;}
                    a=new Audit(beforeFirst:true,earlyPolicy:Policy.Apply050);
                    b=new Audit(beforeFirst:true,earlyPolicy:Policy.Apply090);
                    shadow=new Audit(beforeFirst:true,earlyPolicy:Policy.Apply090);
                    pa=new Shoe();pb=new Shoe();aWrite=bWrite=0;peer=false;previous=null;last=default;continue;
                }
                if (logged) continue; // These three paths are exercised separately with their issued 198 command.
                var r=ArchivedRow(p,ids);var f=r.Frame;int n=f.Local;
                if (p[0]=="X")
                {
                    shadow.Pre(r);if (aWrite==0) a.Pre(r);if (bWrite==0) b.Pre(r);
                    if (aWrite!=0) { common++; Check.That(bWrite==aWrite,"identical baseline choice"); }
                    else if (bWrite!=0)
                    {
                        additional++;Check.That(cases.TryGetValue((run,bWrite),out bool held) && I(native[3])==0,
                            "new decision belongs to original unjoined window "+run+"/"+bWrite);
                        var actual=Event(Report(a),"RIGHT_SHOE_BEFORE_FIRST_V");
                        Has(actual,"/band=Additional/");Has(actual,"/action=WITHHELD_AT_CAP/");Has(actual,"/windowFirstJoined-count-signedNs=0|0|0");
                        var virtualRow=Event(Report(shadow),"RIGHT_BEFORE_FIRST_WINDOW_");
                        Check.That(Get(virtualRow,"geometry")==(held ? "TWO_CONDITIONAL_PRE" : "SECOND_COMMAND_REQUIRED"),"conditional follow on archived trajectory");
                        if (held) coasted++;
                        if (I(links[(run,origin)][8])>0) {Check.That(held,"next-right pair");nextRight++;}
                        // B's archived observations stopped at the first hypothetical force change.
                        Has(Report(b),"/immediate=Unknown/H2JoinedSignedNs=NA");
                    }
                    continue;
                }
                r.LinkedPrecontact=prior;var start=n==origin ? Audit.Start.Ordinary : Audit.Start.None;
                var proof=n==origin ? ArchivedProof(f,prior,links[(run,origin)]) : default;
                shadow.Pre(r,start,proof);if (aWrite==0) a.Pre(r,start,proof);if (bWrite==0) b.Pre(r,start,proof);
                var i=ArchivedInput(r,p,ref peer);var seed=ArchivedTrial(p[16],f.Step.Dt);
                var follow=ArchivedTrial(p[17],f.Step.Dt,previous.GetValueOrDefault().End);
                Rescue.SeedReceipt? atN=seed.HasValue ? new Rescue.SeedReceipt(f,seed.Value) : null;
                RightBeforeFirstAudit.FollowReceipt? atNext=previous.HasValue && follow.HasValue ?
                    new RightBeforeFirstAudit.FollowReceipt(last,f,previous.Value.End,follow.Value) : null;
                shadow.BeforeFirst.Visit(f.Step,n,i,atN,atNext);
                pa.Ready=pb.Ready=r.Ready;
                if (aWrite==0 && a.CompleteShoe(f.Step,n,i,Policy.Apply050,Rescue.Mode.Apply,pa,atN,atNext)==Rescue.Result.Applied) aWrite=n;
                if (bWrite==0 && b.CompleteShoe(f.Step,n,i,Policy.Apply090,Rescue.Mode.Apply,pb,atN,atNext)==Rescue.Result.Applied) bWrite=n;
                if (p[18]=="Applied")
                {
                    shadow.NoteFirstReady(f.Step,n,Rescue.Result.Applied);
                    if (aWrite==0) a.NoteFirstReady(f.Step,n,Rescue.Result.Applied);
                    if (bWrite==0) b.NoteFirstReady(f.Step,n,Rescue.Result.Applied);
                }
                ArchivedHit(shadow,r,p); if (aWrite==0) ArchivedHit(a,r,p); if (bWrite==0) ArchivedHit(b,r,p);
                last=f;previous=seed;
            }
            Check.That(windows==98 && links.Count==windows && loggedPhysical==3 && common==7 && additional==11 && coasted==9 && nextRight==3,
                "all historical eligible additions, positive controls and left handoffs");
        }
        private static void ChangedSolves198()
        {
            var links=RowsFrom("RightAdjacentPrecontact193198").ToDictionary(p=>(p[0],I(p[1])));
            foreach (var arm in new[]{ArmA,ArmB})
            {
                int origin=0,prior=0,command=0,replayed=0;
                string[] ids=null,meta=null,observed=null;
                Audit audit=null;
                Shoe shoe=null;
                foreach (var p in RowsFrom("RightBeforeFirst198"))
                {
                    if (p[0]=="W")
                    {
                        meta=p[6]=="NA" ? null : p[6].Split('|');
                        if (meta==null) continue;
                        origin=I(p[2]); prior=I(p[4]); ids=p[3].Split('|'); observed=p[5].Split('|');
                        command=I(meta[1]); shoe=new Shoe(); audit=Actuator(arm);
                        continue;
                    }
                    if (meta==null) continue;
                    var row=ArchivedRow(p,ids);
                    var frame=row.Frame;
                    int n=frame.Local;
                    bool early=meta[0]=="Early";
                    if (p[0]=="X")
                    {
                        audit.Pre(row);
                        string text=RightNearGroundContracts.Finish(audit);
                        var forecast=Event(text,"RIGHT_SHOE_H2_FORECAST_");
                        Check.That(shoe.Published==1 && shoe.PreWrites==(early ? 1 : 0) && shoe.PostWrites==(early ? 0 : 1),
                            "exact issued command at "+command);
                        Check.Near(shoe.Delta,F(meta[6])-F(meta[4]),1e-6f,"recorded signed command delta");
                        var second=Get(forecast,"H2").Split('|');
                        Check.That(I(second[0])==I(observed[0])+1,"actual immediate successor of first native ready");
                        if (early)
                        {
                            var act=Event(text,"RIGHT_SHOE_BEFORE_FIRST_V");
                            bool loaded=origin==4216;
                            Check.That(Get(act,"immediate")==(loaded ? "FullJoined" : "NoFullAtSecond"),"real early outcome");
                            var whole=Get(act,"windowFirstJoined-count-signedNs").Split('|');
                            Check.That(whole[0]==observed[2] && whole[1]==observed[3],"recorded native joins");
                            Check.Near(F(whole[2]),F(observed[4]),2e-5f,"signed window impulse");
                            Check.That(Get(forecast,"comparison")=="NoForecast" && Get(forecast,"forecastH2-min-projected-gapMm")=="NA",
                                "198 did not save a command forecast on the post-pulse first PRE");
                            if (loaded) Check.Near(F(Get(forecast,"H2JoinedSignedNs")),5.76300764f,1e-6f,"actual 4221 solver impulse");
                            else
                            {
                                Check.That(second[1]=="WAIT_CLEARANCE" && second[2]=="0" && second[3]=="2","4852 lost native admission");
                                Check.Near(F(second[4]),2.40395975f,2e-5f,"4852 actual clearance");
                                Check.Near(F(second[5]),2.85767961f,2e-5f,"4852 gate's projection");
                                Check.Near(F(second[6]),4.5119381f,2e-5f,"4852 real anchor separation");
                                Check.That(Get(forecast,"H2JoinedSignedNs")=="NA","no measured support");
                            }
                        }
                        else
                        {
                            Has(forecast,"|PostFirst/");
                            Check.That(Get(forecast,"comparison")=="Compared","2745 original finalized post-first command");
                            var pred=Get(forecast,"forecastH2-min-projected-gapMm").Split('|');
                            for (int j=0;j<3;j++) Check.Near(F(pred[j]),F(meta[9+j]),2e-5f,"forecast from the issued seed");
                            Check.Near(F(second[4]),1.92201877f,2e-5f,"2746 measured clearance");
                            Check.Near(F(second[5]),1.95002508f,2e-5f,"2746 native projected clearance");
                            Check.Near(F(Get(forecast,"H2JoinedSignedNs")),5.71889257f,1e-6f,"2746 signed impulse");
                        }
                        replayed++;
                        continue;
                    }
                    row.LinkedPrecontact=prior;
                    var proof=n==origin ? ArchivedProof(frame,prior,links[("198B",origin)]) : default;
                    audit.Pre(row,n==origin ? Audit.Start.Ordinary : Audit.Start.None,proof);
                    var input=Input(row);
                    input.State=H.Status.MissingReceipt;
                    Rescue.SeedReceipt? seed=null;
                    // 198 suppressed its virtual PRE trace after a physical command. Replay only
                    // the reported Hold or the actual issued candidate, with real subsequent gates.
                    if (!early && n==command-1)
                    {
                        Check.That(p[16]=="NATIVE_HOLD","real 2744 unrevised command");
                        input.State=H.Status.Captured;
                        seed=new Rescue.SeedReceipt(frame,new Near.Trial { State=Near.Status.Hold });
                    }
                    if (n==command)
                    {
                        input.State=H.Status.Captured;
                        input.Ankle.Raw=input.Ankle.Issued=new Vector3(F(meta[3]),F(meta[4]),F(meta[5]));
                        input.Ankle.Cap=F(meta[7]); input.Ankle.Selected=F(meta[8]);
                        if (!early) { input.FreeSole=F(meta[12])*.001f; input.FreeProjected=F(meta[13])*.001f; }
                        var trial=new Near.Trial { State=Near.Status.Shift,KneeY=input.Knee.Issued.y,FootY=F(meta[6]),
                            Min=F(meta[9])*.001f,Projected=F(meta[10])*.001f,Gap=F(meta[11])*.001f };
                        trial.End.FootY=F(meta[2])*.001f;
                        trial.End.FootV=trial.End.FootY/frame.Step.Dt;
                        trial.End.Altered=true;
                        seed=new Rescue.SeedReceipt(frame,trial);
                    }
                    shoe.Ready=row.Ready;
                    var issue=audit.CompleteShoe(frame.Step,n,input,Policy200(arm),Rescue.ForArm(arm),shoe,seed,null);
                    Check.That((issue==Rescue.Result.Applied)==(n==command),"issued at recorded PRE "+n+" in "+origin);
                    ArchivedHit(audit,row,p);
                }
                Check.That(replayed==3,"two early and one independent post-first physical window per arm");
            }
        }
    }
}
