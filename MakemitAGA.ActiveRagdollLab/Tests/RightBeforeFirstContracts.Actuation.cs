using System;
using MakemitAGA.ActiveRagdollLab.Physics;
using UnityEngine;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;
using H = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffHeight;
using Near = MakemitAGA.ActiveRagdollLab.Physics.RightNearGroundCandidate;
using Pre = MakemitAGA.ActiveRagdollLab.Physics.RightFootPrecontact;
using Rescue = MakemitAGA.ActiveRagdollLab.Physics.RightFirstReadyRescue;
using Row = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit.Step;

namespace ARL.Contracts
{
    internal static partial class RightBeforeFirstContracts
    {
        private sealed class Shoe : Rescue.IFoot
        {
            internal int Ready, Checks, PreWrites, PostWrites, Published;
            internal bool WrongOwner, WriteFault, PublishFault;
            internal Vector3 Original, Net;
            internal float Delta;
            public bool Owns(in Frame f,Vector3 original,int expectedReady)
            {
                Checks++;
                Check.That(expectedReady==Ready,"actual admission stage agrees with request");
                return !WrongOwner && expectedReady==Ready;
            }
            public void AddVertical(float y)
            {
                Delta=y;
                if (Ready==0) PreWrites++; else PostWrites++;
                if (WriteFault) throw new InvalidOperationException();
            }
            public void Publish(int n,Vector3 original,Vector3 net)
            {
                if (PublishFault) throw new InvalidOperationException();
                Published++; Original=original; Net=net;
            }
        }

        private static void PhysicalTests()
        {
            Check.Run("198 live precontact proves the exact ordinary handoff or immediately preceding extension limit", PrecontactEvidence);
            Check.Run("199 both scoped arms issue once on zero ready and joins only two real endpoints and the closed H2 impulse", ScopedReadback);
            Check.Run("198 control and actual signed load outlive both diagnostic detail limits", Capacity198);
            Check.Run("199 live right-shoe arbitration and readback allocate zero managed bytes in both arms", Allocation198);
            Check.Run("199 common post-first policy, window arbitration, new entry and ambiguous command failures", Arbitration);
        }

        private static Pre.Sample Approach(int n,float min)
        {
            var f=RowAt(n).Frame;
            return new Pre.Sample { Step=f.Step, Source=f.Source, Local=n, Support=f.Floor, Root=f.Root, Body=f.Body,
                Continuity=f.Continuity, ExactFloor=true, PhaseKnown=true, FloorHalf=new Vector3(1f,1f,1f),
                Min=min, Predicted=min-.001f, AnkleY=min+.1f, CornerV=-.05f, Gap=.002f, Age=.01f };
        }
        private static void PrecontactEvidence()
        {
            foreach (var variant in new[]{"handoff","limit","twoAway","timeout","wrongFloor","foreignUponEntry",
                "changeBody","changeRoot","changeContinuity","badStamp","unexpectedStampedFloor","noCallback","callbackForeignRoot","callbackForeignFloor","callbackBeforeActivation","callbackClock",
                "callbackUnread","missingUnload","loadViolation","revoked","badOrigin","heldSource","gap","wrongFootAtUse"})
            {
                var w=new Pre(); w.Select(Pre.Mode.PreviousStepExpiryReview);
                var s=Approach(39,.017f); w.Evaluate(s,false,out _);
                s=Approach(40,.014f); w.Evaluate(s,false,out bool open); Check.That(open,"native approach");
                w.Open();w.CountSolve(); var cb=RowAt(40).Frame;
                if (variant=="callbackForeignRoot") cb.Root++;
                if (variant=="callbackForeignFloor") cb.Floor++;
                if (variant=="callbackBeforeActivation") cb.Floor=0;
                if (variant=="callbackClock") cb.Step.Sequence++;
                if (variant!="missingUnload") w.CheckUnloaded(40,variant=="loadViolation");
                if (variant!="noCallback") w.Callback(40,s.Support,variant=="callbackUnread" ? float.NaN : 0f,.04f,cb);
                var close=Approach(41,.013f);
                if (variant=="changeBody") close.Body++;
                if (variant=="changeRoot") close.Root++;
                if (variant=="changeContinuity") close.Continuity++;
                w.Evaluate(close,false,out _);
                bool limit=variant is "limit" or "twoAway" or "wrongFloor" or "gap" or "heldSource";
                w.Close(limit ? Pre.End.ExtensionLimit : variant=="timeout" ? Pre.End.Timeout : Pre.End.Handoff,41);
                int entry=41;
                if (limit)
                {
                    entry=variant=="gap" ? 43 : 42;
                    s=Approach(entry,.012f);
                    if (variant=="wrongFloor") s.Support++;
                    if (variant=="heldSource") { s.Source=close.Source; s.Step.SourceSequence=s.Source.Sequence; }
                    w.Evaluate(s,false,out _);
                    if (variant=="twoAway") { entry=43; s=Approach(entry,.011f); w.Evaluate(s,false,out _); }
                }
                var f=RowAt(entry).Frame;
                if (variant=="heldSource") { f.Source=s.Source; f.Step.SourceSequence=s.Source.Sequence; }
                if (variant=="unexpectedStampedFloor") f.Floor++;
                if (variant=="badStamp") f.Step.Sequence++;
                if (variant=="foreignUponEntry") f.Root++;
                if (variant=="revoked") w.BreakContinuity();
                var proof=w.ProofAtEntry(f);
                w.AfterFormalEvent();
                if (variant=="wrongFootAtUse") f.Body++;
                bool good=variant is "handoff" or "limit" or "heldSource" or "callbackBeforeActivation";
                Check.That(proof.Matches(f,variant=="badOrigin" ? 5 : 40)==good,variant);
                Check.That(!w.ProofAtEntry(f).Matches(f,40),"lifecycle consumed original link");
                if (good) Check.That(proof.Verified==1 && proof.Callbacks==1 && proof.CloseLocal==41,"verified emitter receipts");
            }
        }

        // Preserve the v200 control arm for its original chronological replays.
        private static RightBeforeFirstAudit.Policy Policy200(string arm) => arm==ArmA ? RightBeforeFirstAudit.Policy.ObserveNext090 :
            arm==ArmB ? RightBeforeFirstAudit.Policy.ApplyNext090 : RightBeforeFirstAudit.Policy.Off;
        private static Audit Actuator(string arm) => new Audit(withNearGround:true,withHighClearance:true,
            firstReady:Rescue.ForArm(arm),beforeFirst:true,earlyPolicy:Policy200(arm));
        private static Pre.EntryProof Proof(in Frame entry,int origin) =>
            new Pre.EntryProof(entry,origin,Pre.End.Handoff,entry.Local,3,3,3);
        private static Rescue.Result Drive(Audit a,Shoe foot,in Row r,in H.Input i,string arm)
        {
            foot.Ready=r.Ready;
            var seed=a.AttachNearGround(r.Frame.Step,r.Frame.Local,i,default,out var follow);
            return a.CompleteShoe(r.Frame.Step,r.Frame.Local,i,Policy200(arm),Rescue.ForArm(arm),foot,seed,follow);
        }
        private static Rescue.Result BeginSelection(Audit a,Shoe foot,string arm,int start=40,bool scoped=true,float freeAtChoice=.00225f)
        {
            for (int j=0;j<3;j++)
            {
                var r=RowAt(start+j);r.LinkedPrecontact=start-5;
                a.Pre(r,j==0 ? Audit.Start.Ordinary : Audit.Start.None,j==0 && scoped ? Proof(r.Frame,start-5) : default);
                var i=Input(r,j==2 ? freeAtChoice : .001f,j==2 ? .0021f : .001f);
                i.Ankle.Issued=i.Ankle.Raw=new Vector3(3f,2f,-4f);
                var issue=Drive(a,foot,r,i,arm);
                if (j==2) return issue;
                Hit(a,r);
            }
            throw new InvalidOperationException();
        }

        private static void ScopedReadback()
        {
            foreach (string arm in new[]{PelvisDynamicReceiverIsolation.DynamicHipArmA,PelvisDynamicReceiverIsolation.DynamicHipArmB})
            foreach (string variant in new[]{"join","zero","cancel","noFirst","noFull","partialMask","owner","foreign","clock","restart","exit",
                "unread","atStop","release1","release2","outside","nonzeroN","badFirst","badFull"})
            {
                var a=Actuator(arm);var foot=new Shoe { WrongOwner=variant=="owner" };
                var issue=BeginSelection(a,foot,arm,scoped:variant!="outside");
                bool enabled=variant!="outside" && variant!="owner";
                Check.That(foot.PreWrites==(enabled ? 1 : 0),"one bounded zero-ready write");
                if (enabled)
                {
                    Check.That(foot.Delta<0 && foot.Net.x==foot.Original.x && foot.Net.z==foot.Original.z &&
                        foot.Net.y==foot.Original.y+foot.Delta,"unmodified X/Z, published net Y");
                    Check.That(issue==Rescue.Result.Applied,"physical actuator receipt");
                }
                var n=RowAt(42); Hit(a,n,variant=="nonzeroN" ? 3f : 0f);
                Drive(a,foot,n,Input(n),arm); Check.That(foot.PreWrites==(enabled ? 1 : 0),"duplicate PRE never reissues");
                if (variant=="release1") Release(a,43);
                else
                {
                    var h1=variant=="noFirst" ? RowAt(43) : RightNearGroundContracts.Ready(RowAt(43));
                    if (variant=="badFirst") h1.Geometry="OBSERVER";
                    a.Pre(h1);Drive(a,foot,h1,Input(h1),arm);Hit(a,h1);
                    if (variant=="release2") Release(a,44);
                    else
                    {
                        var h2=variant=="noFull" ? RowAt(44) : RightNearGroundContracts.Full(RowAt(44));
                        if (variant=="foreign") h2.Frame.Body--;
                        if (variant=="partialMask") h2.Loads=LeftHandoffAudit.Load.Collider|LeftHandoffAudit.Load.Foot;
                        if (variant=="badFull") h2.GeometryReadFault=true;
                        a.Pre(h2);Drive(a,foot,h2,Input(h2),arm);
                        if (variant=="exit") a.Callback(h2.Frame,h2.Authorized,false,"EXIT",float.NaN);
                        else if (variant=="unread") Hit(a,h2,float.NaN);
                        else if (variant=="cancel") { Hit(a,h2,3); Hit(a,h2,-3); }
                        else Hit(a,h2,variant=="zero" ? 0 : -3.25f);
                        if (variant=="restart") a.Pre(RowAt(45),Audit.Start.Recovery);
                        else if (variant=="clock") a.Pre(RowAt(46));
                        else if (variant!="atStop") Release(a,45);
                    }
                }
                string text=RightNearGroundContracts.Finish(a);
                Has(text,"/scope="+(variant=="outside" ? "OUTSIDE" : "ADJACENT_VERIFIED"));
                string outcome=variant switch {
                    "outside"=>"None","owner"=>"OwnerUnavailable","zero" or "cancel"=>"FullNetZero","noFirst"=>"NoFirst",
                    "noFull"=>"NoFullAtSecond","foreign" or "clock" or "restart" or "exit" or "unread" or "atStop" or "badFirst" or "badFull" or "partialMask"=>"Unknown",
                    "release1"=>"ReleaseBeforeFirst","release2"=>"ReleaseBeforeSecond",_=>"FullJoined" };
                Has(text,"/immediate="+outcome+"/H2JoinedSignedNs="+(outcome=="FullJoined" ? "-3.25" : "NA"));
                if (enabled)
                {
                    Has(text,"/actualOutcome=PHYSICAL_198"); Has(text,"rightBeforeFirstPhysicalAttempt=True");
                    Has(text,"excludedPhysicalWindows=1"); Has(text,"/geometry=PHYSICAL_198");
                }
            }
        }
        private static void Capacity198()
        {
            const string arm=PelvisDynamicReceiverIsolation.DynamicHipArmB;
            var a=Actuator(arm); var foot=new Shoe();
            for (int w=0;w<65;w++)
            {
                int origin=100+w*41, choice=origin+35;
                for (int n=origin;n<=choice+2;n++)
                {
                    var r=RowAt(n); r.LinkedPrecontact=origin-3;
                    if (n==choice+1) r=RightNearGroundContracts.Ready(r);
                    if (n==choice+2) r=RightNearGroundContracts.Full(r);
                    a.Pre(r,n==origin ? Audit.Start.Ordinary : Audit.Start.None,n==origin ? Proof(r.Frame,origin-3) : default);
                    if (n==choice+1) Check.That(a.BeforeFirst.WantsForecast(r.Frame.Step,n),"first-ready capture survives both report limits");
                    Drive(a,foot,r,Input(r,n==choice ? .00225f : .001f),arm);
                    Hit(a,r,n==choice+2 ? -2f : 0f);
                }
                Release(a,choice+3);
            }
            var text=Report(a);
            Has(text,"/immediateH2Joined-signedNs=65|-130");
            Has(text,"/forecastAndActualFit-inIn-inOut-outIn-outOut=65|0|0|0");
            Has(text,"/witnesses-omitted=64|1");
            Check.That(foot.PreWrites==65 && foot.PostWrites==0 && foot.Published==65,"one physical write per ordinary entry");
        }
        private static void Allocation198()
        {
            static void RunWindow(Audit audit,Shoe port,string arm,int w)
            {
                int origin=20+w*6;
                float freeAtChoice=(w&1)==0 ? .00225f : .00268f;
                BeginSelection(audit,port,arm,origin,freeAtChoice:freeAtChoice);
                Hit(audit,RowAt(origin+2));
                var h1=RightNearGroundContracts.Ready(RowAt(origin+3)); audit.Pre(h1); Drive(audit,port,h1,Input(h1),arm); Hit(audit,h1);
                var h2=RightNearGroundContracts.Full(RowAt(origin+4)); audit.Pre(h2); Drive(audit,port,h2,Input(h2),arm); Hit(audit,h2,2f);
                Release(audit,origin+5);
            }
            var arms=new[]{ArmA,ArmB};
            // Exercise both bands and both sides of the 64-window retention limit before
            // measuring. The measured audit is fresh, so its own capacity transition is included.
            foreach (var arm in arms)
            {
                var warm=Actuator(arm); var port=new Shoe();
                for (int w=0;w<96;w++) RunWindow(warm,port,arm,w);
            }
            var audits=Array.ConvertAll(arms,Actuator);
            var shoes=new[]{new Shoe(),new Shoe()};
            var bytes=new long[arms.Length];
            for (int j=0;j<arms.Length;j++)
            {
                int armIndex=j;
                bytes[j]=Check.HotPathBytes(() =>
                {
                    for (int w=0;w<80;w++) RunWindow(audits[armIndex],shoes[armIndex],arms[armIndex],w);
                });
            }
            for (int j=0;j<arms.Length;j++)
            {
                var shoe=shoes[j];
                Check.That(bytes[j]==0,"right-shoe hot path allocated "+bytes[j]+" bytes on "+arms[j]);
                Check.That(shoe.Checks==80 && shoe.PreWrites==80 &&
                    shoe.PostWrites==0 && shoe.Published==shoe.PreWrites,"both cap policies across capacity");
                Has(Report(audits[j]),"/forecastAndActualFit-inIn-inOut-outIn-outOut=80|0|0|0");
            }
        }
        private static void Arbitration()
        {
            foreach (string arm in new[]{PelvisDynamicReceiverIsolation.DynamicHipArmA,PelvisDynamicReceiverIsolation.DynamicHipArmB})
            foreach (string variant in new[]{"normal","unscoped","writeFault","publishFault","wrongArm"})
            {
                bool bArm=arm==PelvisDynamicReceiverIsolation.DynamicHipArmB;
                var a=Actuator(arm); var foot=new Shoe { WriteFault=variant=="writeFault",PublishFault=variant=="publishFault" };
                string live=variant=="wrongArm" ? (bArm ? PelvisDynamicReceiverIsolation.DynamicHipArmA : PelvisDynamicReceiverIsolation.DynamicHipArmB) : arm;
                var result=BeginSelection(a,foot,live,scoped:variant!="unscoped");
                var last=RowAt(42); Hit(a,last);
                if (foot.WriteFault || foot.PublishFault)
                {
                    Check.That(!Rescue.Safe(result) && foot.PreWrites==1 && foot.Published==0,"ambiguous call stops");
                    a.Pre(RowAt(43));
                    Check.That(Drive(a,foot,RowAt(43),Input(RowAt(43)),arm)==result && foot.PreWrites==1,"sticky failure");
                    Has(Report(a),"immediate=CommandFault"); continue;
                }
                for (int n=43;n<=50;n++)
                {
                    var r=n==44 || n==48 ? RightNearGroundContracts.Ready(RowAt(n)) : RowAt(n);
                    a.Pre(r);Drive(a,foot,r,Input(r,r.Ready==1 ? .00228f : .001f),live);Hit(a,r);
                }
                bool early=variant!="wrongArm" && variant!="unscoped";
                Check.That(foot.PreWrites==(early ? 1 : 0) && foot.PostWrites==(early || variant=="wrongArm" ? 0 : 1),
                    "one physical amendment per window for "+arm+"/"+variant);
                Release(a,51);
                for (int n=52;n<=55;n++)
                {
                    var r=n==55 ? RightNearGroundContracts.Ready(RowAt(n)) : RowAt(n);
                    a.Pre(r,n==52 ? Audit.Start.Ordinary : Audit.Start.None);
                    Drive(a,foot,r,Input(r,n==55 ? .00225f : .001f),arm);Hit(a,r);
                }
                Check.That(foot.PostWrites==(early || variant=="wrongArm" ? 1 : 2),"new ordinary window may use shared post-first policy");
                a.Seal();
            }
        }
    }
}
