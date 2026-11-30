using System;
using System.Globalization;
using System.Text;
using MakemitAGA.ActiveRagdollLab.Physics;
using UnityEngine;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit;
using Row = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit.Step;
using H = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffHeight;
using Near = MakemitAGA.ActiveRagdollLab.Physics.RightNearGroundCandidate;
using Rescue = MakemitAGA.ActiveRagdollLab.Physics.RightFirstReadyRescue;

namespace ARL.Contracts
{
    internal static partial class RightBeforeFirstContracts
    {
        internal static void Run()
        {
            Check.Run("216 chronological post-first A/B across 196 archived windows",PostBandHistory);
            Check.Run("216 post-first scope, bounds, command ownership and fail-closed writes",PostBandGuards);
            Check.Run("216 matched control, actual second-step load and later common writes",PostBandOutcomes);
            Check.Run("216 post-first decisions and whole-window totals beyond detail capacity without hot allocations",PostBandCapacity);
            ContinuationTests();
            Check.Run("232 paired first-sample shoe inputs from 231 B and protected native outcomes",Pulse231Replays);
            Check.Run("232 single-write arbitration, observed endpoints and signed load provenance",Pulse232Guards);
            Check.Run("232 current arms retain the three native loaded controls and the full signed H2 receipts",Pulse232Controls);
            Check.Run("232 physical continuation retains all decisions after the detail cap without per-solve allocations",Pulse232Capacity);
            ShallowTests();
            PhysicalTests();
            LimitTests();
            Check.Run("201 both live arm selectors reproduce the 200 B right-shoe recheck and recorded native load", Shared200B);
            RecheckTests();
            Check.Run("197 one decision before any native first, frozen search on incomplete prior evidence", Chronology);
            Check.Run("197 one shoe pulse followed only by native commands, varying dt and drag", Readbacks);
            Check.Run("197 native signed load, callback gaps, interventions and restart boundaries", Provenance);
            Check.Run("197 continues beyond 32 PREs and 64 windows, zero managed bytes in live path", Capacity);
            Check.Run("197 both live arms preserve the 196B post-first native actuator on its own evidence", AfterFirst);
            Check.Run("198 chronological replay of nine game traces, scoped A/B calls and protected native load", History);
        }

        private static Row RowAt(int n) => RightNearGroundContracts.Row(LeftReleaseContactContracts.Sample(n,100+n,20+n));
        private static H.Input Input(in Row r,float min=.001f,float pred=.001f) => RightNearGroundContracts.Input(r,min,pred);
        private static void Hit(Audit audit,in Row row,float ns=0f) => audit.Callback(row.Frame,row.Authorized,false,"STAY",ns);
        private static void Visit(Audit audit,in Row row,in H.Input input,bool share=false)
        {
            var step=row.Frame.Step; int local=row.Frame.Local;
            Rescue.SeedReceipt? seed=null; RightBeforeFirstAudit.FollowReceipt? follow=null;
            if (share) seed=audit.AttachNearGround(step,local,input,default,out follow);
            audit.BeforeFirst.Visit(step,local,input,seed,follow);
        }
        private static void Release(Audit a,int n)
        { var r=RowAt(n); r.Formal=false; r.Authorized=0; r.Life="RELEASE"; a.Pre(r); }
        private static string Report(Audit a)
        { a.Seal(); var b=new StringBuilder(); a.BeforeFirst.Append(b); return b.ToString(); }
        private static void Has(string s,string part) => Check.That(s.Contains(part),part+" in "+s);
        private static float F(string s) => s=="NA" ? float.NaN : float.Parse(s,CultureInfo.InvariantCulture);
        private static int I(string s) => int.Parse(s,CultureInfo.InvariantCulture);
        private static void Chronology()
        {
            foreach (string k in new[]{"ok","turnEntry","laterTurn","recovery","carry","earlyFirst","unknownReady","wrongPrevious",
                "partialMask","foreign","oneHold","tooLarge","shin","nonzeroYOnly","staleSeed","missingHook","staleAge"})
            {
                var a=new Audit(beforeFirst:true);
                for (int n=10;n<16;n++)
                {
                    var r=RowAt(n); var start=n==10 ? Audit.Start.Ordinary : Audit.Start.None;
                    if (k=="turnEntry" && n==10 || k=="laterTurn" && n==11) r.Motion="TURN";
                    if (k=="recovery" && n==10) start=Audit.Start.Recovery;
                    if (k=="carry") start=Audit.Start.None;
                    if (k=="earlyFirst" && n==11) r=RightNearGroundContracts.Ready(r);
                    if (k=="unknownReady" && n==11) r.Gate=null;
                    if (k=="foreign" && n==11) r.Authorized++;
                    if (k=="partialMask" && n==11) r.Loads|=LeftHandoffAudit.Load.Foot;
                    if (k=="wrongPrevious" && n==11) r.Geometry="OBSERVER";
                    if (k=="staleAge" && n==11) r.Frame.Age=.101f;
                    a.Pre(r,start);
                    var input=Input(r,n==12 || n==13 ? .00225f : .001f);
                    if (k=="tooLarge" && n==12) input.FreeSole=.0028f;
                    if (k=="shin" && n==12) input.FreeDelta=new Vector3(.003f,-.0045f,0f);
                    if (k=="oneHold" && n==12) input.FreeSole=.001f;
                    if (k=="nonzeroYOnly" && n==12) input.Ankle.Raw=input.Ankle.Issued=new Vector3(36f,0f,48f);
                    Rescue.SeedReceipt? cached=null;
                    if (k=="staleSeed" && n==12)
                        cached=new Rescue.SeedReceipt(RowAt(n-1).Frame,new Near.Trial { State=Near.Status.Hold });
                    if (!(k=="missingHook" && n==12))
                    {
                        a.BeforeFirst.Visit(r.Frame.Step,n,input,cached);
                        a.BeforeFirst.Visit(r.Frame.Step,n,Input(r,.010f),null);
                    }
                    Hit(a,r);
                }
                Release(a,16);var text=Report(a);
                if (k is "turnEntry" or "carry" or "recovery") Has(text,"steady-selected-twoPRE=0|0|0");
                else if (k is "ok" or "staleSeed") Has(text,"origin-pick-high=10|12|3");
                else if (k is "oneHold" or "nonzeroYOnly") Has(text,"origin-pick-high=10|13|4");
                else Has(text,"steady-selected-twoPRE=1|0|0");
                if (k=="tooLarge") Has(text,"choice=OUTSIDE_0_50_MM");
                if (k=="shin") Has(text,"choice=REQUIRES_SHIN");
                if (k=="missingHook") Has(text,"incompleteChoiceCoverage-physicalWindows-faults=0|1|0|0");
            }
        }
        private static void Seed(Audit a,int start=20,bool shared=false)
        {
            for (int n=start;n<start+3;n++)
            {
                var r=RowAt(n); a.Pre(r,n==start ? Audit.Start.Ordinary : Audit.Start.None);
                Visit(a,r,Input(r,n==start+2 ? .00228f : .001f),shared);
                if (n<start+2) Hit(a,r);
            }
        }
        private static void Readbacks()
        {
            foreach (string k in new[]{"pass","noCache","drag","secondShift","missingEndpoint","release","noHit",
                "wrongFloor","foreignPeer","badCache","netZero","fullAtFirst","lostNative","noRead","nativeLoaded","oldWrite","newWrite"})
            {
                bool share=k!="noCache";
                var a=new Audit(withNearGround:share,beforeFirst:true); Seed(a,20,share);
                var n=RowAt(22);
                if (k=="netZero") { Hit(a,n,1); Hit(a,n,-1); }
                else if (k=="wrongFloor") a.Callback(n.Frame,n.Authorized+1,false,"STAY",0);
                else if (k!="noHit") Hit(a,n);
                if (k=="oldWrite") a.NoteFirstReady(n.Frame.Step,22,Rescue.Result.Applied);
                var h1=RowAt(23); h1.Min=.00225f; h1.Pred=.0021f;
                if (k=="release") h1.Formal=false;
                if (k=="fullAtFirst") h1=RightNearGroundContracts.Full(h1);
                if (k=="lostNative") { h1=RightNearGroundContracts.Ready(h1); h1.Min=-.0029f; }
                a.Pre(h1); var i=Input(h1,k=="secondShift" ? .0033f : .0018f,.0018f);
                if (k=="drag") i.Ankle.Drag=4f;
                if (k=="foreignPeer") i.Right.Foot.Root++;
                if (k=="badCache")
                {
                    var alt=new RightBeforeFirstAudit.FollowReceipt(n.Frame,h1.Frame,default,new Near.Trial { State=Near.Status.Shift });
                    a.BeforeFirst.Visit(h1.Frame.Step,23,i,null,alt);
                }
                else if (k!="noRead") Visit(a,h1,i,share);
                if (k=="newWrite") a.NoteFirstReady(h1.Frame.Step,23,Rescue.Result.PublishFault);
                Hit(a,h1);
                var h2=RowAt(24); h2.Min=h2.Pred=.0018f;
                if (k=="drag") h2.Frame.Step.Dt=.029f;
                if (k=="nativeLoaded") h2=RightNearGroundContracts.Full(h2);
                a.Pre(h2); var ep=Input(h2);
                if (k=="missingEndpoint") ep.State=H.Status.CaptureFault;
                Visit(a,h2,ep,share); Hit(a,h2,k=="nativeLoaded" ? -3.5f : 0f);
                Release(a,25); var text=Report(a);
                if (k is "pass" or "noCache" or "drag" or "badCache" or "nativeLoaded")
                {
                    Has(text,"geometry=TWO_CONDITIONAL_PRE"); Has(text,"/follow=Hold|");
                    if (k=="drag")
                    {
                        var line=text.Split('\n')[1];
                        var e=Get(line,"H2-local-state-nativeMinPredGap-virtualMinPredGap-ready-mask").Split('|');
                        Check.Near(F(e[6]),.72618f,.00003f,"H2 projection uses its own dt and the H1 drag");
                    }
                    if (k=="nativeLoaded") { Has(text,"actualOutcome=JOINED"); Has(text,"|24|1|-3.5"); }
                }
                else if (k=="secondShift") Has(text,"geometry=SECOND_COMMAND_REQUIRED");
                else if (k=="release") Has(text,"geometry=RELEASE");
                else if (k=="noRead") Has(text,"geometry=COMMAND_NOT_VISITED");
                else if (k=="fullAtFirst") Has(text,"geometry=FIRST_ENDPOINT_ALREADY_LOADED");
                else if (k is "noHit" or "netZero" or "wrongFloor") Has(text,"23|ContactUnknown");
                else if (k=="foreignPeer") Has(text,"23|Peer");
                else if (k=="missingEndpoint") Has(text,"24|MissingReceipt");
                else if (k=="lostNative") Has(text,"nativeReadyLosses=1");
                else Has(text,"geometry=PHYSICAL_195");
            }
        }

        private static void Provenance()
        {
            foreach (string k in new[]{"positive","cancel","unread","unmatched","exit","stop","restart","clock","endWrite","fault","missingChoice"})
            {
                var a=new Audit(beforeFirst:true); Seed(a);var n=RowAt(22); Hit(a,n);
                var r=RightNearGroundContracts.Full(RowAt(23)); a.Pre(r);Visit(a,r,Input(r));
                if (k=="cancel") { Hit(a,r,3f); Hit(a,r,-3f); }
                else if (k=="unread") Hit(a,r,float.NaN);
                else if (k=="exit") a.Callback(r.Frame,r.Authorized,false,"EXIT",float.NaN);
                else Hit(a,r,-2.3f);
                if (k=="unmatched") a.UnmatchedCallback();
                if (k=="endWrite") a.NoteFirstReady(r.Frame.Step,23,Rescue.Result.WriteFault);
                if (k=="restart") a.Pre(RowAt(24),Audit.Start.Recovery);
                else if (k=="clock") a.Pre(RowAt(25));
                else if (k=="fault") a.Fault();
                else if (k!="stop") Release(a,24);
                if (k=="missingChoice")
                {
                    for (int x=40;x<44;x++)
                    {
                        var p=x==43 ? RightNearGroundContracts.Full(RowAt(x)) : RowAt(x);
                        a.Pre(p,x==40 ? Audit.Start.Ordinary : Audit.Start.None);
                        Hit(a,p,x==43 ? 4 : 0);
                    }
                    Release(a,44);
                }
                string text=Report(a);
                if (k=="endWrite") Has(text,"actualOutcome=PHYSICAL_195");
                else if (k=="positive" || k=="missingChoice") Has(text,"actualOutcome=JOINED");
                else if (k=="cancel") Has(text,"actualOutcome=CLOSED_NO_JOIN");
                else Has(text,"actualOutcome=UNKNOWN");
                if (k=="missingChoice") Has(text,"untouchedPositive-reviewed-incomplete=0|1");
            }
        }

        private static void Many(Audit a,int count)
        {
            for (int z=0;z<count;z++)
            {
                int start=100*z+10;
                for (int m=0;m<39;m++)
                {
                    var r=RowAt(start+m); a.Pre(r,m==0 ? Audit.Start.Ordinary : Audit.Start.None);
                    var i=Input(r,m==36 ? .0022f : .001f);
                    Visit(a,r,i); Hit(a,r);
                }
                Release(a,start+39);
            }
        }
        private static void Capacity()
        {
            Check.That(Check.HotPathBytes(()=>GC.KeepAlive(new byte[1024]))>=1024,"allocation probe charges a known buffer");
            Many(new Audit(beforeFirst:true),68);var a=new Audit(beforeFirst:true);
            long bytes=Check.HotPathBytes(()=>Many(a,68));
            Check.That(bytes==0,"live observer bytes="+bytes);
            var text=Report(a);Has(text,"steady-selected-twoPRE=68|68|0");Has(text,"witnesses-omitted=64|4");
            Has(text,"origin-pick-high=10|46|37"); Has(text,"selected-joined-noJoin-unknown-physical=0|68|0|0");
        }
        private sealed class Foot : Rescue.IFoot
        {
            internal int Writes; internal Vector3 Base,Net;
            public bool Owns(in LeftReleaseContact.Frame f,Vector3 v,int expectedReady) => true;
            public void AddVertical(float dy) { Writes++; }
            public void Publish(int local,Vector3 from,Vector3 to) { Base=from; Net=to; }
        }
        private static void AfterFirst()
        {
            foreach (var arm in new[]{Rescue.Mode.Observe,Rescue.Mode.Apply})
            {
                var a=new Audit(true,true,arm,true); var port=new Foot();
                for (int n=4364;n<=4369;n++)
                {
                    var r=RowAt(n);
                    if (n==4364) { r.Base="AWAIT_FRESH_FORMAL_CALLBACK"; r.Gate="NO_AUTHORIZED_CONTACT"; }
                    if (n==4368) r=RightNearGroundContracts.Ready(r);
                    if (n==4369) r=RightNearGroundContracts.Full(r);
                    r.Frame.Step.Dt=1f/60f;
                    a.Pre(r,n==4364 ? Audit.Start.Ordinary : Audit.Start.None);
                    var i=Input(r,n==4368 ? .00204472589f : .001f,n==4368 ? .00257335472f : .001f);
                    i.Ankle.Drag=.25f;
                    i.Ankle.Raw=i.Ankle.Issued=new Vector3(3.60304022f,4.30950594f,-.278239191f);
                    var seed=a.AttachNearGround(r.Frame.Step,n,i,default,out var follow);
                    var issue=a.FirstReady.Visit(r.Frame.Step,n,i,arm,port,seed);
                    a.BeforeFirst.Visit(r.Frame.Step,n,i,seed,follow); a.NoteFirstReady(r.Frame.Step,n,issue);
                    Hit(a,r,n==4369 ? 5.74412441f : 0f);
                }
                Release(a,4370); var text=Report(a);
                Check.That(port.Writes==(arm==Rescue.Mode.Observe ? 0 : 1),"physical arm writes once after native first only");
                if (arm==Rescue.Mode.Apply)
                {
                    Check.Near(port.Net.y,3.18277311f,.00002f,"196B net foot Y from original free prediction");
                    Check.That(port.Net.x==port.Base.x && port.Net.z==port.Base.z,"same X/Z");
                    Has(text,"physicalAt=4368");Has(text,"untouched-joined-noJoin-unknown-physical=0|0|0|1");
                }
                else Has(text,"untouched-joined-noJoin-unknown-physical=1|0|0|0");
                Has(text,"steady-selected-twoPRE=1|0|0");
            }
        }
    }
}
