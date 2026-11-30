using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using MakemitAGA.ActiveRagdollLab.Physics;
using UnityEngine;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit;
using Rescue = MakemitAGA.ActiveRagdollLab.Physics.RightFirstReadyRescue;
using Near = MakemitAGA.ActiveRagdollLab.Physics.RightNearGroundCandidate;
using H = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffHeight;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;
using Row = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit.Step;
using Load = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffAudit.Load;

namespace ARL.Contracts
{
    internal static class RightFirstReadyContracts
    {
        internal static void Run()
        {
            Check.Run("195 replays 25 real moving windows, all 12 carrying controls and the four shoe-only candidates",Replay);
            Check.Run("195 freezes ordinary STEADY at entry and requires three adjacent high waits then a verified native first sample",Chronology);
            Check.Run("195 bounds total three-axis foot command and rejects a coupled shin, stale owner and unsafe forecast",Budgets);
            Check.Run("195 A and B see identical commands; only B writes once, and only the following complete solve earns load",Branches);
            Check.Run("195 distinguishes admission, partial loading, signed cancellation, unread contact and censored endpoints",Outcomes);
            Check.Run("195 rejects duplicate writes and fail-closes ambiguous native writes or failed command publication",Faults);
            Check.Run("195 physical decisions survive audit limits, run quiescence and zero-allocation fixed steps",Capacity);
        }
        private sealed class Foot : Rescue.IFoot
        {
            internal int Checks, Writes, Published;
            internal bool Foreign, ThrowOnWrite, ThrowOnPublish;
            internal float Delta;
            internal Vector3 Base, Net;
            public bool Owns(in Frame frame,Vector3 issued,int expectedReady) { Checks++; return !Foreign; }
            public void AddVertical(float delta)
            {
                Writes++; Delta=delta;
                if (ThrowOnWrite) throw new InvalidOperationException();
            }
            public void Publish(int local,Vector3 original,Vector3 net)
            {
                Published++; Base=original; Net=net;
                if (ThrowOnPublish) throw new InvalidOperationException();
            }
        }
        private static Row RowAt(int n) => RightNearGroundContracts.Row(LeftReleaseContactContracts.Sample(n,100+n,20+n));
        private static Row First(int n) => RightNearGroundContracts.Ready(RowAt(n));
        private static Row Full(int n) => RightNearGroundContracts.Full(RowAt(n));
        private static H.Input Input(in Row r,float sole=.001f,float projected=.001f)
        {
            var i=RightNearGroundContracts.Input(r,sole,projected);
            i.Ankle.Issued=i.Ankle.Raw=new Vector3(3f,2f,-4f); return i;
        }
        private static Rescue.Result Commit(Audit a,in Row row,in H.Input input,Foot foot,bool cache=false)
        {
            Rescue.SeedReceipt? trial=cache ? a.AttachNearGround(row.Frame.Step,row.Frame.Local,input,default) : null;
            var result=a.FirstReady.Visit(row.Frame.Step,row.Frame.Local,input,a.FirstReady.Arm,foot,trial);
            a.NoteFirstReady(row.Frame.Step,row.Frame.Local,result);
            return result;
        }
        private static void Hit(Audit a,in Row row,float j=0f) => a.Callback(row.Frame,row.Authorized,false,"STAY",j);
        private static string Snapshot(Rescue r) { var b=new StringBuilder(); r.Append(b); return b.ToString(); }
        private static Audit Begin(Rescue.Mode arm=Rescue.Mode.Apply) => new Audit(true,true,arm);
        private static void Highs(Audit a,Foot foot,int start=40,bool cache=false)
        {
            for (int n=start;n<start+3;n++)
            {
                var r=RowAt(n); a.Pre(r,n==start ? Audit.Start.Ordinary : Audit.Start.None);
                Commit(a,r,Input(r),foot,cache); Hit(a,r);
            }
        }
        private static Rescue.Result Select(Audit a,Foot foot,int n=43,bool cache=false)
        {
            var r=First(n); a.Pre(r);
            return Commit(a,r,Input(r,.0015f,.00235f),foot,cache);
        }
        private static void Chronology()
        {
            foreach (string change in new[] {"ok","TURN","STOP","recovery","carry","onlyTwo","reset","noHold","foreignReceipt","noHit",
                "unread","unresolvedClock","exit","noFirst","notInside","missingSource","sameShared","skipped","hip","peer","pulse","firstFull","laterTurn","restart","wrongLiveArm","gap"})
            {
                var a=Begin(); var foot=new Foot();
                for (int n=40;n<=42;n++)
                {
                    var r=RowAt(n);
                    if (n==40 && (change=="TURN" || change=="STOP")) r.Motion=change;
                    if (n==40 && change=="onlyTwo" || n==41 && change=="reset") r.Gate="WAIT_ANCHOR";
                    if (n==40 && change=="firstFull") r=Full(n);
                    var start=change=="recovery" ? Audit.Start.Recovery : change=="carry" ? Audit.Start.None : Audit.Start.Ordinary;
                    a.Pre(r,n==40 ? start : Audit.Start.None);
                    var i=Input(r,.001f,n==42 && change=="noHold" ? .00235f : .001f);
                    Commit(a,r,i,foot);
                    if (n==42 && change=="unresolvedClock") a.FirstReady.UnmatchedCallback();
                    if (n==42 && change=="foreignReceipt") a.Callback(r.Frame,r.Authorized+1,false,"STAY",1f);
                    else if (n==42 && change=="exit") a.Callback(r.Frame,r.Authorized,false,"EXIT",0f);
                    else if (n==42 && change=="unread") Hit(a,r,float.NaN);
                    else if (n!=42 || change!="noHit") Hit(a,r);
                }
                var s=First(change=="skipped" ? 44 : 43);
                if (change=="laterTurn") s.Motion="TURN";
                if (change=="noFirst") s.Ready=0;
                if (change=="gap") s.Frame.Gap=.0051f;
                if (change=="notInside") s.Inside=false;
                if (change=="sameShared") s.Frame.Step.Sequence--;
                if (change=="missingSource") s.Frame.FreshSequence=false;
                var h=Input(s,.0015f,.00235f);
                if (change=="hip") h.Hips.RightRatio=1.3f;
                if (change=="peer") h.Right.Foot.Root--;
                if (change=="pulse") h.State=H.Status.Pulse;
                a.Pre(s,change=="restart" ? Audit.Start.Ordinary : Audit.Start.None);
                var result=a.FirstReady.Visit(s.Frame.Step,s.Frame.Local,h,change=="wrongLiveArm" ? Rescue.Mode.Observe : Rescue.Mode.Apply,foot);
                bool yes=change=="ok" || change=="laterTurn";
                Check.That(yes==(result==Rescue.Result.Applied) && foot.Writes==(yes ? 1 : 0),"entry/clock/receipt "+change);
            }
            var other=Begin(); var port=new Foot();
            Highs(other,port); // A broad Shift after the first three high PREs cannot reserve the physical slot.
            var high=RowAt(43); other.Pre(high); Commit(other,high,Input(high,.0015f,.00235f),port); Hit(other,high);
            high=RowAt(44); other.Pre(high); Commit(other,high,Input(high),port); Hit(other,high);
            Check.That(Select(other,port,45)==Rescue.Result.Applied && port.Writes==1,"rescued after intervening feasible broad shift");
            var stale=Begin(); var body=new Foot(); Highs(stale,body);
            var original=First(43); var originalInput=Input(original,.0015f,.00235f);
            var held=Near.Plan(original,originalInput,default,false);
            var foreign=original.Frame; foreign.Body--;
            stale.Pre(original);
            // A valid-looking cached command from another body cannot override this shoe's natural Hold.
            var rejected=stale.FirstReady.Visit(original.Frame.Step,43,Input(original),Rescue.Mode.Apply,body,
                new Rescue.SeedReceipt(foreign,held));
            Check.That(rejected==Rescue.Result.None && body.Writes==0,"foreign law receipt recomputed from the actual current input");
        }
        private static void Budgets()
        {
            foreach (string label in new[] {"small","atLimit","overLimit","shin","budget","held","law","none","reserve","capDepth"})
            {
                var a=Begin(); var f=new Foot(); Highs(a,f); var s=First(43); a.Pre(s);
                var i=Input(s,.0015f,.00235f);
                if (label=="atLimit") i.FreeProjected=.00195f+2f*Rescue.MaxDrop;
                if (label=="overLimit" || label=="capDepth") i.FreeProjected=.00305f;
                if (label=="capDepth") i.FreeSole=.0032f;
                if (label=="shin") i.FreeDelta=Vector3.up*(-.00475f);
                if (label=="budget") i.Ankle.Raw=i.Ankle.Issued=new Vector3(0f,-60f,0f);
                if (label=="held") i.FreeProjected=.001f;
                if (label=="law") i.Ankle.Hard=.001f;
                if (label=="none") i.FreeFootprint=default;
                if (label=="reserve") { i.Ankle.Selected=110f; i.Ankle.Raw=i.Ankle.Issued=new Vector3(70,0,0); }
                var planned=Near.Plan(s,i,default,false);
                var result=Commit(a,s,i,f);
                bool good=label=="small" || label=="atLimit";
                Check.That((result==Rescue.Result.Applied)==good && f.Writes==(good ? 1 : 0),label+" "+planned.State);
                if (good)
                {
                    Check.That(f.Net.x==i.Ankle.Issued.x && f.Net.z==i.Ankle.Issued.z && f.Net.y==planned.FootY &&
                        f.Delta==planned.FootY-i.Ankle.Issued.y && f.Net.magnitude<=i.Ankle.Cap && planned.End.FootY>=-Rescue.MaxDrop,label);
                }
                if (label=="shin") Check.That(planned.State==Near.Status.Shift && planned.End.LowerY!=0 &&
                    Snapshot(a.FirstReady).Contains("tooLarge-requiresShin-missingCapture=0|1|0"),"coupled solution rejected without re-solving");
            }
        }
        private static void Branches()
        {
            foreach (var arm in new[] {Rescue.Mode.Observe,Rescue.Mode.Apply})
            {
                var a=Begin(arm); var f=new Foot(); Highs(a,f,cache:true);
                var result=Select(a,f,cache:true);
                Check.That(result==(arm==Rescue.Mode.Apply ? Rescue.Result.Applied : Rescue.Result.Observed),"matched A/B choice");
                var applied=a.FirstReady.AppliedShoe(First(43).Frame);
                Check.That(applied.By==(arm==Rescue.Mode.Apply ? RightReturnHandoff.Owner.FirstReady : RightReturnHandoff.Owner.None) &&
                    (arm!=Rescue.Mode.Apply || applied.NetY==f.Net.y && applied.Original.y==f.Base.y) &&
                    a.FirstReady.AppliedShoe(First(44).Frame).By==RightReturnHandoff.Owner.None,"published post-first command bound to the same PRE");
                int writes=arm==Rescue.Mode.Apply ? 1 : 0;
                Check.That(f.Checks==1 && f.Writes==writes && f.Published==writes,"right actuator calls only in B");
                var s=First(43); a.Pre(s); Commit(a,s,Input(s,.0015f,.00235f),f);
                Hit(a,s,37f); // This interval scheduled only the collider.
                var next=Full(44); a.Pre(next); Hit(a,next,2.5f); Hit(a,next,-.5f);
                Check.That(!Snapshot(a.FirstReady).Contains("outcome=FULL_JOINED"),"wait for the following PRE to close the full interval");
                var release=RowAt(45); release.Formal=false; release.Authorized=0; a.Pre(release);
                var text=RightNearGroundContracts.Finish(a);
                Check.That(text.Contains("nativeFirst-verifiedHold-naturalNext-shift=1|1|0|1") &&
                    text.Contains("outcome=FULL_JOINED/joinedSignedNs=2") &&
                    text.Contains("immediateFull-closedJoined-signedNs-noFull-unknown=1|1|2|0|0"),"use only authorized net impulse of next solve");
                Check.That(text.Contains("excludedPhysicalWindows="+writes) && text.Contains("rightFirstReadyPhysicalAttempt="+(writes==1)) &&
                    f.Writes==writes,"native controls exclude actual interventions only");
            }
        }
        private static void Outcomes()
        {
            var expected=new Dictionary<string,string> { {"zero","FULL_NET_ZERO"}, {"cancel","FULL_NET_ZERO"}, {"unread","FULL_IMPULSE_UNKNOWN"},
                {"reject","FULL_IMPULSE_UNKNOWN"},{"exit","FULL_IMPULSE_UNKNOWN"},{"missing","FULL_IMPULSE_UNKNOWN"},{"partial","NO_FULL_LOAD"},
                {"held","FULL_GATE_INCONSISTENT"},{"wrongCount","FULL_GATE_INCONSISTENT"},{"contradict","ENDPOINT_LOAD_INCONSISTENT"},
                {"loadUnknown","ENDPOINT_LOAD_UNKNOWN"},{"release","RELEASE_AT_NEXT_PRE"},{"break","ENDPOINT_UNCLOSED"},
                {"choiceBreak","CHOICE_UNCLOSED"},{"stop","OPEN_AT_STOP"},{"fault","READ_FAULT"},{"signed","FULL_JOINED"} };
            foreach (var c in expected)
            {
                var a=Begin(); var f=new Foot(); Highs(a,f); Select(a,f); var choice=First(43); Hit(a,choice,111f);
                var t=Full(44);
                if (c.Key=="choiceBreak") t.Frame.Floor=t.Authorized=-90;
                if (c.Key=="loadUnknown") t.LoadsKnown=false;
                if (c.Key=="partial") { t.Loads=Load.Collider|Load.Foot; t.Eligible=false; t.Gate="WAIT_CLEARANCE"; }
                if (c.Key=="held") t.Gate="ADMITTED_HELD";
                if (c.Key=="wrongCount") t.Ready=1;
                if (c.Key=="contradict") t.Eligible=false;
                if (c.Key=="release") { t.Formal=false; t.Authorized=0; t.LoadsKnown=false; }
                a.Pre(t);
                if (c.Key=="unread") Hit(a,t,float.NaN);
                else if (c.Key=="reject") a.Callback(t.Frame,-107,false,"STAY",10f);
                else if (c.Key=="exit") a.Callback(t.Frame,t.Authorized,false,"EXIT",0f);
                else if (c.Key=="cancel") { Hit(a,t,2f); Hit(a,t,-2f); }
                else if (c.Key!="missing") Hit(a,t,c.Key=="zero" ? 0f : -4f);
                if (c.Key=="stop") a.Seal();
                else if (c.Key=="fault") a.Fault();
                else { var next=Full(45); if (c.Key=="break") next.Frame.Continuity++; a.Pre(next); Hit(a,next,250f); }
                string report=RightNearGroundContracts.Finish(a);
                Check.That(report.Contains("immediateFullNetZero="+(c.Value=="FULL_NET_ZERO" ? 1 : 0)) && report.Contains("/outcome="+c.Value+"/joinedSignedNs="+(c.Key=="signed" ? "-4" : "NA")),c.Key);
            }
        }
        private static void Faults()
        {
            foreach (var mark in new[] {"owner","write","publish"})
            {
                var f=new Foot { Foreign=mark=="owner", ThrowOnWrite=mark=="write", ThrowOnPublish=mark=="publish" };
                var a=Begin(); Highs(a,f); var r=Select(a,f);
                Check.That(r==(mark=="owner" ? Rescue.Result.OwnerUnavailable : mark=="write" ? Rescue.Result.WriteFault : Rescue.Result.PublishFault),mark);
                var s=First(43); a.Pre(s); var duplicate=Commit(a,s,Input(s,.001f,.00235f),f);
                Check.That((mark=="owner" ? Rescue.Safe(duplicate) : !Rescue.Safe(duplicate)) && f.Checks==1 &&
                    f.Writes==(mark=="owner" ? 0 : 1) && f.Published==(mark=="publish" ? 1 : 0),"no retries "+mark);
                a.Seal(); var b=new StringBuilder(); a.Append(b);
                Check.That(b.ToString().Contains("action="+r) &&
                    b.ToString().Contains("rightFirstReadyPhysicalAttempt="+(mark!="owner")),"record ambiguous writes "+mark);
            }
        }
        private static void Cycle(Audit a,Foot f,int n)
        {
            Highs(a,f,n); Select(a,f,n+3); Hit(a,First(n+3));
            var next=Full(n+4); a.Pre(next); Hit(a,next,1f);
            var off=RowAt(n+5); off.Formal=false; off.Authorized=0; a.Pre(off);
        }
        private static void Capacity()
        {
            var a=Begin(); var f=new Foot(); Cycle(a,f,40);
            var before=GC.GetAllocatedBytesForCurrentThread();
            for (int j=1;j<100;j++) Cycle(a,f,40+j*7);
            var bytes=GC.GetAllocatedBytesForCurrentThread()-before;
            Check.That(bytes==0 && f.Writes==100 && f.Published==100,"unbounded decision count and no per-step managed allocations: "+bytes);
            var text=RightNearGroundContracts.Finish(a);
            Check.That(text.Contains("saved-omitted=64|36") && text.Contains("immediateFull-closedJoined-signedNs-noFull-unknown=100|100|100|0|0"),"overflow is visible and exact totals survive");
            var longOne=Begin(); var port=new Foot();
            for (int n=40;n<84;n++)
            {
                var row=RowAt(n); longOne.Pre(row,n==40 ? Audit.Start.Ordinary : Audit.Start.None);
                Commit(longOne,row,Input(row),port,true); Hit(longOne,row);
            }
            Check.That(Select(longOne,port,84,true)==Rescue.Result.Applied,"real actuator past the 32-PRE observer prefix");
            var row0=First(84); Hit(longOne,row0);
            var higher=RowAt(85); longOne.Pre(higher); longOne.Pre(RowAt(40),Audit.Start.Ordinary);
            Check.That(Select(longOne,port,84)!=Rescue.Result.Applied && port.Writes==1,"reordered PRE cannot replay the physical write");
            longOne.Seal();
            Check.That(!longOne.FirstReady.Tracking,"closed run cannot acquire another window");
        }

        private static int I(string s) => int.Parse(s,CultureInfo.InvariantCulture);
        private static float F(string s) => s=="NA" ? float.NaN : float.Parse(s,CultureInfo.InvariantCulture);
        private static H.Law Law(H.Law law,string text)
        {
            if (text=="NA") return default;
            var c=text.Split('|');
            law.Raw=law.Issued=new Vector3(F(c[0]),F(c[1]),F(c[2]));
            law.Cap=F(c[3]); law.Selected=F(c[4]); return law;
        }
        private static Near.Trial? LoggedSeed(string s,float dt)
        {
            if (s=="NA") return null;
            var p=s.Split('|');
            var result=new Near.Trial { State=Enum.Parse<Near.Status>(p[0]) };
            if (!result.Issued) return result;
            result.KneeY=F(p[1]); result.FootY=F(p[2]);
            result.End.LowerY=F(p[3])*.001f; result.End.FootY=F(p[4])*.001f;
            result.End.Altered=result.State==Near.Status.Shift;
            result.End.LowerV=result.End.LowerY/dt; result.End.FootV=result.End.FootY/dt;
            result.Min=F(p[5])*.001f; result.Projected=F(p[6])*.001f; result.Gap=F(p[7])*.001f;
            return result;
        }
        private static void Replay()
        {
            var expected=new Dictionary<(string run,int origin),(int local,float mm)> {
                {("193B",5713),(5718,-.205740735f)}, {("194B",2806),(2810,-.438983023f)},
                {("194B",3457),(3461,-.192578703f)}, {("194B",4733),(4738,-.465503365f)} };
            using var stream=typeof(RightFirstReadyContracts).Assembly.GetManifestResourceStream("ARL.Contracts.RightFirstReady193194");
            using var reader=new StreamReader(stream);
            Audit audit=null; Foot foot=null;
            string run=null,entry=null,lastRead=null;
            int origin=0,windows=0,rows=0,positives=0,picks=0,carrying=0,selected=0;
            int root=0,body=0,floor=0,continuity=0;
            bool peerWas=false;
            void Close()
            {
                if (audit==null) return;
                expected.TryGetValue((run,origin),out var want);
                Check.That(selected==want.local && foot.Writes==(selected!=0 ? 1 : 0),"replay "+run+"/"+origin);
                if (carrying>0) { positives++; Check.That(selected==0,"existing carrying control "+run+"/"+origin); }
                audit.Seal();
            }
            for (string line;(line=reader.ReadLine())!=null;)
            {
                if (line.StartsWith('#')) continue;
                var p=line.Split('\t');
                if (p[0]=="W")
                {
                    Close(); windows++; run=p[1]; origin=I(p[2]); entry=p[3]; var id=p[4].Split('|');
                    root=I(id[0]); body=I(id[1]); floor=I(id[2]); continuity=I(id[3]); carrying=I(p[5].Split('|')[1]);
                    selected=0; audit=Begin(); foot=new Foot(); lastRead=null; peerWas=false; continue;
                }
                rows++; var clock=p[1].Split('|'); var times=p[2].Split('|');
                int local=I(clock[0]); float dt=F(times[0])*.001f;
                var frame=LeftReleaseContactContracts.Sample(local,I(clock[1]),I(clock[2]),body,dt);
                frame.Root=root; frame.Floor=floor; frame.Continuity=continuity; frame.Age=F(times[1])*.001f;
                var gap=p[5].Split('|'); frame.Gap=F(gap[0])*.001f;
                var s=RightNearGroundContracts.Row(frame); var motion=p[3].Split('|');
                s.Motion=motion[0]; s.Gait=motion[1]; s.Strong=bool.Parse(motion[2]);
                s.Identity=bool.Parse(motion[3]); s.FivePoints=bool.Parse(motion[4]);
                var g=p[4].Split('|'); s.Geometry=g[0]; s.Inside=g[1]=="True"; s.Min=F(g[2])*.001f; s.Pred=F(g[3])*.001f;
                s.GapY=F(gap[1])*.001f; s.GapXZ=F(gap[2])*.001f; s.Base=p[6];
                var gate=p[7].Split('|'); s.Gate=gate[0]; s.Ready=I(gate[1]); s.Eligible=bool.Parse(gate[2]);
                s.LoadsKnown=p[8]!="NA"; if (s.LoadsKnown) s.Loads=(Load)I(p[8]);
                if (local==origin) Check.That(s.Motion==entry,"native ordinary entry motion");
                audit.Pre(s,local==origin ? Audit.Start.Ordinary : Audit.Start.None);
                var height=Input(s); height.State=Enum.Parse<H.Status>(p[11]);
                var bodies=p[12].Split('|'); height.Hips.Parent=I(bodies[0]); height.Hips.Left=I(bodies[1]);
                height.Hips.Right=height.Upper=I(bodies[2]); height.Lower=I(bodies[3]); height.Foot=I(bodies[4]);
                var peer=p[13].Split('|'); height.Right.Foot.Local=I(peer[0]); height.Right.Foot.Body=I(peer[1]);
                height.Right.Loaded=bool.Parse(peer[2]); height.Right.Normal=bool.Parse(peer[3]); height.Hips.Known=bool.Parse(peer[4]);
                height.Right.Foot.Was=peerWas; height.Right.Foot.Active=height.Right.Loaded; peerWas=height.Right.Foot.Active;
                height.Right.Geometry=height.Right.Inside=height.Right.Loaded && height.Right.Normal;
                height.Ankle=Law(height.Ankle,p[14]); height.Knee=Law(height.Knee,p[15]);
                if (p[16]!="NA") { var free=p[16].Split('|'); height.FreeSole=F(free[0])*.001f; height.FreeProjected=F(free[1])*.001f; }
                // Reuse the real pre-solve law result: raw unlogged bone vectors and native constraint impulses
                // cannot be reconstructed from the scalar game trace. No off-line physics solve is claimed.
                var trial=LoggedSeed(p[17],dt);
                var decision=audit.FirstReady.Visit(frame.Step,local,height,Rescue.Mode.Apply,foot,
                    trial.HasValue ? new Rescue.SeedReceipt(frame,trial.Value) : null);
                if (decision==Rescue.Result.Applied)
                {
                    picks++; selected=local;
                    var want=expected[(run,origin)];
                    Check.That(lastRead=="VerifiedGeometry" && carrying==0 && Near.HasFirst(s),"settled previous Hold and native first");
                    Check.Near(trial.Value.End.FootY*1000f,want.mm,.00001f,"recorded model's one-solve shift");
                    Check.That(foot.Delta==trial.Value.FootY-height.Ankle.Issued.y && foot.Net.x==height.Ankle.Issued.x &&
                        foot.Net.z==height.Ankle.Issued.z && trial.Value.End.LowerY==0f,"archived 3-D budgets and shoe-only write");
                }
                // Deliver that solve's actual callback only AFTER the actuator has returned.
                var cb=p[9].Split('|');
                Check.That(I(cb[0])+I(cb[1])==1 && cb[2]=="0" && cb[4]=="0" && cb[5]=="0","single directly measured callback");
                audit.Callback(frame,floor,false,cb[0]=="1" ? "ENTER" : "STAY",F(p[10]));
                lastRead=p[18]; // Used solely in assertions at the next pre-solve decision.
            }
            Close();
            Check.That(windows==25 && rows==191 && positives==12 && picks==4,"three game logs, reviewed native positives and selected windows");
        }
    }
}
