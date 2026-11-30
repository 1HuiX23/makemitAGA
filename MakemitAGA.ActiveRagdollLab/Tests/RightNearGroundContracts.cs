using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using MakemitAGA.ActiveRagdollLab.Physics;
using UnityEngine;
using Near = MakemitAGA.ActiveRagdollLab.Physics.RightNearGroundCandidate;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit;
using H = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffHeight;
using Load = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffAudit.Load;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;

namespace ARL.Contracts
{
    internal static class RightNearGroundContracts
    {
        internal static void Run()
        {
            Check.Run("193 preserves lateral actuator budgets, knee safety and the native good corridor", Budget);
            Check.Run("193 seeded joint-budget checks across changing time steps, loads and ankle directions", BoundedSolutions);
            Check.Run("193 partial foot and complete shin forecasts preserve native residuals and positive-control uncertainty", Attribution);
            Check.Run("193 rejects missing or foreign commands, geometry, peer and load authority", Boundaries);
            Check.Run("193 uses endpoint dt and velocity, blocks altered contact, and preserves genuine native receipts", Readback);
            Check.Run("193 two PREs share one propagated trajectory and the previous observed solve", Pairs);
            Check.Run("193 bounds coverage, marks missing evidence, and freezes independent opposite controls", Coverage);
            Check.Run("193 same-state arbitration and bounded capture allocate zero hot managed bytes", Allocation);
            Check.Run("192 real right moving windows: common static shifts, partial impulses and untouched native positive controls", Historical);
        }

        internal static Audit.Step Row(Frame f) => new Audit.Step { Frame=f, Authorized=f.Floor,
            Formal=true, Strong=true, Identity=true, FivePoints=true, Inside=true, LoadsKnown=true,
            Loads=Load.Collider, Motion="STEADY", Gait="STANCE_CANDIDATE", Base="READY", Gate="WAIT_CLEARANCE", Geometry="GATE",
            Min=.003f, Pred=.003f, GapY=f.Gap };
        internal static H.Input Input(in Audit.Step s,float free=.003f,float predicted=.003f)
        {
            var i=HandoffHeightContracts.Row(s.Frame,LeftHandoffAudit.Phase.Formal,s.Frame.Local).Height;
            i.Hips.Right=i.Upper; i.Hips.Left=-24;
            i.FreeFootprint=new FootBoxGeometry.PlanarFootprint(Vector3.zero,.1f,.2f,new Vector3(1f,1f,1f));
            i.FreeSole=free; i.FreeProjected=predicted; i.FreeDelta=Vector3.up*.002f;
            return i;
        }
        internal static Audit.Step Ready(Audit.Step r)
        {
            r.Ready=1; r.Gate="WAIT_TWO_FIXED_SAMPLES"; r.Min=r.Pred=.001f; return r;
        }
        internal static Audit.Step Full(Audit.Step r)
        {
            r=Ready(r); r.Eligible=true; r.Loads=Load.Full; r.Ready=2; r.Gate="ADMITTED"; return r;
        }

        private static void Budget()
        {
            var s=Row(LeftReleaseContactContracts.Sample()); var i=Input(s);
            var t=Near.Plan(s,i,default,false);
            Check.That(t.State==Near.Status.Shift && t.End.FootY<0f && t.KneeY==0f,"smallest downward net is available");
            Check.Near(t.Min,.00195f,1e-7f,"new min");
            Check.Near(t.Projected,i.FreeProjected+2f*t.End.FootY,1e-7f,"forecast includes the velocity change");
            Check.Near(t.FootY,t.End.FootY/(s.Frame.Step.Dt*s.Frame.Step.Dt),1e-4f,"full net accel vs endpoint displacement");
            i.FreeDelta=new Vector3(.003f,-.0045f,0f);
            var coupled=Near.Plan(s,i,default,false);
            Check.That(coupled.Issued && coupled.End.LowerY < 0f && coupled.Gap<=H.GuardGap+.0000002f,"shin and shoe move together inside ankle budget");
            i.FreeKnee=new Vector3(0f,-.0299f,0f);
            Check.That(!Near.Plan(s,i,default,false).Issued,"cannot move shin beyond hard knee");
            i=Input(s); i.Ankle.Raw=i.Ankle.Issued=new Vector3(36,0,48);
            Check.That(Near.Plan(s,i,default,false).State==Near.Status.AnkleBudget,"XZ consumes the whole spherical budget");
            i.Ankle.Raw=i.Ankle.Issued=new Vector3(30,0,40);
            t=Near.Plan(s,i,default,false);
            Check.That(t.Issued && new Vector3(30,t.FootY,40).magnitude<=i.Ankle.Cap,"unchanged x/z and admissible 3D magnitude");
            i.FreeSole=i.FreeProjected=.0015f; s=Ready(s);
            t=Near.Plan(s,i,default,false);
            Check.That(t.State==Near.Status.Hold && !t.End.Altered && t.FootY==i.Ankle.Issued.y,"native forecast in corridor left alone");
            i.FreeSole=.02f; Check.That(Near.Plan(s,i,default,false).State==Near.Status.Range,"no lowered target for high swing");
            i.FreeSole=i.FreeProjected=-.005f; Check.That(Near.Plan(s,i,default,false).State==Near.Status.LowOrGapOnly,"no upward correction for low landing");
        }

        private static void BoundedSolutions()
        {
            var random=new Random(193);
            float Draw(float min,float max) => min+(float)random.NextDouble()*(max-min);
            int changed=0, coupled=0, beyond=0;
            for(int z=0;z<2400;z++)
            {
                var f=LeftReleaseContactContracts.Sample(dt:Draw(.009f,.04f));
                var s=Row(f); var i=Input(s,Draw(.0018f,.006f),Draw(.001f,.008f));
                i.Ankle.Raw=i.Ankle.Issued=new Vector3(Draw(-38,38),Draw(-10,10),Draw(-38,38));
                i.Knee.Raw=i.Knee.Issued=new Vector3(Draw(-40,40),Draw(-10,10),Draw(-40,40));
                i.FreeDelta=new Vector3(Draw(-.004f,.004f),Draw(-.008f,.006f),Draw(-.003f,.003f));
                i.FreeKnee=new Vector3(Draw(-.015f,.015f),Draw(-.029f,.029f),Draw(-.01f,.01f));
                i.Ankle.Drag=Draw(0f,8f); i.Knee.Drag=Draw(0f,8f);
                var t=Near.Plan(s,i,default,false);
                if (!t.Issued) { beyond++; continue; }
                if (t.State!=Near.Status.Shift) continue;
                changed++; if (t.End.LowerY!=0f) coupled++;
                var ankle=i.Ankle.Issued; ankle.y=t.FootY; var knee=i.Knee.Issued; knee.y=t.KneeY;
                Check.That(ankle.magnitude<=i.Ankle.Cap+.000015f && knee.magnitude<=i.Knee.Cap+.000015f,"uncoupled XZ budgets");
                Check.That(t.Min>=-1e-7f && t.Min<=.001951f && t.Projected>=H.GuardLow-.0000001f &&
                    t.Projected<=.001951f && t.Gap<=H.GuardGap+.0000001f, "both shoe clearances and ankle gap");
                Check.That((i.FreeKnee+Vector3.up*t.End.LowerY).magnitude<i.Knee.Hard &&
                    Mathf.Abs(t.End.LowerY)<=Near.MaxShift+.0000001f && t.End.FootY>=-Near.MaxShift-.0000001f && t.End.FootY<=0,
                    "both endpoint shifts and knee hard limit");
                float d=f.Step.Dt;
                Check.Near(t.End.FootY,(ankle.y-i.Ankle.Issued.y)*d*d*(1-i.Ankle.Drag*d),1e-7f,"real net and damping");
            }
            Check.That(changed>200 && coupled>60 && beyond>100,"mixed feasible and impossible budgets exercised");
        }

        private static void Attribution()
        {
            foreach(bool lower in new[]{true,false})
            {
                var a=new Audit(true); var p=Ready(Row(LeftReleaseContactContracts.Sample()));
                var i=Input(p,.001f,.001f);
                if (!lower) i.State=H.Status.ShinMotion;
                var terms=new Near.Parts { FootKnown=true, LowerKnown=lower, FootCoast=.001f,
                    FootTether=.002f, SoleRotation=-.002f, LowerCoast=.001f };
                a.Pre(p,Audit.Start.Ordinary); a.AttachNearGround(p.Frame.Step,p.Frame.Local,i,terms);
                a.Callback(p.Frame,p.Authorized,false,"STAY",0f);
                var n=Full(Row(LeftReleaseContactContracts.Next(p.Frame))); n.Frame.Ankle.y+=.003f; n.Min=.0015f;
                Capture(a,n,Input(n),j:5f);
                var end=Row(LeftReleaseContactContracts.Next(n.Frame)); end.Formal=false; a.Pre(end);
                var log=Finish(a);
                var trace=log.Split('\n').First(v=>v.StartsWith("RIGHT_NEAR_GROUND_PRE_V041930/"));
                Check.That(trace.Contains("sole-coast-tether-rotationMm=1|2|-2") && trace.Contains("nativeNonzero-signedNs=0|0"),"foot-only evidence survives missing shin");
                var residual=trace.Split("actualLowerRise-freeResidualMm=")[1].Split('/')[0].Split('|');
                Check.Near(F(residual[0]),3f,.0001f,"lower anchor measured from signed gap");
                if (lower)
                {
                    Check.Near(F(residual[1]),2f,.0001f,"measured rise minus six-term native forecast");
                    Check.That(log.Contains("positiveControl=REVIEWED_UNCHANGED"),"untouched native pair actually observed");
                }
                else Check.That(residual[1]=="NA" && !trace.Contains("kneeXYZ") && log.Contains("positiveControl=INCOMPLETE"),
                    "unsupported shin or control never becomes a measured zero");
            }
        }

        private static void Boundaries()
        {
            foreach (string reason in new[]{"clock","stale","source","foot","rightHip","floor","five","inside","fresh","strong","unknownGate","pulse",
                     "peerFloor","peerNormal","budget","schedule","eligible","native","footprint","kneeReceipt","ankleBoost","hard"})
            {
                var s=Row(LeftReleaseContactContracts.Sample()); var i=Input(s);
                switch(reason)
                {
                    case "clock": i.Local++; break; case "stale": s.Frame.Age=.101f; break;
                    case "source": i.Source.Time+=1f; break; case "foot": i.Foot++; break;
                    case "rightHip": i.Hips.Right++; break; case "floor": s.Authorized++; break; case "five": s.FivePoints=false; break;
                    case "inside": s.Inside=false; break; case "strong": s.Strong=false; break;
                    case "fresh": s.Frame.FreshSequence=false; break; case "unknownGate": s.Gate="UNKNOWN"; break;
                    case "pulse": i.State=H.Status.Pulse; break; case "peerFloor": i.Right.Foot.Floor++; break;
                    case "peerNormal": i.Right.Loaded=true; i.Right.Foot.Active=true; break; case "budget": i.Hips.RightRatio=1.1f; break;
                    case "schedule": s.LoadsKnown=false; break; case "eligible": s.Eligible=true; break; case "native": s.Loads=Load.Full; break;
                    case "footprint": i.FreeFootprint=default; break; case "kneeReceipt": i.Knee.Raw=Vector3.up*3f; break;
                    case "ankleBoost": i.Ankle.Selected=90; i.Ankle.Raw=i.Ankle.Issued=Vector3.up*65f; break;
                    case "hard": i.KneeGap=Vector3.up*.035f; break;
                }
                Check.That(!Near.Plan(s,i,default,false).Issued,"hold on "+reason);
            }
            var h=Row(LeftReleaseContactContracts.Sample()); var cmds=Input(h);
            h.Base="AWAIT_FRESH_FORMAL_CALLBACK"; h.Gate="NO_AUTHORIZED_CONTACT"; h.Geometry="ENTRY";
            Check.That(Near.Plan(h,cmds,default,true).Issued && !Near.Plan(h,cmds,default,false).Issued,
                "only the real ordinary H may anticipate a callback; it does not count as a ready sample");
        }

        private static void Readback()
        {
            var from=Row(LeftReleaseContactContracts.Sample()); var old=Input(from);
            var trial=Near.Plan(from,old,default,false);
            var to=Row(LeftReleaseContactContracts.Next(from.Frame,.01f)); var next=Input(to);
            from.Next=to.Frame.Local; from.Stay=1;
            var read=Near.ReadNext(from,old,trial,to,next);
            Check.That(read.State==Near.Status.VerifiedGeometry,"same free support returns a qualified endpoint");
            Check.Near(read.Projected,to.Pred+trial.End.FootY+trial.End.FootV*.01f,1e-7f,"actual endpoint's own dt");
            from.Nonzero=2; from.Impulse=0d;
            Check.That(Near.ReadNext(from,old,trial,to,next).State==Near.Status.ContactUnknown,"opposed nonzero callbacks do not create a zero");
            from.Nonzero=1; from.Impulse=.004005d;
            Check.That(Near.ReadNext(from,old,trial,to,next).State==Near.Status.ContactUnknown,"2618 small native collision stops altered prediction");
            var hold=Near.Plan(from,Input(from,.001f,.001f),default,false);
            to=Ready(to);
            Check.That(Near.ReadNext(from,old,hold,to,next).State==Near.Status.VerifiedGeometry,"unchanged motion can use its actual nonzero result");
            foreach (string reason in new[]{"exit","unread","rejected","missing","floor","local","peer","lostSupport","newShin","noNormal","notGate","toeOnly"})
            {
                var s=from; s.Impulse=0; s.Nonzero=0; var n=to; var evidence=next; var prev=old;
                switch(reason)
                {
                    case "exit": s.Exit=1; break; case "unread": s.Unread=1; break; case "rejected": s.Rejected=1; break;
                    case "missing": s.Stay=0; break; case "floor": n.Frame.Floor++; break; case "local": n.Frame.Local++; break;
                    case "peer": evidence.Right.Foot.SourceContinuity++; break; case "lostSupport": prev.Right.Loaded=true; break;
                    case "newShin": evidence.Lower++; break; case "noNormal": n.Base="NO_AUTHORIZED_NORMAL"; break;
                    case "notGate": n.Geometry="OBSERVER"; break; case "toeOnly": n.FivePoints=false; break;
                }
                Check.That(Near.ReadNext(s,prev,trial,n,evidence).State!=Near.Status.VerifiedGeometry,"refuse endpoint "+reason);
            }
        }

        internal static void Capture(Audit a,Audit.Step s,H.Input i,Audit.Start start=Audit.Start.None,bool hit=true,float j=0f)
        {
            a.Pre(s,start);
            if (a.WantsNearGround(s.Frame.Step,s.Frame.Local,out bool endpoint))
            {
                if (endpoint) i.State=H.Status.Endpoint;
                a.AttachNearGround(s.Frame.Step,s.Frame.Local,i,default);
                Check.That(!a.WantsNearGround(s.Frame.Step,s.Frame.Local,out _),"one capture per pending PRE");
                a.AttachNearGround(s.Frame.Step,s.Frame.Local,default,default);
            }
            if (hit) a.Callback(s.Frame,s.Authorized,false,"STAY",j);
        }
        internal static string Finish(Audit a)
        { a.Seal(); var text=new StringBuilder(); a.Append(text); return text.ToString(); }

        private static void Pairs()
        {
            foreach(string kind in new[]{"pair","one","native","contact","release","freshMissing","firstOnly","secondHigh","nativeLoss"})
            {
                var a=new Audit(true);
                var h=Row(LeftReleaseContactContracts.Sample());
                if (kind=="native") h=Ready(h);
                var i=kind=="native" ? Input(h,.001f,.001f) : Input(h);
                Capture(a,h,i,Audit.Start.Ordinary,true,kind=="contact" ? .004f : 0f);
                var r=Row(LeftReleaseContactContracts.Next(h.Frame));
                if (kind=="release") r.Formal=false;
                if (kind=="native") r=Full(r);
                if (kind=="nativeLoss") { r=Ready(r);r.Min=r.Pred=-.0029f; }
                // Same baseline is re-read at the next PRE. The carried velocity makes
                // its second command different from a fresh seed at this PRE.
                var next=Input(r,.0048f,.0062f);
                if (kind=="freshMissing") { r.Base="NO_AUTHORIZED_NORMAL"; r.FivePoints=false; }
                if (kind!="firstOnly") Capture(a,r,next,hit:true,j:kind=="native" ? 5f : 0f);
                var last=Row(LeftReleaseContactContracts.Next(r.Frame));
                last.Min=.0048f; last.Pred=kind=="secondHigh" ? .020f : .0062f;
                if (kind=="pair" || kind=="secondHigh") Capture(a,last,Input(last));
                if (kind=="native") { last.Formal=false; a.Pre(last); }
                string log=Finish(a);
                string start=log.Split('\n').Single(x=>x.StartsWith("RIGHT_NEAR_GROUND_PAIR_V041930/origin-local=40|40/"));
                Check.That(start.Contains(kind=="pair" ? "twoPRE=CONDITIONAL" : kind=="native" ? "twoPRE=NATIVE" : "twoPRE=UNPROVEN"),kind+" "+start);
                if (kind=="contact") Check.That(start.Contains("next=ContactUnknown"),"native impact cut");
                if (kind=="native") Check.That(log.Contains("nativeFirstJoined-count-Ns=41|1|5") && log.Contains("positiveTouched=1|1|0"),"positive retains native load credit only");
                if (kind=="pair") Check.That(log.Contains("conditionalWindows-ofWhichNativeUnloaded-nativeReadyLosses-faults=1|1|0|0") &&
                    log.Contains("nativeFirstJoined-count-Ns=0|0|0"),"two hypothetical PREs never become native load");
                if (kind=="nativeLoss") Check.That(log.Contains("nativeReadyLosses-faults=0|0|1|0"),"would lose a real ready sample");
            }
        }

        private static void Coverage()
        {
            foreach(var motion in new[]{"STEADY","START","LOW_SPEED","TURN","DECEL","STOP","ACCEL","IDLE","UNKNOWN"})
            {
                var a=new Audit(true); var h=Row(LeftReleaseContactContracts.Sample()); h.Motion=motion;
                a.Pre(h,Audit.Start.Ordinary); bool expected=motion!="IDLE" && motion!="UNKNOWN";
                Check.That(a.WantsNearGround(h.Frame.Step,h.Frame.Local,out _)==expected,"logged classes "+motion);
                var r=Full(Row(LeftReleaseContactContracts.Next(h.Frame))); a.Pre(r);
                Check.That(a.WantsNearGround(r.Frame.Step,r.Frame.Local,out bool end)==expected && end==expected,"first admitted endpoint");
                var tail=Full(Row(LeftReleaseContactContracts.Next(r.Frame))); a.Pre(tail);
                Check.That(!a.WantsNearGround(tail.Frame.Step,tail.Frame.Local,out _),"no forecasts while loaded");
                var text=Finish(a);
                if (expected) Check.That(text.Contains("missingCommands=0|0|0|2"),"missed endpoint is visible; missing capture has no synthetic read");
            }
            foreach(var arm in new[]{Audit.Start.CarryIn,Audit.Start.Recovery})
            {
                var a=new Audit(true); var r=Row(LeftReleaseContactContracts.Sample()); a.Pre(r,arm);
                Check.That(!a.WantsNearGround(r.Frame.Step,r.Frame.Local,out _),"ordinary-only policy");
            }
            var bound=new Audit(true); var s=Row(LeftReleaseContactContracts.Sample());
            for(int k=0;k<Audit.DetailLimit+3;k++)
            {
                bound.Pre(s,k==0?Audit.Start.Ordinary:Audit.Start.None);
                Check.That(bound.WantsNearGround(s.Frame.Step,s.Frame.Local,out _)==(k<Audit.DetailLimit),"bounded prefix "+k);
                s=Row(LeftReleaseContactContracts.Next(s.Frame));
            }
            Check.That(Finish(bound).Contains("prefixOmittedBeforeFull=True"),"unvisited tail is explicit");
        }

        private static void Allocation()
        {
            const int count=Audit.DetailLimit;
            // Build the injected game receipts before timing. Two consecutive native windows
            // share the same preallocated observer, as they would in a running Hip session.
            var audit=new Audit(true);
            var rows=new Audit.Step[count*2+1];
            var inputs=new H.Input[rows.Length];
            var frame=LeftReleaseContactContracts.Sample();
            for (int n=0;n<rows.Length;n++)
            {
                rows[n]=Row(frame);
                inputs[n]=Input(rows[n]);
                frame=LeftReleaseContactContracts.Next(frame);
            }
            var release=rows[count]; release.Formal=false; release.Authorized=0;
            void Replay(int start)
            {
                for (int k=0;k<count;k++)
                {
                    ref var r=ref rows[start+k];
                    audit.Pre(r,k==0 ? Audit.Start.Ordinary : Audit.Start.None);
                    audit.AttachNearGround(r.Frame.Step,r.Frame.Local,inputs[start+k],default);
                    audit.Callback(r.Frame,r.Authorized,false,"STAY",0f);
                }
            }
            Replay(0);
            audit.Pre(release);
            long allocated=GC.GetAllocatedBytesForCurrentThread();
            Replay(count+1);
            long bytes=GC.GetAllocatedBytesForCurrentThread()-allocated;
            Check.That(bytes==0,"preallocated right observer allocated "+bytes+" bytes in the live follow path");
        }

        private static float F(string s) => s=="NA" ? float.NaN : float.Parse(s,CultureInfo.InvariantCulture);
        private static void Historical()
        {
            using var stream=typeof(RightNearGroundContracts).Assembly.GetManifestResourceStream("ARL.Contracts.RightNearGround192");
            using var reader=new StreamReader(stream);
            var windows=new Dictionary<int,(string motion,int first,int joined)>();
            var steps=new Dictionary<int,List<string[]>>();
            for(string line; (line=reader.ReadLine())!=null;)
            {
                if (line.StartsWith("#")) continue;
                var p=line.Split('\t'); int o=int.Parse(p[1]);
                if (p[0]=="W")
                {
                    windows[o]=(p[2],int.Parse(p[3]),int.Parse(p[4])); steps[o]=new List<string[]>();
                }
                else steps[o].Add(p);
            }
            Check.That(windows.Count==14 && steps.Values.Sum(l=>l.Count)==164 && windows.Values.Count(w=>w.joined>0)==7,
                "all ordinary moving 192 controls and failures");
            Check.That(windows.Values.Count(w=>w.motion=="STEADY")==9 && windows.Values.Count(w=>w.motion=="STEADY" && w.joined>0)==3,
                "9 formal entries, only 3 native loaded steady windows");
            var bounds=new Dictionary<int,float>{{2611,.2110641f},{2674,.43845582f},{3765,15.1127319f},{3894,2.2333684f},
                {4737,float.PositiveInfinity},{4777,.83329511f},{5682,.49283767f}};
            bool Valid(string[] v) => v[5]=="GATE" && v[6]=="1" && v[13]=="READY" && v[17]=="1" && F(v[9])<=5 && F(v[12])<=100;
            foreach(var (o,expected) in bounds)
            {
                float best=float.PositiveInfinity; var list=steps[o];
                for(int k=1;k<list.Count;k++)
                {
                    var x=list[k-1]; var y=list[k];
                    if (int.Parse(y[2])!=int.Parse(x[2])+1 || x[21]!=y[2] || !Valid(x) || !Valid(y)) continue;
                    var heights=new[]{F(x[7]),F(x[8]),F(y[7]),F(y[8])};
                    float lo=MathF.Max(0,heights.Max()-2),hi=heights.Min()+3;
                    if (lo<=hi) best=MathF.Min(best,lo);
                }
                Check.That(float.IsPositiveInfinity(expected) ? float.IsPositiveInfinity(best) : MathF.Abs(best-expected)<.00001f,
                    "two measured samples with one constant shift, millimetres "+o);
            }
            var a=steps[2611].Single(x=>x[2]=="2618"); var b=steps[2611].Single(x=>x[2]=="2619");
            Check.That(a[18]=="2" && b[18]=="2" && F(a[20])>0f && F(b[20])>0f,"native unloaded nonzero in both solves");
            Check.That(steps[4777].Single(x=>x[2]=="4780")[13]=="NO_AUTHORIZED_NORMAL","second PRE has lost normal");
            Check.That(windows[3958]==("STEADY",3963,17) && windows[4672].joined==8 && windows[3275].joined==6 &&
                steps[3958].Single(x=>x[2]=="3962")[14]=="WAIT_TWO_FIXED_SAMPLES","native successful controls kept");
            foreach(var (o,list) in steps)
            {
                int firstFull=0, firstJoined=0, closedHits=0;
                foreach(var p in list)
                {
                    int local=int.Parse(p[2]);
                    // Only shared and local order are needed here. Absolute Unity times
                    // and unlogged actuator receipts are deliberately not reconstructed.
                    var f=LeftReleaseContactContracts.Sample(local,int.Parse(p[3]),int.Parse(p[4]),-9484,1f/60f);
                    f.Floor=-11876; f.Root=54660; f.Gap=F(p[9])*.001f; f.Age=F(p[12])*.001f;
                    var row=Row(f); row.Base=p[13]; row.Gate=p[14]; row.Ready=int.Parse(p[15]); row.Eligible=p[16]=="1";
                    row.Strong=row.FivePoints=row.Identity=p[17]=="1";
                    row.Geometry=p[5]; row.Inside=p[6]=="1"; row.Min=F(p[7])*.001f; row.Pred=F(p[8])*.001f;
                    row.GapY=F(p[10])*.001f; row.GapXZ=F(p[11])*.001f; row.Loads=(Load)int.Parse(p[18]);
                    row.Nonzero=int.Parse(p[19]); row.Impulse=F(p[20]); row.Next=int.Parse(p[21]);
                    Check.That(Near.HasFirst(row)==(row.Gate=="WAIT_TWO_FIXED_SAMPLES") && row.Joined==(p[22]=="1"),"real gate and native load at "+local);
                    if (row.Full && firstFull==0) firstFull=local;
                    if (row.Joined) { if (firstJoined==0) firstJoined=local; closedHits++; }
                    var receipt=new H.Input { Step=f.Step, Source=f.Source, Local=local, State=H.Status.MissingReceipt };
                    Check.That(!Near.Plan(row,receipt,default,local==o).Issued,"unavailable vectors in 192 at "+local);
                }
                Check.That(firstJoined==windows[o].first && firstFull==firstJoined,"prefix contains original first closure "+o);
                if (list.Count<Audit.DetailLimit) Check.That(closedHits==windows[o].joined,"all recorded loaded solves "+o);
            }
        }
    }
}
