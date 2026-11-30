using System;
using System.Linq;
using System.Text;
using UnityEngine;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.LeftLoadedAnkleAudit;
using Brake = MakemitAGA.ActiveRagdollLab.Physics.LeftLoadedAnkleBrake;
using Clock = ARL.Contracts.LeftReleaseContactContracts;

namespace ARL.Contracts
{
    internal static partial class LeftLoadedBrakeContracts
    {
        private const string SeqStep="LEFT_LEAD_SEQUENCE_STEP_V042110/", SeqWindow="LEFT_LEAD_SEQUENCE_WINDOW_V042110/";
        private static string SeqField(string row,string key) => row.Split('/').Single(x=>x.StartsWith(key+"=")).Substring(key.Length+1);
        private static string[] SeqRows(string s,string tag) => s.Split('\n').Where(x=>x.StartsWith(tag)).ToArray();
        private static string SeqReport(Audit a) { var b=new StringBuilder();a.Append(b);return b.ToString(); }

        private static void LeadSequenceTests()
        {
            Check.Run("211 recorded 210 B1-B4 Early origins, gate distances, old-evidence censoring and normal controls", SequenceArchive);
            Check.Run("211 sequential PD and equal/opposite normal impulse use final native pair once at each actual dt", SequenceDynamics);
            Check.Run("211 tilted normals, clipped 3D knee input, held sources and over-limit gate outcomes", TiltedSequence);
            Check.Run("211 native and shadow validation distinguish partial writes, peer loss, concurrent writes, stale source, joints and ground", SequenceHoles);
            Check.Run("211 left-first, peer-first and peer-after-gate give identical physical follow-ups and stamped free endpoints", SequencePeerOrder);
            Check.Run("211 recording is prospective, remains read-only and cannot extend beyond eight closed solves", SequenceCap);
        }

        private static void SequenceArchive()
        {
            var data=Fixture("LeadSequence210").ToArray();
            foreach (var g in data.Where(x=>x[0]=="G"))
            {
                int origin=int.Parse(g[2]),gate=int.Parse(g[3]);
                var events=data.Where(x=>x[0]=="S" && x[1]==g[1]).ToArray();
                var a=new Audit(leadCohort:true);
                var f=Clock.Sample(local:int.Parse(events[0][2]),dt:F(events[0][3])*.001f);
                foreach (var e in events)
                {
                    Check.That(f.Local==int.Parse(e[2]),"no gap in the captured source");
                    var pre=Row(f);pre.Motion=e[4];a.Pre(pre);
                    var next=Clock.Next(f,F(e[3])*.001f);
                    var s=Solve(f,F(e[5]),F(e[6]));s.GroundY=F(e[7]);
                    a.Settle(next,pre.Lower,pre.Authorized,true,s,default);f=next;
                }
                a.Gate(f,-13);a.Seal();string report=SeqReport(a);
                string row=SeqRows(report,SeqWindow).Single();
                Check.That(f.Local==gate && SeqField(row,"origin-end")==origin+"|"+gate &&
                    SeqField(row,"solves-replayed")== (gate-origin)+"|0" && SeqField(row,"cut")=="MissingCommand" &&
                    SeqField(row,"gateResult")=="Incomplete","compact receipts cannot certify an unprinted closed-loop command sequence");
                bool oldThree=g[1]=="B2";
                Check.That(g[5]==(oldThree?"7|7":"1|1") && g[4]==(oldThree?"SpeedLimit|Rejected":"Feasible|Applied") &&
                    F(g[7])<F(g[6].Split('|')[0]) && (oldThree ? F(g[9])<30f && F(g[6].Split('|')[2])>30f : g[9]=="NA"),
                    "the archived first pulse and the 211 feedback claim are separate");
            }
            var controls=data.Where(x=>x[0]=="N").ToArray();
            Check.That(controls.Length==5 && controls.All(x=>x[2]=="Ordinary" && F(x[3].Split('|')[2])<29f),
                "five selected ordinary controls from the completed run");
        }

        private static (string Report,Pair Owner) SequenceRun(string fault="",bool peerFirst=true,bool gate=true,bool physical=true)
        {
            var mode=physical ? Brake.Mode.Apply : Brake.Mode.Off;
            var a=new Audit(physical:mode,upwardLimit:mode,reserve:Brake.Mode.Apply,leadCohort:true);
            var owner=new Pair();var f=Clock.Sample(local:100,dt:1f/60f);
            float[] gaps={8f,10.7f,13.4f,16.2f,19f,22f,25.2f,26.7f,27.8f,28.6f,gate ? (fault=="overAtGate" ? 45f : fault=="inside" ? 30.01f : 30.2f) : 28.9f,29f,29f,29f,29f,29f};
            int last=gate ? 10 : gaps.Length-1;
            for (int k=0;k<last;k++)
            {
                a.Pre(Row(f));
                var c=Command(f); c.Knee=-.012f*Vector3.up; c.Hip=.003f*Vector3.up;
                c.LowerV=Vector3.up*.75f;CommandNet(ref c,Vector3.up*3.1f);
                if (fault=="tilted")
                {
                    c.Normal=new Vector3(-.2f,.98f,0f).normalized;
                    CommandNet(ref c,new Vector3(58f,18f,8f));
                }
                float normalRaw=Vector3.Dot(c.Raw,c.Normal);
                c.KneeV=c.Normal*((-normalRaw*(11f/7f)-400f*Vector3.Dot(c.Knee,c.Normal))/40f);
                if (fault=="velocity" && k==7) c.KneeV+=Vector3.up*.08f;
                if (fault=="nativeRefusal" && k==6) c.LowerV=Vector3.zero;
                if (fault=="upperFault" && k==6) owner.Fault="upper";
                if (fault=="concurrent" && k==7) c.Concurrent=true;
                if (fault=="age" && k==7) c.Frame.Age=.2f;
                if (fault=="body" && k==7) c.Hips.Parent--;
                var result=a.DecidePhysical(c,mode,owner,mode,Brake.Mode.Apply);
                c.OnPhysicalTrajectory=a.PhysicalTrajectory;
                if (fault!="noCommand" || k!=7) a.Context(c);
                if (fault=="evidenceFault" && k==6 && result==Brake.Issue.Applied) { a.FailPhysicalEvidence();a.Fault(); }
                var next=Clock.Next(f,k==7 ? .014f : k==8 ? .019f : 1f/60f);
                if (fault=="tilted" && k==7) { next.Source=f.Source;next.Step.SourceSequence=f.Source.Sequence; }
                var solve=Solve(f,gaps[k],gaps[k+1]);
                if ((fault=="ground" && k==7) || (fault=="groundAtGate" && k==last-1)) solve.GroundY=0f;
                bool peer=fault!="noPeer" || k!=7;
                if (fault=="badPeerStamp" && k==7)
                {
                    var foreign=next;foreign.Source.Time+=.004f;RightPeer(a,foreign,c,0f);peer=false;
                }
                if (peerFirst && peer) RightPeer(a,next,c,0f);
                a.Settle(next,c.Lower,next.Floor,true,solve,new Audit.Points { Known=fault!="joints" || k!=7,Knee=c.Knee,Hip=c.Hip });
                if (gate && k==last-1) a.Gate(next,c.Lower);
                if (!peerFirst && peer) RightPeer(a,next,c,0f);
                f=next;
            }
            a.Seal();var report=SeqReport(a);
            Check.That(report==SeqReport(a),"repeated reports may not reapply commands or advance a replay");
            return (report,owner);
        }

        private static void SequenceDynamics()
        {
            var (s,owner)=SequenceRun();
            var rows=SeqRows(s,SeqStep);var window=SeqRows(s,SeqWindow).Single();
            Check.That(rows.Length==5 && SeqField(window,"solves-replayed")=="5|5" && owner.Published>=2,"complete synthetic feedback trajectory");
            float dy=0f,du=0f,vl=0f,vu=0f;
            bool actual=false,ordinary=false;
            for (int h=0;h<rows.Length;h++)
            {
                var row=rows[h];var a=SeqField(row,"normalA-nativeOrdinary-nativeNet-candidateOrdinary-candidateNet").Split('|').Select(F).ToArray();
                float dt=h==3 ? .014f : h==4 ? .019f : 1f/60f;
                Check.Near(a[2],a[0]-(7f/11f)*(400f*(dy-du)+40f*(vl-vu)),.0001f,"same-state two-mass support-normal PD");
                float diff=a[3]-a[1];
                vl=(vl+diff*dt)*(1f-.25f*dt);vu=(vu-diff*(4f/7f)*dt)*(1f-.35f*dt);
                dy+=vl*dt;du+=vu*dt;
                var gap=SeqField(row,"ankleMm-native-candidate").Split('|').Select(F).ToArray();
                var joints=SeqField(row,"candidateKnee-hip-nativeRightAnkleMm").Split('|').Select(F).ToArray();
                Check.Near(gap[1],gap[0]+dy*1000f,.0001f,"subtract only the actual final receipt");
                Check.Near(joints[0],MathF.Abs(-.012f+dy-du)*1000,.0001f,"lower-minus-upper endpoint");
                Check.Near(joints[1],MathF.Abs(.003f+du)*1000,.0001f,"upper reaction endpoint");
                if (SeqField(row,"nativePhase-issue")=="Brake|Applied") actual=true;
                if (SeqField(row,"candidatePhase-choice-reserve-amended").StartsWith("Ordinary|") && a[2]>0f) ordinary=true;
            }
            Check.That(actual && ordinary && SeqField(window,"gateResult")!="Incomplete","compare through the first ordinary upward command");
            var refused=SequenceRun("nativeRefusal").Report;
            Check.That(refused.Contains("nativePhase-issue=Brake|Rejected/nativeChoice=SpeedLimit") && SeqRows(refused,SeqStep).Length>1,
                "an explicit speed-budget refusal has a known, unamended native pair");
        }
        private static void TiltedSequence()
        {
            var outer=SeqRows(SequenceRun("overAtGate").Report,SeqWindow).Single();
            Check.That(SeqField(outer,"gateResult")=="OverLimit" && SeqField(outer,"firstOver-nativePositiveOrdinary-candidatePositiveOrdinary").StartsWith("110|"),"known failure of the candidate at the measured gate");
            var inner=SeqRows(SequenceRun("inside",physical:false).Report,SeqWindow).Single();
            Check.That(SeqField(inner,"gateResult")=="ConditionallyWithin","same-state counterfactual has its own passing case");
            var tilted=SeqRows(SequenceRun("tilted").Report,SeqStep);
            Check.That(tilted.Length>=3,"a held source and a clipped tangential command remain observable");
            var n=new Vector3(-.2f,.98f,0).normalized;
            var original=new Vector3(58f,18f,8f);var clipped=Vector3.ClampMagnitude(original,60f);
            float axis=Vector3.Dot(clipped,n),dt=1f/60f;
            var first=SeqField(tilted[0],"normalA-nativeOrdinary-nativeNet-candidateOrdinary-candidateNet").Split('|').Select(F).ToArray();
            Check.Near(first[0],axis,.00002f,"native sphere-clipped acceleration");
            float downward=(axis-first[3])/n.y;
            var lv=-Vector3.up*(downward*dt*(1f-.25f*dt));
            var uv=n*(downward*n.y*4f/7f*dt*(1f-.35f*dt));
            var pd=-(lv-uv)*(dt*400f+40f);
            var delta=pd-n*Vector3.Dot(pd,n)*(4f/11f);
            float expected=Vector3.Dot(Vector3.ClampMagnitude(original+delta,60f),n);
            var next=SeqField(tilted[1],"normalA-nativeOrdinary-nativeNet-candidateOrdinary-candidateNet").Split('|').Select(F).ToArray();
            Check.Near(next[2],expected,.0001f,"tangential and reduced-mass normal responses re-enter the original sphere clamp");
        }
        private static void SequenceHoles()
        {
            foreach (var (fault,reason) in new[]{("upperFault","NativePairUnknown"),("concurrent","NativeConcurrent"),
                ("age","NativeClock"),("velocity","NativeKneeFeedback"),("body","ClockOrOwner"),("ground","Ground"),("groundAtGate","Ground"),("joints","JointEndpoint"),
                ("noPeer","PeerMissingOrLoaded"),("badPeerStamp","PeerMissingOrLoaded"),("noCommand","MissingCommand")})
            {
                var window=SeqRows(SequenceRun(fault).Report,SeqWindow).Single();
                Check.That(SeqField(window,"cut")==reason && SeqField(window,"gateResult")==(fault=="ground" ? "NoNativeGate" : "Incomplete"),fault+" "+window);
            }
            var stopped=SeqRows(SequenceRun("evidenceFault").Report,SeqWindow).Single();
            Check.That(SeqField(stopped,"closure")=="Fault" && SeqField(stopped,"gateResult")=="NoNativeGate","an evidence fault closes the original window");
        }
        private static void SequencePeerOrder()
        {
            var first=SequenceRun();var last=SequenceRun(peerFirst:false);
            Check.That(first.Owner.Published==last.Owner.Published && first.Owner.Published>=2,"same physical normal-limit eligibility in both visit orders");
            foreach (string tag in new[]{SeqStep,SeqWindow,"LEFT_LOADED_BRAKE_V042030/","LEFT_KNEE_UPWARD_LIMIT_V042040/",
                "LEFT_KNEE_UPWARD_RECOVERY_V042040/","LEFT_KNEE_RESERVE_V042050/"})
                Check.That(SeqRows(first.Report,tag).Length>0 && SeqRows(first.Report,tag).SequenceEqual(SeqRows(last.Report,tag)),"identical joined endpoint "+tag);
            Check.That(!last.Report.Contains("/nativeGates-through-within=1|0|"),"right peer after left gate remains linkable to its final solve");
        }
        private static void SequenceCap()
        {
            var s=SequenceRun(gate:false,physical:false);
            var window=SeqRows(s.Report,SeqWindow).Single();
            Check.That(SeqField(window,"closure")=="Horizon" && SeqField(window,"solves-replayed").StartsWith("8|") &&
                SeqField(window,"gateResult")=="NoNativeGate" && s.Owner.Checks==0 && s.Owner.Published==0,"observer cannot obtain the force owner");
        }
    }
}
