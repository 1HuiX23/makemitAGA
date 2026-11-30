using System;
using System.IO;
using System.Linq;
using System.Text;
using MakemitAGA.ActiveRagdollLab.Physics;
using UnityEngine;
using Trace = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace;
using Replay = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseHeightReplay;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;

namespace ARL.Contracts
{
    internal static partial class FootTransitionContracts
    {
        internal static void RunReleaseHeight()
        {
            ReleaseBoundaryTests();
            Check.Run("218 archived 216 and 217 consecutive PREs separate a target floor from its normal velocity", HeightArchives);
            Check.Run("218 same-session ordinary controls, missing PREs and an observed swing preserve their bounds", HeightControls);
            Check.Run("218 different physics dt, repeated rendering and return to the ordinary command use causal derivatives", HeightClocks);
            Check.Run("218 missing current command, amendments, vector budgets and hard gaps fail closed", HeightLaws);
            Check.Run("218 normal constraints on activation and exact first strong geometry", HeightScope);
            Check.Run("218 native bilateral PRE and sealed signed load, no synthetic contact or timeout trial", HeightIntegration);
            Check.Run("218 short timesteps keep clean controls and preserve a bounded final decision",HeightDetailCoverage);
            Check.Run("218 a conditional state delta reproduces two independently integrated shoe trajectories", HeightDynamics);
        }

        private static LandingFootTraction.Input ShoeLaw(int local,float nativeY=0f)
        {
            var raw=new Vector3(2f,nativeY,1f);
            return new LandingFootTraction.Input { Applied=raw,Drag=.25f,Tether=new RightAnkleLandingSequence.Tether {
                Raw=raw,IssuedLocal=local,VerticalTerms=Vector3.up*nativeY,BaselineAppliedY=nativeY,
                BaseCap=60f,SelectedCap=60f,HardGap=.030f,Kp=400f,Kd=40f } };
        }
        private static Trace.Tick HeightTick(int n,float goalMm,float actualMm,float gapMm,bool strong=false)
        {
            var t=OnPlane(Inactive(n));
            t.RightReference=Trace.Reference.Entry; t.SourceMin=0f; t.ControlMin=goalMm*.001f;
            t.BoxMin=t.RightEntryMin=actualMm*.001f; t.Gait=GaitReceipt(strong);
            t.Foot=Vector3.up*(gapMm*.001f); t.Lower=Vector3.zero;
            t.ReleasedShoeCommand=ShoeLaw(n);return t;
        }
        private static string[][] Data(string name)
        {
            using var r=new StreamReader(typeof(FootTransitionContracts).Assembly.GetManifestResourceStream("ARL.Contracts."+name));
            return r.ReadToEnd().Split('\n',StringSplitOptions.RemoveEmptyEntries).Skip(2).Select(l=>l.TrimEnd('\r').Split('\t')).ToArray();
        }
        private static Trace.Tick Saved(string[] r)
        {
            // A gap magnitude alone does not give its sign. Align the sample vertically upwards for
            // a conservative upper bound while the candidate offset is positive. Forces are controlled inputs.
            var t=HeightTick(int.Parse(r[2]),Num(r[9]),Num(r[10]),Num(r[12]),bool.Parse(r[6]));
            t.Step.Sequence=int.Parse(r[3]); t.Source.Clock.Sequence=t.Step.SourceSequence=int.Parse(r[4]);
            t.Phase=Enum.Parse<Phase>(r[5]); t.Inside=bool.Parse(r[7]); t.QualifiedIdentity=bool.Parse(r[8]);
            t.Miss=r[13]=="FirstMiss"; t.Active=t.Ordinary=r[13]=="Ordinary"; return t;
        }

        private static void HeightArchives()
        {
            var all=Data("RightReleaseHeight216217");
            foreach (int start in new[]{2697,2935})
            {
                int origin=start==2697 ? 2693 : 2931;
                var replay=new Replay();
                foreach (var r in all.Where(s=>int.Parse(s[1])==origin && int.Parse(s[2])>=start)) replay.Observe(Saved(r),true);
                bool recent=origin==2693;
                Check.Near(replay.Half.EventMin*1000,recent?-.168f:-1.446f,.004f,"half speed at the historical first strong");
                Check.That(replay.Position.Cut==null && replay.Both.Cut==null &&
                    replay.Both.FirstCommand==(recent?2698:2937),"continuous fragment starts before its first correction");
                Check.Near(replay.Position.EventMin*1000,recent?-1.081f:-2.190f,.003f,"position-only terminal minimum");
                Check.Near(replay.Both.EventMin*1000,recent?.745f:-.702f,.003f,"position plus velocity terminal minimum");
                Check.That(replay.Both.FirstBelow==0 && replay.Position.FirstBelow==(recent?0:2940),"first geometric crossing stays independent of the decision");
                Check.That(replay.Both.NewGapOver5==(recent?4:2) && replay.Position.NewGapOver5==0,
                    "worst-case signed orientation can exceed 5 mm before decision");
                Check.That(replay.Both.EventGap<.005f && replay.Position.EventGap<.005f,"terminal upper bound remains within the comparison gap");
            }
            // Isolate the one known solve in the second 217 miss. Its preceding target velocity was not logged.
            var partial=all.Where(s=>s[1]=="3292").Select(Saved).ToArray();
            var p=partial.Single(t=>t.Local==3300); var end=partial.Single(t=>t.Local==3301);
            var state=default(Replay.State);
            Check.That(Replay.Advance(p.ReleasedShoeCommand,p.Local,p.Step.Dt,-p.ControlMin,0,ref state,out _)==null,"single known PRE");
            Check.Near((end.BoxMin+state.Height)*1000,-2.148f,.003f,"last-solve position change alone starts from zero");
            var missing=new Replay(); foreach (var t in partial) missing.Observe(t,true);
            Check.That(missing.Both.Cut=="Clock" && float.IsNaN(missing.Both.EventMin),"missing intermediate PREs cannot be synthesized");
        }

        private static void HeightControls()
        {
            var rows=Data("RightSupportInterval213");
            foreach (string origin in new[]{"3513","4306"})
            {
                var replay=new Replay();
                foreach(var r in rows.Where(s=>s[0]==origin && int.Parse(s[1])>=int.Parse(origin)))
                {
                    var t=HeightTick(int.Parse(r[1]),Num(r[10]),Num(r[11]),Num(r[12]),r[4]=="1");
                    float signedY=Num(r[17])*.001f, norm=t.Foot.magnitude;
                    t.Foot=new Vector3(MathF.Sqrt(MathF.Max(0,norm*norm-signedY*signedY)),signedY,0f);
                    t.Gait=new FootGaitEvidence(5,true,42,Num(r[15])*.001f,Vector3.up,Num(r[14]),Num(r[13]));
                    t.Miss=r[16]=="FirstMiss"; t.Ordinary=t.Active=r[16]=="Ordinary";
                    replay.Observe(t,true);
                }
                if(origin=="3513") Check.That(replay.Both.FirstCommand==0 && replay.Both.EventGap>0f &&
                    Math.Abs(replay.Both.EventMin-.00007553f)<1e-7f,"3513 to 3529 ordinary remains on its native trajectory");
                else
                {
                    Check.Near(replay.Half.EventMin*1000,-1.5716f,.003f,"4318 half speed");
                    Check.Near(replay.Position.EventMin*1000,-2.212f,.003f,"4318 position only");
                    Check.Near(replay.Both.EventMin*1000,-.931f,.003f,"4318 with velocity");
                    Check.Near(replay.Both.EventGap*1000,2.150f,.004f,"signed native gap and full norm, not an upper bound");
                    Check.That(replay.Both.NewGapOver5==0,"no new gap above 5 mm in the signed 213 run");
                }
            }
            var newer=Data("RightReleaseHeight216217");
            foreach (string origin in new[]{"4885","4263"})
            {
                var replay=new Replay();
                foreach(var r in newer.Where(s=>s[1]==origin)) replay.Observe(Saved(r),true);
                Check.That(replay.Both.Cut=="Clock" && float.IsNaN(replay.Both.EventMin),"only two or four landmarks, no continuous trial "+origin);
            }
        }

        private static void HeightClocks()
        {
            var r=new Replay();var t=HeightTick(10,1,0,1);
            t.Step.Dt=.02f;r.Observe(t,true);
            var first=HeightTick(11,-1,0,1);
            first.Step.Dt=.01f;first.Fresh=false;first.Source.Clock=t.Source.Clock;
            first.Step.SourceSequence=first.Source.Clock.Sequence;r.Observe(first,true);
            // Target slope uses the previous 20 ms solve. Its command advances over the current 10 ms.
            float refA=400f*.001f+40f*.001f/.02f;
            Check.Near(r.Both.Body.Height,refA*.01f*.01f*(1-.25f*.01f),1e-8f,"time-aligned derivative");
            var prev=r.Both.Body;
            var next=HeightTick(12,-3,0,1,true);next.Step.Dt=.01f;r.Observe(next,true);
            Replay.Advance(next.ReleasedShoeCommand,12,.01f,0,0,ref prev,out _);
            Check.Near(r.Both.Body.Velocity,prev.Velocity,1e-7f,"normal return has no artificial downward velocity impulse");
            Check.Near(r.Both.StrongMin,refA*.01f*.01f*(1-.25f*.01f),1e-8f,"strong PRE has no credit for its own command");
            var late=HeightTick(13,-2,0,1);r.Observe(late,true);
            Check.That(r.Both.Cut=="LeftStrongBeforeDecision","no second synthetic episode");
            var returning=new Replay();returning.Observe(HeightTick(1,0,0,2),true);
            returning.Observe(HeightTick(2,-1,0,2),true);
            var b=returning.Both.Body;
            var raised=HeightTick(3,.5f,0,2);
            returning.Observe(raised,true);
            Replay.Advance(raised.ReleasedShoeCommand,3,raised.Step.Dt,0f,-.001f/raised.Step.Dt,ref b,out _);
            Check.Near(returning.Both.Body.Velocity,b.Velocity,1e-7f,"signed slope on a rising goal while still weak");
        }

        private static void HeightLaws()
        {
            foreach(string kind in new[]{"stamp","terms","owner","nativeClamp","budget","dt","nan"})
            {
                var input=ShoeLaw(6,3f);
                float target=.001f,speed=0f,dt=1f/60f;
                switch(kind)
                {
                    case "stamp":input.Tether.IssuedLocal=5;break;
                    case "terms":input.Tether.VerticalTerms.y+=1f;break;
                    case "owner":input.Tether.BaselineAppliedY=1f;break;
                    case "nativeClamp":input.Tether.Raw=new Vector3(0,62f,0);input.Tether.VerticalTerms.y=62f;
                        input.Applied=new Vector3(0,60f,0);input.Tether.BaselineAppliedY=60f;break;
                    case "budget":input.Applied=input.Tether.Raw=new Vector3(59.8f,3f,0);speed=.1f;break;
                    case "dt":dt=0f;break;
                    case "nan":target=float.NaN;break;
                }
                var state=default(Replay.State);
                string reason=Replay.Advance(input,6,dt,target,speed,ref state,out var delta);
                Check.That(reason!=null && float.IsNaN(delta) && state.Height==0f && state.Velocity==0f,"denied command leaves lane untouched "+kind);
            }
            var lane=new Replay.Lane(Replay.Policy.Position);
            lane.Endpoint(0,Vector3.right*.030f,1,true,true,out _,out _);
            Check.That(lane.Cut=="HardAnkleGap" && float.IsNaN(lane.EventMin),"independent 30 mm hard boundary");
            lane=new Replay.Lane(Replay.Policy.Position);lane.Body=new Replay.State { Height=.002f };
            lane.Endpoint(0,new Vector3(.004f,.002f,0),2,true,true,out _,out _);
            Check.That(lane.NewGapOver5==1 && lane.EventGap>.005f,"new 3D gap violation is reported even if clearance improves");
        }

        private static void HeightScope()
        {
            foreach(string status in new[]{"BelowAtOrigin","StartGeometry","SourceCoverageOrExcursion","LeftStance","SwingEvidence","MissingFloorGeometry","Clock","Precontact"})
            {
                var replay=new Replay();var t=HeightTick(2,1,0,1);var next=HeightTick(3,-1,-1,2);
                if (status=="BelowAtOrigin")t.ControlMin=-.001f;
                if (status=="StartGeometry")next.RightEntryMin=-.00201f;
                if (status=="LeftStance")next.Phase=Phase.Swing;
                if (status=="SwingEvidence")next.Gait=new FootGaitEvidence(5,true,42,0f,Vector3.up,0f,.70f);
                if (status=="MissingFloorGeometry")next.QualifiedIdentity=false;
                if (status=="Clock")next.Age=.101f;
                if (status=="Precontact")next.Precontact=true;
                replay.Observe(t,true);replay.Observe(next,status!="SourceCoverageOrExcursion");
                Check.That(replay.Both.Cut==status && replay.Position.FirstCommand==0,"scope "+status);
            }
            var same=new Replay();same.Observe(HeightTick(1,0,-2,5),true);
            var last=HeightTick(2,0,-2,5,true);last.Miss=true;same.Observe(last,true);
            same.Observe(HeightTick(3,-4,-5,8,true),true);
            Check.That(!same.Active && same.Both.Cut==null && same.Both.NewGapOver5==0,"a terminal sample cannot be amended");
            Check.That(same.Both.FirstCommand==0 && same.Both.FirstBelow==0 && same.Both.EventGap<=.005001f,"inclusive ordinary depth and zero shift");
        }

        private static void HeightIntegration()
        {
            var trace=new Trace();var formal=new RightFormalLoadAudit();
            for(int i=1;i<=3;i++) RenderAt(trace,i,i*.01f,.002f);
            for(int n=1;n<=6;n++)
            {
                RenderAt(trace,n+3,(n+3)*.01f,.002f);
                var t=OnPlane(n==1 ? Receipt(1,1,4) : n==2 ? Released(2) : Inactive(n));
                t.Source=trace.Source(1).Current; t.Step.SourceSequence=t.Source.Clock.Sequence;
                t.RightReference=Trace.Reference.Entry; t.SourceMin=0; t.ControlMin=n<=2 ? .001f : -.002f;
                t.BoxMin=t.RightEntryMin=n<5 ? .0001f : -.0023f;t.Foot=t.Lower;
                t.Gait=GaitReceipt(n==1 || n>=5);t.ReleasedShoeCommand=ShoeLaw(n);t.Miss=n==5;
                var entry=Ledger(t);
                formal.Pre(entry,n==1?RightFormalLoadAudit.Start.Ordinary:RightFormalLoadAudit.Start.None);
                if(n==1) formal.Callback(entry.Frame,42,false,"STAY",3f);
                SendPair(trace,t);
            }
            formal.Seal();trace.Seal();string text=trace.Summary(formal);
            var windows=Records(text,"RIGHT_RELEASE_HEIGHT_WINDOW_V042180");
            Check.That(windows.Length==3 && windows.All(s=>Val(s,"end-cut-cutLocal")=="FirstMiss|None|0"),"all three shadow lanes are connected to an actual native first miss");
            Check.That(text.Contains("/priorFormal=CLOSED_LOADED_IMPULSE") && text.Contains("/nativeSpring-damper-transportY="),"exact native load and current controller receipt");
            var nativeReport=new StringBuilder();formal.Append(nativeReport);
            Check.That(Records(nativeReport.ToString(),"RIGHT_FORMAL_LOAD_WINDOW_V041920").Length==1,"no additional native load created");
            var t2=new Trace(); var pre=OnPlane(Inactive(2));pre.Precontact=true;
            SendPair(t2,pre);var close=OnPlane(Inactive(3));close.RightTimeoutOrigin=2;SendPair(t2,close);
            string timeout=OneWindow(t2);
            Check.That(Val(timeout,"origin")=="PrecontactTimeout" && !t2.Summary().Contains("RIGHT_RELEASE_HEIGHT_WINDOW_V042180"),"timeout-only windows excluded from the height policy");
        }

        private static void HeightDetailCoverage()
        {
            var replay=new Replay();
            for(int i=1;i<=40;i++)
            {
                var t=HeightTick(i,1f,1f,1f,i==40);
                t.Step.Dt=.01f;t.Active=t.Ordinary=i==40;
                replay.Observe(t,true);
            }
            var b=new StringBuilder();replay.Append(b,1,"Ordinary","CLOSED_LOADED_IMPULSE");
            var rows=Records(b.ToString(),"RIGHT_RELEASE_HEIGHT_STEP_V042180");
            Check.That(rows.Length==32 && Val(rows[0],"origin-local-shared-source")=="1|1|1|1" &&
                Val(rows[30],"origin-local-shared-source")=="1|31|31|31" &&
                Val(rows[31],"origin-local-shared-source")=="1|40|40|40","bounded history retains the actual decision");
            Check.That(b.ToString().Contains("/origin-rows-omitted=1|32|8") && replay.Both.FirstCommand==0 &&
                replay.Both.EventGap>0,"a clean normal control was read on each PRE");
        }

        private static void HeightDynamics()
        {
            var random=new Random(218);
            float yn=0,vn=0,yc=0,vc=0;var delta=default(Replay.State);
            for(int n=1;n<=120;n++)
            {
                float dt=n%3==0?.012f:.018f, baseA=(float)random.NextDouble()*5f-2.5f;
                float s=(float)random.NextDouble()*.001f,vs=(float)random.NextDouble()*.035f;
                var c=ShoeLaw(n,baseA);
                Check.That(Replay.Advance(c,n,dt,s,vs,ref delta,out _) == null,"within original vector budget");
                float other=2.5f*MathF.Sin(n);
                var ac=baseA+400f*(s-(yc-yn))+40f*(vs-(vc-vn));
                float d=1f-.25f*dt;vn=(vn+(baseA+other)*dt)*d;vc=(vc+(ac+other)*dt)*d;
                yn+=vn*dt;yc+=vc*dt;
                Check.Near(delta.Height,yc-yn,2e-6f,"offset agrees with full native/alternative integration");
                Check.Near(delta.Velocity,vc-vn,1e-5f,"velocity agrees with separate integration");
            }
        }
    }
}
