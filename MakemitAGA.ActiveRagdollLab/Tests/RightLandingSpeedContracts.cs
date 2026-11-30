using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Physics;
using Trace = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace;
using Speed = MakemitAGA.ActiveRagdollLab.Physics.RightLandingSpeedReplay;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;

namespace ARL.Contracts
{
    internal static partial class FootTransitionContracts
    {
        internal static void RunLandingSpeed()
        {
            Check.Run("238 archived three missed right steady bouts, last-solve bounds and earlier bounded brakes",SpeedMisses237);
            Check.Run("238 four archived signed ordinary controls and their precontact-owned approach",SpeedControls237);
            Check.Run("238 signed impulse response bounds the entire range of partial brakes on 4471 and 4472",SpeedPartialBound237);
            Check.Run("238 ordinary admission followed by two distinct free load solves and prospective counterexamples",SpeedPositive);
            Check.Run("238 bounded three-axis request and ordinary feedback on the changed COM state",SpeedBudget);
            Check.Run("238 evidence capacity, stable repeated STOP reads and allocation-free fixed-step sampling",SpeedCapacity);
            Check.Run("238 exact native owner, sealed ledger, clock/shape boundaries and bounded history",SpeedOwnership);
        }
        private const string SpeedTag="RIGHT_LANDING_SPEED_";
        private static string[] SpeedRows(string report,string kind) => Records(report,SpeedTag+kind+"_V042380");
        private static string SpeedReport(Speed audit,RightFormalLoadAudit ledger=null)
        { var b=new StringBuilder();audit.Append(b,ledger);return b.ToString(); }

        private static Dictionary<int,Trace.Tick> SpeedTicks(string[][] data,int origin)
        {
            var ticks=ReadApproach224(data,origin);
            foreach (var n in ticks.Keys.ToArray())
            {
                var t=ticks[n]; var f=t.IssuedShoe;
                var s=data.Single(r=>r[0]=="Step" && r[1]==origin.ToString() && r[2]==n.ToString())[3];
                if (t.Miss) t.EventFloor=t.Floor;
                if (f!=null)
                {
                    var b=f.Pose.Box; t.Coordination.Lower=f.Lower; t.Coordination.Up=f.Up;
                    t.Coordination.Rotation=b.FootR; t.Coordination.Angular=f.Pose.W;
                    t.Velocity=f.Pose.Velocity+Vector3.Cross(f.Pose.W,t.Foot-f.Pose.Com);
                    Check.That(Parts225(s,"free-miss-depthLatch")[0]=="True","only an actual free shoe receives a raw tether");
                }
                var joint=data.SingleOrDefault(r=>r[0]=="Joint" && r[1]==origin.ToString() && r[2]==n.ToString());
                if (joint!=null)
                {
                    var j=joint[3]; var ids=Parts225(j,"epoch-shared-local-source").Select(int.Parse).ToArray();
                    var bodies=Parts225(j,"root-body-lower-floor").Select(int.Parse).ToArray();
                    Check.That(ids.SequenceEqual(new[]{t.Step.Epoch,t.Step.Sequence,n,t.Source.Clock.Sequence}) &&
                        bodies[0]==t.Source.Root && bodies[1]==t.Body && bodies[3]==t.Floor && (f==null || f.Lower==bodies[2]),"same clock and chain "+n);
                    t.Coordination.Lower=bodies[2];
                    var joints=Parts225(j,"upper-parent-kneeDeltaM-hipGapM");
                    if (joints.Length==4)
                    {
                        t.Coordination.Joints=true;t.Coordination.Upper=int.Parse(joints[0]);t.Coordination.Parent=int.Parse(joints[1]);
                        t.Coordination.KneeDelta=BudgetV(joints[2]);t.Coordination.HipGap=Num(joints[3]);
                    }
                }
                ticks[n]=t;
            }
            return ticks;
        }

        private static void SpeedMisses237()
        {
            var data=Data("RightLandingSpeed237");
            foreach (var c in new[]{(4398,4411,4412,4414),(4463,4473,4476,4478),(6186,6197,6200,6202)})
            {
                var ticks=SpeedTicks(data,c.Item1);
                var audit=new Speed(); Trace.Tick prev=default;
                foreach (var t in ticks.OrderBy(x=>x.Key).Select(x=>x.Value)) { audit.Observe(prev,t);prev=t; }
                audit.Cut("ExcerptEnd");var report=SpeedReport(audit);
                var key="DepthLatch|"+c.Item2+"|";
                var seeds=SpeedRows(report,"SEED").Where(s=>Val(s,"kind-at-offset").StartsWith(key)).ToArray();
                Check.That(seeds.Length==3 && Val(seeds[2],"local")== (c.Item2-1).ToString(),"three lookbacks end before the actual depth latch");
                var bound=Values(Val(seeds[2],"nativeNext-freeStopUpperMm"));
                Check.That(bound[0]<bound[1] && bound[1]<-2f && ticks[c.Item3].Miss,"even full vertical cancellation is too late on the last PRE");
                Console.WriteLine("  237 B native depth "+c.Item2+" last PRE issued/stop-upper mm "+bound[0]+"/"+bound[1]);
                foreach(var s in seeds) Console.WriteLine("  237 B speed seed "+Val(s,"local")+" "+Val(s,"gate"));
                var lanes=SpeedRows(report,"LANE").Where(s=>Val(s,"kind-at-seed-mode-pulses").StartsWith(key)).ToArray();
                foreach(var l in lanes)
                {
                    Console.WriteLine("  237 B speed lane "+Val(l,"kind-at-seed-mode-pulses")+" "+Val(l,"end-local")+" "+
                        Val(l,"h1Min-gap-h2Min-gapMm")+" "+Val(l,"depth-entry-load1-load2")+" "+Val(l,"loadH1-gate-min-pred-gapMm")+" "+Val(l,"loadH2-gate-min-pred-gapMm")+" "+Val(l,"peakAnkle-knee-hip-shinForecastErrorMm"));
                    Check.That(Values(Val(l,"peakCommandMps2-budgetFraction"))[1]<=1.000002f,"one common 3D command budget");
                }
                float expected=c.Item2==4411?-8.03330f:c.Item2==4473?-2.44151f:-3.95498f;
                Check.Near(bound[1],expected,.0003f,"independent last-solve bound "+c.Item2);
                Check.That(lanes.All(l=>!Val(l,"end-local").StartsWith("TwoFreeLoadGeometrySteps|")),"none of the archived target lanes meets both load steps");
                if(c.Item2==4473)
                {
                    var twice=lanes.Single(l=>Val(l,"kind-at-seed-mode-pulses").EndsWith("|4471|Down|2"));
                    Check.That(Val(twice,"depth-entry-load1-load2")=="0|4476|0|0" && Val(twice,"end-local")=="IncompleteLoadGeometry|4478",
                        "ordinary entry changes at 4476 but both subsequent load samples are measured");
                    var h1=Parts225(twice,"loadH1-gate-min-pred-gapMm");var h2=Parts225(twice,"loadH2-gate-min-pred-gapMm");
                    Check.That(h1[0]=="CurrentHeight" && h2[0]=="CurrentHeight","each following PRE exceeds the load height");
                    Check.Near(Num(h1[1]),3.47277f,.001f,"4477 current clearance");Check.Near(Num(h1[2]),6.61791f,.003f,"4477 corner prediction");
                    Check.Near(Num(h2[1]),2.69401f,.001f,"4478 current clearance");Check.Near(Num(h2[2]),1.91501f,.003f,"4478 corner prediction");
                    var both=lanes.Single(l=>Val(l,"kind-at-seed-mode-pulses").EndsWith("|4471|DownAndPlanar|2"));
                    Check.That(Val(both,"end-local")=="ForecastAnkleGap|4472","horizontal slowing conflicts with the predicted three-dimensional ankle separation");
                }
                if(c.Item2==4411) Check.That(seeds.All(l=>Val(l,"gate")=="SourceOrIdentity"),"unqualified selected five points before the first deep target");
                if(c.Item2==6197) Check.That(Val(seeds[0],"gate")=="MissingJointReceipts" && Val(seeds[1],"gate")=="SeedAnkleGap",
                    "missing older joint data and a measured over-5-mm seed stay distinct");
                var raw=SpeedRows(report,"INPUT");
                Check.That(raw.Select(row=>Val(row,"epoch-shared-local-source")).Distinct().Count()==raw.Length &&
                    raw.Any(row=>Val(row,"free-issued-prepared")=="True|True|False"),"deduplicated raw same-solve inputs survive STOP");
                // Raw geometry becomes available after the missed lifecycle decision. It cannot retroactively clear its depth latch.
                for(int n=c.Item4;n<=c.Item4+1;n++)
                {
                    var t=ticks[n];var f=t.IssuedShoe; var b=f.Pose.Box;
                    float pred=RightShoeLoadFollow.AdmissionPrediction(b,t.Foot,b.FootR,f.Pose.Com,f.Pose.Velocity,f.Pose.W);
                    Check.That(t.RightOpenDepth==c.Item2 && t.Entry.IdentityHeld && t.Entry.Confirmed && !t.Active &&
                        RightShoeLoadFollow.GeometryGate(b,t.Foot,b.FootR,f.Up,t.BoxMin,pred,(t.Foot-t.Lower).magnitude,out _)=="Ready",
                        "two genuinely free PREs in load geometry following native miss "+n);
                }
            }
        }

        private static void SpeedControls237()
        {
            var data=Data("RightLandingSpeed237");
            var all=data.Where(r=>r[0]=="Formal").ToArray();
            var loaded=all.Where(r=>Val(r[3],"outcome")=="CLOSED_LOADED_IMPULSE").ToArray();
            Check.That(all.Length==7 && loaded.Select(r=>int.Parse(r[2])).SequenceEqual(new[]{3611,4348,5401,6136}),"all seven steady ordinary windows and four truly loaded");
            int joined=0;double impulse=0d;
            foreach(var r in loaded)
            {
                int at=int.Parse(r[2]);string entry=r[3];
                var stamp=Parts225(entry,"epoch-shared-origin-source");
                var body=Parts225(entry,"root-body-floor-continuity");
                var native=Parts225(data.Single(d=>d[0]=="ControlWindow" && d[1]==r[1])[3],"epoch-shared-source-root-body-lower-floor");
                Check.That(native[0]==stamp[0] && native[1]==stamp[1] && native[2]==stamp[3] &&
                    native[3]==body[0] && native[4]==body[1] && native[6]==body[2],"same window for physical outcome");
                var closed=Parts225(entry,"seen-closed-incomplete-nonzero-fullScheduled-joined");
                joined+=int.Parse(closed[5]);impulse+=double.Parse(Val(entry,"joinedSignedNs"),System.Globalization.CultureInfo.InvariantCulture);
                var audit=new Speed();Trace.Tick prev=default;
                foreach(var s in data.Where(d=>d[0]=="ControlStep" && d[1]==r[1]))
                {
                    int n=int.Parse(s[2]); var input=data.Single(d=>d[0]=="ControlPoint" && d[1]==r[1] && d[2]==s[2])[3];
                    var clock=Parts225(input,"epoch-shared-local-source").Select(int.Parse).ToArray();
                    var t=FlatCoord(n);t.Step.Epoch=t.Source.Clock.Epoch=clock[0];t.Step.Sequence=clock[1];t.Source.Clock.Sequence=t.Step.SourceSequence=clock[3];
                    t.Source.Root=int.Parse(body[0]);t.Body=int.Parse(body[1]);t.Floor=t.EventFloor=int.Parse(body[2]);t.Coordination.Lower=int.Parse(native[5]);
                    var owner=Parts225(s[3],"owner-phase");t.Precontact=owner[0]=="Precontact";t.Ordinary=t.Active=owner[0]=="Formal";t.Was=false;
                    t.RightPrecontactOrigin=t.Precontact?int.Parse(Parts225(entry,"kind-motion-priorPrecontact")[2]):0;
                    t.Phase=Enum.Parse<Phase>(owner[1]);
                    audit.Observe(prev,t);prev=t;
                }
                var report=SpeedReport(audit);
                var seeds=SpeedRows(report,"SEED");
                Check.That(seeds.Length==3 && seeds.Skip(1).All(s=>Val(s,"gate")=="Precontact") &&
                    !SpeedRows(report,"LANE").Any(),"direct handoff remains a physical boundary at "+at);
                int preview=int.Parse(Parts225(entry,"kind-motion-priorPrecontact")[2]);
                var ownerStart=data.Single(d=>d[0]=="Step" && d[2]==preview.ToString());
                foreach(var pre in data.Where(d=>d[0]=="Step" && d[1]==ownerStart[1] && int.Parse(d[2])<preview))
                    Check.That(Parts225(pre[3],"motion-phase-strong-swing")[0]!="STEADY" ||
                        Parts225(pre[3],"hits-surface-five-qualified-centerMm-spreadMm")[3]=="False",
                        "four actual PREs before the successful preview have no eligible steady surface");
            }
            Check.That(joined==13 && Math.Abs(impulse-76.42189736)<.000002,"four real windows retain their signed ground impulse");
        }

        private static void SpeedPartialBound237()
        {
            var ticks=SpeedTicks(Data("RightLandingSpeed237"),4463);
            foreach(int n in new[]{4471,4472})
            {
                float y=0f,v=0f;
                for(int j=n;j<4477;j++)
                {
                    var f=ticks[j].IssuedShoe;float dt=f.Pose.Box.Dt;
                    var law=f.Motion.Tether;
                    // Response to one additional upward m/s² on the chosen pulse.
                    v=(v+dt*((j==n?1f:0f)-law.Kp*y-law.Kd*v))*(1f-f.Motion.LinearDrag*dt);
                    y+=v*dt;
                }
                Check.Near(y*1000f,n==4471?.194208f:.235017f,.00002f,"contribution to 4477 clearance");
                Check.That(y>0f && ticks[4477].BoxMin>StanceLoadAdmission.MaxGapMeters &&
                    Enumerable.Range(4473,3).All(j=>!ticks[j].Entry.Confirmed) && ticks[4476].Entry.Confirmed,
                    "every nonnegative partial braking allocation still exceeds +2 mm on the first possible post-entry PRE");
            }
        }

        private static void SpeedPositive()
        {
            var audit=new Speed();Trace.Tick prev=default;
            const float dt=1f/60f;
            float y=-.0009f,vy=-.025f;
            for(int n=10;n<=19;n++)
            {
                var t=FlatCoord(n);
                t.Step.Dt=dt;t.Phase=n<=12?Phase.Swing:n<=15?Phase.Approach:Phase.Stance;
                t.Foot=t.Lower=Vector3.up*(.03f+y);t.BoxMin=y;
                t.DescentShoe=new RightReleaseDescent.ShoeReading(91,-.03f,.3f,true);
                t.Velocity=Vector3.up*vy;
                t.RightIdentity=FootGroundIdentityReading.Read(5,true,t.Floor,false,1f,y,0f);
                t.Gait=new FootGaitEvidence(5,true,t.Floor,MathF.Abs(y),Vector3.up,0f,0f);
                if(n>=13) t.Entry=new OrdinaryFootEntry.Sample { Local=n, Floor=t.Floor, NativeSole=y, NativeInside=true, LegacyReady=true,
                    IdentityHeld=n>=16, Confirmed=n>=16 };
                float nextV=n<=12?-.025f:n<=15?.014f:0f;
                var a=Vector3.up*((nextV-vy)/dt);
                var frame=new RightReleaseIssuedSequence.Receipt();frame.Start(t);
                frame.Up=Vector3.up;frame.Pose=new RightFootLandingForecast.Pose { Box=new RightLandingCoordination.Point(t).Box,
                    Com=t.Foot,Velocity=t.Velocity,Goal=Quaternion.identity };
                frame.Motion=new RightFootLandingForecast.Motion { AppliedLinearA=a,
                    Angular=new RightFootTorqueForecast.BodyMotion { Mass=1f,Inertia=new Vector3(1f,1f,1f),WorldPrincipal=Quaternion.identity,MaxW=18f },
                    Tether=new RightAnkleLandingSequence.Tether { IssuedLocal=n,Raw=a,Kp=400f,Kd=40f,BaseCap=60f,SelectedCap=60f,
                        HardGap=.03f,BaselineAppliedY=a.y } };
                frame.Geometry=true;frame.Predicted=RightFootLandingForecast.ProjectIssued(frame.Pose,frame.Motion,out frame.Issued);
                Check.That(frame.Predicted,"synthetic closed free shoe forecast");t.IssuedShoe=frame;
                if(n==13)t.RightOpenDepth=13;
                audit.Observe(prev,t);prev=t;y+=nextV*dt;vy=nextV;
            }
            audit.Cut("End");var report=SpeedReport(audit);
            var lane=SpeedRows(report,"LANE").Single(row=>Val(row,"kind-at-seed-mode-pulses")=="Signal|11|11|Down|2");
            Check.That(Val(lane,"depth-entry-load1-load2")=="0|16|17|18" && Val(lane,"end-local")=="TwoFreeLoadGeometrySteps|18" &&
                Val(lane,"authority")=="FREE_GEOMETRY_ONLY","later steps cannot be reused as an ordinary entry or real load");
            var native=SpeedRows(report,"LANE").Single(row=>Val(row,"kind-at-seed-mode-pulses")=="Signal|11|11|Native|0");
            Check.That(Val(native,"end-local")=="DepthLatch|13","same original input latches without braking");
            Check.That(SpeedRows(report,"WINDOW").All(row=>Val(row,"actualOutcome-joined-Ns")=="NoNativeOrdinaryAtLandmark|NA|NA"),
                "successful free model does not create a ledger outcome");
        }

        private static void SpeedBudget()
        {
            var ticks=SpeedTicks(Data("RightLandingSpeed237"),4463);
            var r=new Speed.Row(ticks[4471],ticks[4472],new RightLandingCoordination.Point(ticks[4472]),default,true);
            Check.That(r.SeedGate==null,"archived 4472 free PRE can propose a bounded command");
            // Put the predicted shin at the issued ankle to isolate the force sphere in this numerical case.
            r.ForecastGap=default;
            var m=new Speed.Move();var old=r;
            Check.That(Speed.Advance(r,Speed.Brake.Down,true,ref m)==null && m.Fraction>0f &&
                MathF.Abs(r.NativeNextVy+m.DeltaVelocity.y)<1e-5f && m.DeltaPosition.x==0f,"vertical braking stops at zero, keeps XZ");
            m=default;
            Check.That(Speed.Advance(r,Speed.Brake.DownAndPlanar,true,ref m)==null && m.Fraction>0f && m.Fraction<1f &&
                m.Command.magnitude<=r.Law.Cap+.00001f && m.ForecastGap<=StanceLoadAdmission.MaxAnchorMeters+1e-8f,"one fraction protects both balls");
            var pos=m.DeltaPosition;var vel=m.DeltaVelocity;
            var q=r; q.ForecastGap=-pos;
            string result=Speed.Advance(q,Speed.Brake.DownAndPlanar,false,ref m);
            if(result==null) Check.That((m.Command-(q.Law.Tether.Raw-q.Law.Tether.Kp*pos-q.Law.Tether.Kd*vel)).magnitude<1e-5f,"ordinary PD recomputed");
            else Check.That(result=="ForecastAnkleGap" || result=="StateDependentTetherCap","changed state cannot borrow an unsupported cap");
            var control=new Speed.Move { DeltaPosition=Vector3.up*.0001f, DeltaVelocity=Vector3.up*.001f };
            var feedback=r.Law.Tether.Raw-control.DeltaPosition*r.Law.Tether.Kp-control.DeltaVelocity*r.Law.Tether.Kd;
            Check.That(Speed.Advance(r,Speed.Brake.Down,false,ref control)==null && (control.Command-feedback).magnitude<1e-6f,
                "ordinary restoration uses spring and damper on a known changed state");
            Check.That(old.Law.Tether.Raw==r.Law.Tether.Raw && old.V==r.V,"issued inputs immutable");
            m=default;q=r;q.ForecastGap=Vector3.forward*.02f;
            Check.That(Speed.Advance(q,Speed.Brake.Down,true,ref m)=="ForecastAnkleGap" && m.DeltaPosition==Vector3.zero,"no positive allocation outside the ankle sphere");
        }

        private static void SpeedCapacity()
        {
            var audit=new Speed();Trace.Tick prev=default;
            var rows=new Trace.Tick[200];
            for(int n=0;n<rows.Length;n++)
            {
                rows[n]=FlatCoord(n+1);
                if((n&1)==1) rows[n].RightOpenDepth=rows[n].Local;
            }
            foreach(var t in rows) { audit.Observe(prev,t);prev=t; }
            audit.Cut("Stop");
            string report=SpeedReport(audit);
            Check.That(Val(SpeedRows(report,"SUMMARY").Single(),"seenSignal-depth-ordinary")=="0|100|0" &&
                SpeedRows(report,"WINDOW").Length==32 && SpeedReport(audit)==report,"seen versus retained denominator and immutable STOP pass");
            for(int n=0;n<rows.Length;n++)rows[n].RightOpenDepth=0;
            for(int pass=0;pass<2;pass++)
            {
                audit.Cut("Stop");prev=default;
                long before=GC.GetAllocatedBytesForCurrentThread();
                foreach(var t in rows) { audit.Observe(prev,t);prev=t; }
                long allocated=GC.GetAllocatedBytesForCurrentThread()-before;
                Check.That(allocated==0,"fixed history outside event windows does not allocate: "+allocated);
            }
        }

        private static void SpeedOwnership()
        {
            var audit=new Speed();var trace=new Trace();var ledger=new RightFormalLoadAudit();Trace.Tick last=default;
            for(int n=9;n<=18;n++)
            {
                var t=FlatCoord(n);t.Precontact=n==10 || n==11;t.RightPrecontactOrigin=t.Precontact?10:0;
                t.Active=n>=12 && n<18;t.Was=n>12;t.Ordinary=n==12;t.EventFloor=t.Active||t.Precontact?t.Floor:0;
                if(n==12) { t.RightCloseReason=RightFootPrecontact.End.Handoff;t.RightCloseOrigin=10; }
                if(n==18)t.ReleaseReason=StrongExit;
                var step=Ledger(t);ledger.Pre(step,t.Ordinary?RightFormalLoadAudit.Start.Ordinary:RightFormalLoadAudit.Start.None);
                if(n==14) ledger.Callback(step.Frame,t.Floor,false,"STAY",-2.5f);
                audit.Observe(last,t);SendPair(trace,t);last=t;
            }
            audit.Cut("Stop");string field="actualOutcome-joined-Ns";
            Check.That(Val(SpeedRows(SpeedReport(audit,ledger),"WINDOW").Single(),field)=="Unknown|NA|NA","open ledger cannot prove real impulse");
            ledger.Seal();trace.Seal();var window=SpeedRows(SpeedReport(audit,ledger),"WINDOW").Single();
            Check.That(Val(window,field)=="CLOSED_LOADED_IMPULSE|1|-2.5" && Val(window,"pairedPreview")=="10" &&
                SpeedRows(trace.Summary(ledger),"WINDOW").Single()==window,"sealed signed callback and exact preview pairing via normal bilateral submission");
            foreach(string kind in new[]{"clock","root","shape","motion","cut"})
            {
                audit=new Speed();var p=FlatCoord(1);var t=FlatCoord(2);var e=FlatCoord(3);
                audit.Observe(default,p);audit.Observe(p,t);
                if(kind=="clock") e.Step.Sequence++;
                if(kind=="root") e.Source.Root++;
                if(kind=="shape") e.RightPose.Half.x+=.01f;
                if(kind=="motion") { t.Motion="TURN";audit.Observe(p,t); }
                if(kind=="cut") audit.Cut("Stop");
                e.RightOpenDepth=e.Local;audit.Observe(t,e);
                Check.That(SpeedRows(SpeedReport(audit),"SEED").All(s=>Val(s,"gate")=="NoAdjacentHistory"),"no earlier seed across "+kind);
            }
        }
    }
}
