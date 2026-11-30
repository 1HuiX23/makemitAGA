using System;
using System.Linq;
using System.Text;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Physics;
using Trace = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace;
using Seq = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseIssuedSequence;
using Rot = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseShoeRotation;
using F = MakemitAGA.ActiveRagdollLab.Physics.RightFootLandingForecast;
using A = MakemitAGA.ActiveRagdollLab.Physics.RightFootTorqueForecast;
using Old = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseDescent.Forecast;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;

namespace ARL.Contracts
{
    internal static partial class FootTransitionContracts
    {
        internal static void RunIssuedShoeSequence()
        {
            Check.Run("222 archived 221 B verified issued forecasts, five unknown Hold crossings and four signed-load controls",IssuedArchive);
            Check.Run("222 free issued prediction needs no gait, old forecast, target rotation or pair",IssuedCoverage);
            Check.Run("222 first prospective seed and actual free solve at ownership boundary",IssuedSeeds);
            Check.Run("222 full five finite rays use native root up, surface bounds and identity envelope",IssuedProbes);
            Check.Run("222 four cumulative shoe and opposite-shin solves, PD return, native strong receipts",IssuedTrail);
            Check.Run("222 real Spread rejection can be repaired geometrically without manufacturing a native hold",IssuedSpread);
            Check.Run("222 anisotropic principal axes, opposite angular impulse, drag, speed and actuator limits",IssuedPair);
            Check.Run("222 nonzero gyroscopic term, native post-clamp receipt and exhausted torque budget",IssuedGyro);
            Check.Run("222 run cuts, clocks, bodies, missing receipts and baseline mismatch do not bridge",IssuedCuts);
            Check.Run("222 actual loaded controls survive formal convergence, callback order, horizon and censoring",IssuedLedger);
        }

        private static string IssuedReport(Seq q) { var b=new StringBuilder(); q.Append(b,1); return b.ToString(); }
        private static void IssuedArchive()
        {
            var rows=Data("RightIssuedShoe221");
            var archived=rows.Where(r=>r[0]=="Issued").ToArray();
            Check.That(archived.Length==40 && archived.Count(r=>r[8]=="Favorable")==30,"all 221 issued/observed pairs");
            float max=0f;
            foreach (var r in archived)
            {
                Check.That(int.Parse(r[3])==int.Parse(r[2])+1 && Seq.Compare(Num(r[4])*.001f,Num(r[6])*.001f,Num(r[7])*.001f)
                    is Seq.Score.Hit or Seq.Score.Clear or Seq.Score.StartedDeep,"archived prediction uses the real adjacent endpoint");
                max=MathF.Max(max,MathF.Abs(Num(r[6])-Num(r[7])));
                if (r[8]=="Favorable") Check.That(Num(r[9])<RightReleaseDescent.Low*1000f,"native-plus-one-solve candidate is still too low");
            }
            Check.That(max>.00004f && max<.00005f,"archived model error in millimeters");
            var missing=rows.Where(r=>r[0]=="Missing").ToArray();
            Check.That(missing.Select(r=>int.Parse(r[2])).SequenceEqual(new[]{2740,2810,4013,4080,4844}),"all five native holds");
            foreach(var r in missing)
                Check.That(r[5]=="Hold" && r[6]=="NA" && Num(r[8])>=-1.75f &&
                    Seq.Compare(Num(r[4])*.001f,float.NaN,Num(r[7])*.001f)==Seq.Score.MissingCross,"no retrospective issued forecast");
            var controls=rows.Where(r=>r[0]=="Loaded").ToArray();
            Check.That(controls.Select(r=>int.Parse(r[1])).SequenceEqual(new[]{4072,4836,4900,5612}) &&
                controls.Select(r=>int.Parse(r[9])).SequenceEqual(new[]{11,4,392,1148}) &&
                controls.All(r=>r[5]=="Ordinary" && r[8]=="CLOSED_LOADED_IMPULSE" && Num(r[10])>0f),"four real ordinary controls");
            Check.Near(controls.Sum(r=>Num(r[10])),9288.1514f,.005f,"signed normal impulse sum from the four measured windows");
        }

        // Synthetic free-issue receipts. Native COM travel produces the selected next height.
        // Visible quaternions, inertia and angular response are never filled into a historical PRE.
        private static Trace.Tick ShoeTick(int n,float startMm,float nextMm,float angle=6f,float dt=.03333333f,bool strong=false)
        {
            var t=DescentTick(n,startMm,2f);
            t.Step.Dt=dt; t.Step.FixedTime=t.Step.UnscaledTime=n*dt;
            t.Source.Clock.Dt=dt; t.Source.Clock.Time=n*dt;
            t.Gait=GaitReceipt(strong); t.RightPose.Center=Vector3.zero; t.RightPose.Half=new Vector3(.04f,.02f,.1f);
            var rotation=Quaternion.AngleAxis(angle,Vector3.right);
            float lever=FootTransitionSource.LowestLever(rotation,t.RightPose.Center,t.RightPose.Half).y;
            t.Lower=t.Foot=Vector3.up*(startMm*.001f-lever);
            t.DescentShoe=new RightReleaseDescent.ShoeReading(20,lever,t.Lower.y+.12f,true);
            var f=new Seq.Receipt(); f.Start(t);
            f.Geometry=f.PairReady=true; f.Up=Vector3.up; f.LowerR=Quaternion.identity; f.RelativeTarget=rotation;
            f.LowerMaxW=25f; f.LowerCom=t.Lower+Vector3.up*.12f;
            f.Pair=new F.Pair { LowerMass=2f,LowerInertia=new Vector3(.18f,.16f,.13f),LowerPrincipal=Quaternion.identity,LowerLever=.12f };
            f.Pose=new F.Pose { Box=new RightKneePivot.Frame { Dt=dt,FootR=rotation,Box=t.BoxMin,
                FootAnkle=t.Foot,LowerAnkle=t.Lower,Center=t.RightPose.Center,Half=t.RightPose.Half,
                FloorCenter=t.RightFloorCenter,FloorHalf=t.RightFloorHalf },Com=t.Foot,
                Velocity=Vector3.up*((nextMm-startMm)*.001f/dt) };
            f.Motion.Angular=new A.BodyMotion { Mass=1f,MaxW=25f,WorldPrincipal=rotation,Inertia=new Vector3(.02f,.025f,.018f) };
            f.Predicted=F.ProjectIssued(f.Pose,f.Motion,out f.Issued);
            Check.That(f.Predicted && !F.Valid(f.Pose),"issued free motion independent of a missing control goal");
            var five=Seq.Five(f.Pose.Box,t.Foot,rotation,f.Up);
            t.RightIdentity=FootGroundIdentityReading.Read(5,true,t.Floor,false,1f,five.Center,five.Spread);
            t.QualifiedIdentity=t.RightIdentity.Qualified;
            t.IssuedShoe=f;
            if(strong)t.Entry=new OrdinaryFootEntry.Sample { Local=n,Floor=t.Floor,NativeInside=true,Confirmed=true,IdentityHeld=true,LegacyReady=true,NativeSole=t.BoxMin };
            return t;
        }
        private static void IssuedCoverage()
        {
            var q=new Seq();
            var a=ShoeTick(1,0,-3); a.IssuedShoe.PairReady=false; q.Observe(a,true);
            Check.That(q.Seed==1 && q.FirstCross==1 && q.TrialEnd=="MissingAnklePair","missing angular pair does not hide old Hold prediction");
            a.IssuedShoe.Motion.AppliedLinearA=Vector3.right*1234f;
            q.Observe(ShoeTick(2,-3,1),true);
            var nativeInput=Records(IssuedReport(q),"RIGHT_RELEASE_ISSUED_INPUT_V042220").Single();
            Check.That(Val(nativeInput,"com-v-w-netLinearA").Split('|')[3]=="0,0,0" && Val(nativeInput,"pairReady")=="False",
                "frozen native receipt survives slot reuse; absent pair has no invented inputs");
            var c=ShoeTick(3,1,-4); c.RightPredictionKnown=false; q.Observe(c,true);
            var d=ShoeTick(4,-4,2); d.IssuedShoe=null; q.Observe(d,true);
            var e=ShoeTick(5,2,-4); e.Phase=Phase.Swing; q.Observe(e,false);
            var f=ShoeTick(6,-4,1); q.Observe(f,true);
            var g=ShoeTick(7,1,-2);g.IssuedShoe=null;q.Observe(g,true);
            q.Observe(ShoeTick(8,-2.1f,0),true);q.Close("Stop");
            Check.That(q.Count(Old.Hold,Seq.Score.Hit)==1 && q.Count(Old.MissingPrediction,Seq.Score.Hit)==1 &&
                q.Count(Old.Unqualified,Seq.Score.Hit)==1 && q.Count(Old.AlreadyDeep,Seq.Score.StartedDeep)==3 &&
                q.Count(Old.Hold,Seq.Score.MissingCross)==1 && q.Missing==2 && q.FirstHit==1 && q.FirstExtra==0,"coverage by native gate, including unknown and started deep");
            Check.That(Seq.Compare(-.002f,-.002f,-.002f)==Seq.Score.Clear && Seq.Compare(0f,-.002001f,-.002f)==Seq.Score.FalseAlarm &&
                Seq.Compare(0f,-.002f,-.002001f)==Seq.Score.Miss && Seq.Compare(0,float.NaN,.01f)==Seq.Score.MissingClear,"strict native depth threshold");
        }
        private static void IssuedSeeds()
        {
            var q=new Seq(); var p=ShoeTick(1,0,-2.01f); p.Phase=Phase.Swing;q.Observe(p,true);
            Check.That(q.FirstCross==1 && q.Seed==0,"actual issued crossing recorded even during swing");
            q.Observe(ShoeTick(2,-2.01f,0),true);q.Observe(ShoeTick(3,0,-2.01f),true);
            Check.That(q.FirstCross==1 && q.Seed==3 && q.FirstExtra==3,"first eligible PRE selected before endpoint");
            var next=ShoeTick(4,-2.01f,2);next.Precontact=true;q.Observe(next,true);
            Check.That(q.End=="Precontact" && q.FreeSteps==3 && q.Measured==3 && q.ClosedTrialSteps==1 &&
                q.TrialEnd=="Precontact" && q.ConditionalOrdinary==0,"last previously free solve closes at contact PRE");
            var outside=new Seq();var edge=ShoeTick(1,0,-3);
            edge.IssuedShoe.Issued.Foot+=Vector3.right*3f;
            outside.Observe(edge,true);outside.Observe(ShoeTick(2,-3,0),true);
            Check.That(outside.FirstCross==0 && outside.Seed==0 && outside.Count(Old.Hold,Seq.Score.OutsideSupport)==1,
                "plane-only extrapolation outside the finite footprint is not a supported crossing");
            var late=new Seq();var a=ShoeTick(1,0,-3);a.Miss=true;late.Observe(a,true);late.Observe(ShoeTick(2,-3,0),true);
            late.Observe(ShoeTick(3,0,-3),true);
            Check.That(late.Seed==0 && late.FirstCross==1 && late.FirstMiss==1,"native miss cannot be erased by later clean clocks");
            var noBackdate=new Seq();var u=ShoeTick(1,0,-3);u.IssuedShoe=null;noBackdate.Observe(u,true);
            noBackdate.Observe(ShoeTick(2,-3,.1f),true);Check.That(noBackdate.Seed==0 && noBackdate.FirstCross==0,"observed depth cannot launch retrospectively");
        }
        private static void IssuedProbes()
        {
            var t=ShoeTick(1,-1,1);var f=t.IssuedShoe; var p=f.Pose.Box;
            foreach(float pitch in new[]{-27f,0f,13f}) foreach(float roll in new[]{-14f,0f,21f})
            {
                var r=Quaternion.AngleAxis(pitch,Vector3.right)*Quaternion.AngleAxis(roll,Vector3.forward);
                var up=new Vector3(.06f,1f,.11f).normalized;
                var sole=t.Foot+r*(p.Center-Vector3.up*p.Half.y);
                var pts=new[]{sole,sole+r*Vector3.forward*(.8f*p.Half.z),sole-r*Vector3.forward*(.8f*p.Half.z),
                    sole+r*Vector3.right*(.8f*p.Half.x),sole-r*Vector3.right*(.8f*p.Half.x)};
                var heights=pts.Select(v=>(v.y-p.FloorCenter.y-p.FloorHalf.y)/up.y).ToArray();
                var probes=Seq.Five(p,t.Foot,r,up);
                Check.Near(probes.Center,heights[0],1e-6f,"native center ray");Check.Near(probes.Spread,heights.Max()-heights.Min(),1e-6f,"five-ray spread");
                Check.That(probes.OnPlane && !Seq.Five(p,t.Foot+Vector3.up*.4f,r,up).OnPlane &&
                    !Seq.Five(p,t.Foot-Vector3.up*.15f,r,up).OnPlane &&
                    !Seq.Five(p,t.Foot+Vector3.right*p.FloorHalf.x,r,up).OnPlane,"finite lower, upper and side extents");
            }
            var match=Seq.Five(p,t.Foot,p.FootR,f.Up);Check.That(Seq.SameProbes(t,match),"native readback");
            t.RightIdentity.Spread+=.0003f;Check.That(!Seq.SameProbes(t,match),"independent probe read disagrees");
        }
        private static void IssuedTrail()
        {
            var q=new Seq(); q.Observe(ShoeTick(1,-1,-2.01f),true);
            q.Observe(ShoeTick(2,-2.01f,-1),true);
            for(int i=3;i<=6;i++)q.Observe(ShoeTick(i,-1,-1),true);
            Check.That(q.Seed==1 && q.FirstExtra==1 && q.PulseSlots==4 && q.ExtraSteps==4 && q.ReturnSteps==2 &&
                q.ClosedTrialSteps==5 && q.TrialEnd==null,"four consecutive slots, followed by ordinary PD at accumulated state");
            q.Observe(ShoeTick(7,-1,-1,strong:true),true);q.Observe(ShoeTick(8,-1,-1,strong:true),true);
            Check.That(q.ConditionalOrdinary==8 && q.FirstStrong==7 && q.FirstMarginLoss==0 &&
                q.TrialEnd=="ConditionalOrdinary","two honest strong receipts after protected trajectory");
            var rows=Records(IssuedReport(q),"RIGHT_RELEASE_ISSUED_POSE_STEP_V042220");
            var s2=rows.Single(r=>Val(r,"origin-next")=="1|2");var s4=rows.Single(r=>Val(r,"origin-next")=="1|4");
            var s6=rows.Single(r=>Val(r,"origin-next")=="1|6");
            Check.That(Values(Val(s4,"nativeBox-trialBox-trialGapMm"))[1]-Values(Val(s4,"nativeBox-trialBox-trialGapMm"))[0]>
                Values(Val(s2,"nativeBox-trialBox-trialGapMm"))[1]-Values(Val(s2,"nativeBox-trialBox-trialGapMm"))[0],"orientation change carries across solves");
            Check.That(Values(Val(s6,"totalTau-extraTau-realizedRelA"))[1]==0f && Values(Val(s6,"totalTau-extraTau-realizedRelA"))[0]>0f &&
                Values(Val(s6,"shinAnkleShiftMm-deltaW"))[0]>0f,"ordinary PD works on changed state; opposite shin continues after extra input ends");
        }
        private static void IssuedSpread()
        {
            var q=new Seq();var t=ShoeTick(1,-1,-2.01f,9.05f);
            Check.That(t.RightIdentity.Reasons==FootGroundIdentityReading.Reject.Spread,"only native five-ray spread fails");
            q.Observe(t,true);
            for(int i=2;i<=5;i++)
            {
                var end=ShoeTick(i,i==2?-2.01f:-1,-1,9.05f,strong:i>=3);
                end.Entry.IdentityHeld=false;q.Observe(end,true);
            }
            Check.That(q.FirstProjectedRepair==2 && q.FirstStrong==3 && q.PulseSlots==2 && q.ConditionalOrdinary==0,
                "candidate-only numerical repair earns no native held time");
        }
        private static void IssuedPair()
        {
            var t=ShoeTick(1,-1,-2.01f);var f=t.IssuedShoe;
            f.Motion.Angular.WorldPrincipal=Quaternion.AngleAxis(42f,Vector3.forward)*f.Pose.Box.FootR;
            f.Pair.LowerPrincipal=Quaternion.AngleAxis(25f,Vector3.up);
            f.LowerDrag=.18f; f.Motion.Angular.Drag=.16f;
            var s=Rot.State.Native(f);
            Check.That(Rot.Issue(f,s,true,out var p)==null && p.Torque.magnitude>0 && p.Torque.magnitude<=.35f &&
                p.RelativeA<=30.001f,"verified anisotropic pair under original budgets");
            Check.Near((p.LowerDeltaImpulse+p.Torque*p.Dt).magnitude,0f,1e-7f,"equal opposite change in angular impulse");
            var expected=HipPointPairMobility.InverseTensor(f.Pair.LowerInertia,f.Pair.LowerPrincipal,-p.Torque)*p.Dt*(1f-f.LowerDrag*p.Dt);
            Check.Near((p.LowerDeltaW-expected).magnitude,0f,1e-6f,"rotated anisotropic lower inertia and drag");
            f.LowerW=Vector3.up*f.LowerMaxW;Check.That(Rot.CloseSolve(p,f,out _)=="UnresolvedLowerSpeedCap","native cap hides upstream torque");
            f.LowerW=default;f.Motion.Angular.Drive=Vector3.right*.1f;
            Check.That(Rot.Issue(f,s,true,out _)=="NativeTorqueReceiptMismatch","reject a reconstructed command not issued by the physical owner");
        }
        private static void IssuedGyro()
        {
            var f=ShoeTick(1,-1,-2.01f).IssuedShoe;
            f.Motion.Angular.W=f.Pose.W=new Vector3(3.8f,-2.1f,1.3f);
            f.LowerW=new Vector3(-1.1f,2.4f,.4f);
            f.TargetW=f.Pose.W-f.LowerW;
            f.Motion.Angular.WorldPrincipal=Quaternion.AngleAxis(45f,Vector3.forward);
            f.Pair.LowerPrincipal=Quaternion.AngleAxis(-34f,Vector3.right);
            Vector3 Momentum(Vector3 w,Vector3 inertia,Quaternion q) => q*Vector3.Scale(Quaternion.Inverse(q)*w,inertia);
            var a=f.Motion.Angular; var p=f.Pair;
            var gf=Vector3.Cross(f.Pose.W,Momentum(f.Pose.W,a.Inertia,a.WorldPrincipal));
            var gl=Vector3.Cross(f.LowerW,Momentum(f.LowerW,p.LowerInertia,p.LowerPrincipal));
            Vector3 Foot(Vector3 tau) => HipPointPairMobility.InverseTensor(a.Inertia,a.WorldPrincipal,tau);
            Vector3 Shin(Vector3 tau) => HipPointPairMobility.InverseTensor(p.LowerInertia,p.LowerPrincipal,tau);
            var bias=Foot(gf)-Shin(gl);
            Check.That(bias.magnitude>.1f && F.TryPairMobility(a,p,out _),"nonzero gyroscopic demand");
            F.TryPairMobility(a,p,out var inverse);
            f.TargetW+=Vector3.right*20f;
            var raw=inverse.Solve(Vector3.right*30f+bias);
            Check.That(raw.magnitude>.35f,"native torque saturates");
            var tau=Vector3.ClampMagnitude(raw,.35f); f.Motion.Angular.Drive=tau;
            f.Pair.RealizedRelativeA=Foot(tau-gf)-Shin(-tau-gl);
            f.Predicted=F.ProjectIssued(f.Pose,f.Motion,out f.Issued);
            Check.That(Rot.Issue(f,Rot.State.Native(f),false,out var solve)==null && (solve.Torque-tau).magnitude<1e-6f &&
                solve.LowerDeltaImpulse.magnitude<1e-7f && solve.RelativeA<30f,"shadow native PD reproduces saturated torque, not desired acceleration");
            f.Pair.RealizedRelativeA+=Vector3.up;
            Check.That(Rot.Issue(f,Rot.State.Native(f),true,out _)=="NativeAccelerationReceiptMismatch","reject wrong real post-clamp vector");
        }
        private static void IssuedCuts()
        {
            foreach(string fault in new[]{"clock","epoch","held-clock","shape","plane","foot","shin","root","endReceipt","swapped","geometry","baseline","sideways"})
            {
                var q=new Seq();var a=ShoeTick(1,0,-2.01f);q.Observe(a,true);var b=ShoeTick(2,-2.01f,1);
                switch(fault)
                {
                    case "clock": b.Step.Sequence++; break; case "epoch":b.Step.Epoch++;break;
                    case "held-clock":b.Source.Clock.Sequence=b.Step.SourceSequence=a.Source.Clock.Sequence;break;
                    case "shape":b.RightPose.Half.x+=.001f;break;case "plane":b.RightFloorCenter.y+=.001f;break;
                    case "foot":b.Body++;break;case "shin":b.DescentShoe=new RightReleaseDescent.ShoeReading(47,0,0,true);break;
                    case "root":b.Source.Root++;break;case "endReceipt":b.IssuedShoe=null;break;
                    case "swapped":b.IssuedShoe=a.IssuedShoe;break;
                    case "sideways":b.IssuedShoe.Pose.Com+=Vector3.right*.001f;break;
                    case "geometry":b.IssuedShoe.Geometry=false;break;case "baseline":b.BoxMin+=.001f;break;
                }
                q.Observe(b,true);
                bool endpoint=fault is "endReceipt" or "swapped" or "geometry" or "baseline" or "sideways";
                Check.That(q.Measured==(endpoint?1:0) && q.ClosedTrialSteps==0 && q.ConditionalOrdinary==0 && q.TrialEnd!=null,
                    "do not fit incompatible samples "+fault);
                q.Close("Sealed"); if(!endpoint)Check.That(q.Count(Old.Hold,Seq.Score.NoEndpoint)==1,"explicit censored endpoint "+fault);
            }
            var held=new Seq();var one=ShoeTick(1,0,-2.01f);held.Observe(one,true);var two=ShoeTick(2,-2.01f,0);
            two.Source.Clock=one.Source.Clock;two.Step.SourceSequence=one.Source.Clock.Sequence;two.IssuedShoe.Start(two);
            held.Observe(two,true);Check.That(held.Measured==1,"same actual source reused on an adjacent physical step");
        }

        private static void IssuedLedger()
        { IssuedLedger(2.5f); IssuedLedger(-2.5f); }
        private static void IssuedLedger(float signedNs)
        {
            var trace=new Trace();var ledger=new RightFormalLoadAudit();
            for(int n=1;n<=3;n++)RenderAt(trace,n,n*.01f,.002f);
            for(int n=1;n<=44;n++)
            {
                RenderAt(trace,n+3,(n+3)*.01f,.002f);
                bool isIssue=n==35;
                var t=ShoeTick(n,n==36?-2.01f:0f,isIssue?-2.01f:0f,dt:.01667f);
                t.Source=trace.Source(1).Current;t.Step.SourceSequence=t.Source.Clock.Sequence;
                // Exact stamp after binding the real shared render source.
                t.IssuedShoe.Step=t.Step;t.IssuedShoe.Source=t.Source.Clock;t.IssuedShoe.Root=t.Source.Root;
                t.Was=n==1 || n==2 || n==43;t.Active=n==1 || n==42;
                t.Ordinary=t.Active; if(n==2)t.ReleaseReason=StrongExit;
                t.Precontact=n>=38 && n<42;
                var s=Ledger(t);ledger.Pre(s,t.Ordinary?RightFormalLoadAudit.Start.Ordinary:RightFormalLoadAudit.Start.None);
                if(t.Active)ledger.Callback(s.Frame,t.Floor,false,"STAY",signedNs);
                SendPair(trace,t);
            }
            trace.Seal();ledger.Seal();var report=trace.Summary(ledger);
            var window=Records(report,"RIGHT_RELEASE_ISSUED_WINDOW_V042220").Single();
            var control=Records(report,QControl).Single();
            Check.That(Val(window,"end")=="Precontact" && Val(window,"firstForecastCross-firstConfirmedIssue-firstNativeMiss")=="35|35|0" &&
                Val(control,"firstIssuedCross-firstEligibleSeed-firstShadowTorque")=="35|35|35","coverage and torque seed after the old half-second horizon, through both callback orders");
            var budgetWindow=Records(report,"RIGHT_RELEASE_BUDGET_WINDOW_V042230").Single();
            Check.That(Val(budgetWindow,"origin-seed")=="2|35" && Val(control,"budgetSeed-firstStrong-minOrdinaryShare")=="35|0|-1" &&
                Val(control,"budgetEnd")=="Precontact","new audit linked to the same later loaded control");
            Check.That(Val(control,"nextActualOutcome-steps-Ns")=="CLOSED_LOADED_IMPULSE|1|"+RightFormalLoadAudit.Number(signedNs) &&
                Val(control,"shoePoseExposure")=="ConditionalTorque",
                "native signed one-step ledger joined independently: "+Val(control,"nextActualOutcome-steps-Ns"));
        }
    }
}
