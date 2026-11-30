using System;
using System.Linq;
using System.Text;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Physics;
using Trace = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace;
using Seq = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseIssuedSequence;
using Budget = MakemitAGA.ActiveRagdollLab.Physics.RightReleasePoseBudget;
using Height = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseVerticalTrace;
using Rot = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseShoeRotation;
using F = MakemitAGA.ActiveRagdollLab.Physics.RightFootLandingForecast;
using A = MakemitAGA.ActiveRagdollLab.Physics.RightFootTorqueForecast;

namespace ARL.Contracts
{
    internal static partial class FootTransitionContracts
    {
        internal static void RunReleasePoseBudget()
        {
            Check.Run("223 all thirty saved native shoe and ankle commands from 222 B",BudgetArchive);
            Check.Run("223 two real four-solve windows require 7/8 for depth; fifth raw input absent",BudgetArchiveShares);
            Check.Run("223 five-ray rejection and an impossible COM ceiling in 222 B",BudgetArchiveLimits);
            Check.Run("223 independent shares, cumulative return PD, 50 ms plus real readiness and signed reaction",BudgetPath);
            Check.Run("223 missing and wrong-floor receipts, ownership, source and native pose cuts",BudgetHoles);
            Check.Run("223 already-strong seeds get a single diagnostic endpoint and separate five-ray result",BudgetStrongSeed);
            Check.Run("223 late strong, first held and qualifying inputs remain recoverable past the prefix",BudgetLateInputs);
            Check.Run("223 step-resolved formal prefix, honest vertical closure, missing data and floor continuity",BudgetHeightHistory);
            Check.Run("223 most favorable box orientation at inside, border and outside centers of mass",BudgetCeiling);
        }

        private static Vector3 BudgetV(string field)
        { var a=field.Split(','); return new Vector3(Num(a[0]),Num(a[1]),Num(a[2])); }
        private static Quaternion BudgetQ(string field)
        { var a=field.Split(','); return new Quaternion(Num(a[0]),Num(a[1]),Num(a[2]),Num(a[3])); }
        private static Trace.Tick ArchivePose(string[] r)
        {
            int n=int.Parse(r[1]); float dt=Num(r[10]); var ids=r[25].Split('|').Select(int.Parse).ToArray();
            var t=DescentTick(n,Num(r[4]),float.NaN);
            t.Step.Epoch=t.Source.Clock.Epoch=ids[0]; t.Source.Root=ids[1]; t.Body=ids[2]; t.Floor=ids[4];
            t.Step.Sequence=int.Parse(r[2]); t.Step.SourceSequence=t.Source.Clock.Sequence=int.Parse(r[3]); t.Step.Dt=dt;
            var timing=r[26].Split('|'); t.Source.Clock.Dt=Num(timing[1])*.001f; t.Age=Num(timing[2])*.001f;
            t.Fresh=bool.Parse(timing[3]); t.Held=int.Parse(timing[4]);
            var flags=r[9].Split('|');
            t.Phase=Enum.Parse<FootLandingOpportunityAudit.Phase>(flags[0]); t.Gait=new FootGaitEvidence(5,true,t.Floor,0f,Vector3.up,0f,bool.Parse(flags[1])?.1f:.4f);
            ReadFixtureRigidMotion(ref t,ids[3],dt,r[11..20]);
            // Raw issue inputs do not contain subsequent strong ENTRY receipts.
            t.QualifiedIdentity=bool.Parse(flags[4]); t.Entry=default;
            return t;
        }
        // Native shoe/shin INPUT from the retained B archives. Clocks and gait stay with the caller.
        private static void ReadFixtureRigidMotion(ref Trace.Tick t,int lower,float dt,string[] fields,bool measureDepth=false)
        {
            var pos=fields[4].Split('|'); t.Foot=BudgetV(pos[0]); t.Lower=BudgetV(pos[1]);
            t.RightPose.Center=BudgetV(pos[2]); t.RightPose.Half=BudgetV(pos[3]);
            var floor=fields[5].Split('|'); t.RightFloorCenter=BudgetV(floor[0]); t.RightFloorHalf=BudgetV(floor[1]);
            var shoe=fields[2].Split('|'); var shin=fields[6].Split('|'); var rotation=BudgetQ(shoe[0]);
            t.DescentShoe=new RightReleaseDescent.ShoeReading(lower,FootTransitionSource.LowestLever(rotation,t.RightPose.Center,t.RightPose.Half).y,BudgetV(shin[0]).y,true);
            var f=new Seq.Receipt(); f.Start(t);
            var motion=fields[0].Split('|'); var torque=fields[3].Split('|'); var m=Values(fields[1]); var l=Values(fields[7]);
            var target=fields[8].Split('|');
            f.Pose=new F.Pose { Com=BudgetV(motion[0]),Velocity=BudgetV(motion[1]),W=BudgetV(motion[2]),Gap=(t.Foot-t.Lower).magnitude,
                Box=new RightKneePivot.Frame { Dt=dt,Box=t.BoxMin,FootR=rotation,FootAnkle=t.Foot,LowerAnkle=t.Lower,Center=t.RightPose.Center,
                    Half=t.RightPose.Half,FloorCenter=t.RightFloorCenter,FloorHalf=t.RightFloorHalf } };
            f.Motion=new F.Motion { AppliedLinearA=BudgetV(motion[3]),LinearDrag=m[1],Angular=new A.BodyMotion {
                W=f.Pose.W,Mass=m[0],Drag=m[2],MaxW=m[3],WorldPrincipal=BudgetQ(shoe[1]),Inertia=BudgetV(shoe[2]),
                Transport=BudgetV(torque[0]),Drive=BudgetV(torque[1]),Support=BudgetV(torque[2]) } };
            f.Up=BudgetV(floor[2]); f.LowerCom=BudgetV(shin[0]); f.LowerW=BudgetV(shin[1]); f.LowerR=BudgetQ(shin[2]);
            f.LowerDrag=l[1]; f.LowerMaxW=l[2]; f.RelativeTarget=BudgetQ(target[0]); f.TargetW=BudgetV(target[1]); f.TargetFF=BudgetV(target[2]);
            f.Pair=new F.Pair { LowerMass=l[0],LowerLever=(f.LowerCom-t.Lower).magnitude,LowerPrincipal=BudgetQ(shin[3]),
                LowerInertia=BudgetV(shin[4]),RealizedRelativeA=BudgetV(target[3]) };
            if (measureDepth) f.Pose.Box.Box=t.BoxMin=A.Clearance(f.Pose.Box,t.Foot,rotation);
            f.Geometry=f.PairReady=true; f.Predicted=F.ProjectIssued(f.Pose,f.Motion,out f.Issued);
            t.IssuedShoe=f; t.Inside=FootBoxGeometry.Inside(t.Foot,rotation,t.RightPose.Center,t.RightPose.Half,t.RightFloorCenter,t.RightFloorHalf);
            var ray=Seq.Five(f.Pose.Box,t.Foot,rotation,f.Up);
            t.RightIdentity=FootGroundIdentityReading.Read(5,true,t.Floor,false,1f,ray.Center,ray.Spread);
        }
        private static void BudgetArchive()
        {
            var rows=Data("RightReleasePoseBudget222");
            Check.That(rows.Length==30 && rows.Count(r=>r[7]!="NA")==29,"native includes one unseeded crossing");
            int verified=0,gaps=0;
            foreach(var run in rows.GroupBy(r=>r[0]))
            {
                Rot.State state=default; Rot.Solve previous=default; int prev=0;
                foreach(var r in run)
                {
                    var t=ArchivePose(r);var f=t.IssuedShoe;
                    Check.That(f.Matches(t) && f.Predicted && Rot.VerifyNative(f)==null,"stamped native command "+t.Local);
                    Check.Near(f.Issued.Box*1000f,Num(r[5]),.00022f,"archive native forecast");
                    Check.Near(f.Issued.Box*1000f,Num(r[6]),.00022f,"archive next physical minimum");
                    if (r[7]=="NA") continue;
                    if (prev==0) state=Rot.State.Native(f);
                    else
                    {
                        Check.That(prev+1==t.Local && Rot.NativeCornerError(previous,f)<.000001f &&
                            Rot.CloseSolve(previous,f,out state)==null,"join genuine next spatial frame");
                        var foot=Rot.Ankle(f.Pose.Com,t.Foot,f.Pose.Box.FootR,state.FootR);
                        var lower=Rot.Ankle(f.LowerCom,t.Lower,f.LowerR,state.LowerR);
                        Check.Near((foot-lower).magnitude*1000f,Num(run.Single(a=>int.Parse(a[1])==prev)[8]),.001f,"archived opposite shin response");
                        gaps++;
                    }
                    Check.That(Rot.Issue(f,state,true,out previous)==null,"original 222 budget");
                    Check.Near(Num(r[6])+(previous.PredictedBox-f.Issued.Box)*1000f,Num(r[7]),.001f,"archived 222 conditional endpoint");
                    prev=t.Local;verified++;
                }
            }
            Check.That(verified==29 && gaps==21,"only adjacent full raw inputs can close an observed shin gap");
        }
        private static void BudgetArchiveShares()
        {
            var rows=Data("RightReleasePoseBudget222");
            foreach(var origin in new[]{"4126","5098"})
            {
                var r=rows.Where(x=>x[0]==origin).ToArray(); int seed=int.Parse(r[0][1]);
                float[] seven=origin=="4126" ? new[]{-1.717f,-1.108f,-.234f,1.277f} : new[]{-1.677f,-.970f,-.282f,1.714f};
                float[] full=origin=="4126" ? new[]{-1.591f,-.731f,.426f,2.300f} : new[]{-1.551f,-.605f,.354f,2.728f};
                Check.That(r.Length==4 && rows.All(z=>int.Parse(z[1])!=seed+4),"no fifth raw input to extrapolate");
                var first=ArchivePose(r[0]);var budget=new Budget(first,first.IssuedShoe,null);
                for(int i=0;i<r.Length;i++)
                {
                    var t=ArchivePose(r[i]); budget.Observe(t,t.IssuedShoe,true);
                    Check.That(budget.Active && budget.Lanes.All(x=>x.Pending),"all independent forecast lanes open "+t.Local+" "+budget.End);
                    foreach(var lane in budget.Lanes)
                    {
                        var solve=lane.Solve;
                        Check.That(solve.Torque.magnitude<=.35001f && solve.RelativeA<=30.001f,"original cap for every share");
                        Check.Near((solve.LowerDeltaImpulse+(solve.Torque-t.IssuedShoe.Motion.Angular.Drive)*t.Step.Dt).magnitude,0f,1e-7f,"equal and opposite change");
                        if (i>0 && lane.Share>=7) Check.That(lane.MaxGap<.00475f && lane.FirstProbeLoss==0,"first three actual lower endpoints");
                    }
                    float Box(int k)=>Num(r[i][6])+(budget.Lanes[k].Solve.PredictedBox-t.IssuedShoe.Issued.Box)*1000f;
                    Check.Near(Box(7),seven[i],.0016f,"seven eighths four archived solves");
                    Check.Near(Box(8),full[i],.0016f,"full four archived solves");
                    if(i==0) Check.That(Box(6)<-1.75f && Box(7)>=-1.75f,"first buffered discrete fraction");
                }
                Check.That(budget.Least(Budget.Stage.FirstWithFive)==7 && budget.Least(Budget.Stage.Pulse)==-1 &&
                    budget.Least(Budget.Stage.Ordinary)==-1,"four issue forecasts, only three complete archived next poses");
                Check.That(r[0][21]=="Ordinary" && r[0][22]=="CLOSED_LOADED_IMPULSE","original controls retained");
                if(origin=="5098") Check.That(r[0][20]=="5153" && r[0][23]=="4" && Num(r[0][24])>23.58f && Num(r[0][24])<23.59f,"real load on later native entry");
            }
        }
        private static void BudgetArchiveLimits()
        {
            var rows=Data("RightReleasePoseBudget222");
            var low=ArchivePose(rows.Single(x=>x[1]=="2655"));var f=low.IssuedShoe;
            var h=new Budget(low,f,null);
            Check.Near(1000f*h.SeedCeiling,-3.045f,.002f,"best possible arbitrary rotation at next COM");
            Check.Near((f.Issued.Com.y-f.Pose.Com.y)*1000f,-2.561f,.002f,"measured native COM contribution");
            Check.That(h.End=="ComTooLowEvenAtBestOrientation" && h.Lanes==null,"no speculative angular trial");
            var t=ArchivePose(rows.Single(x=>x[1]=="5174"));var b=new Budget(t,t.IssuedShoe,null);b.Observe(t,t.IssuedShoe,true);
            var a=b.Lanes[8].Solve; f=t.IssuedShoe;
            var trial=Rot.Ankle(f.Issued.Com,f.Issued.Foot,f.Issued.R,a.TrialR);
            var five=Seq.Five(f.Pose.Box,trial,a.TrialR,f.Up);
            Check.Near(1000f*a.PredictedBox,-1.057f,.002f,"stronger share lifts edge");
            Check.Near(1000f*five.Spread,25.494f,.002f,"all five rays exceed spread allowance");
            Check.That(!five.WithinIdentity && a.PredictedBox>=RightReleaseDescent.Low && b.StrongAtSeed && b.FirstStrong==t.Local && b.Least(Budget.Stage.Ordinary)==-1,"single issue at strong stance has no preparation lead");
        }

        private static Seq BudgetSynthetic(int through,bool withHole=false)
        {
            var q=new Seq();
            for(int n=1;n<=through;n++)
            {
                var t=ShoeTick(n,n==2?-2.01f:-1,n==1?-2.01f:-1,strong:n>=7);
                if(withHole && n==8) t.Entry=default;
                if(withHole && n==10) t.Entry.LegacyReady=false;
                q.Observe(t,true);
            }
            return q;
        }
        private static string BudgetText(Budget b)
        { var text=new StringBuilder();b.Append(text,1);return text.ToString(); }
        private static void BudgetPath()
        {
            var early=BudgetSynthetic(6).Budget;
            Check.That(early.Lanes.All(l=>l.PulseSlots==4 && l.ReturnSteps==2) && early.Lanes[0].ExtraSteps==0 &&
                early.Lanes[1].ExtraSteps>0 && early.FirstReturn==5,"cumulative native control and eight independent policies");
            var q=BudgetSynthetic(9);var b=q.Budget;var k=b.Least(Budget.Stage.Ordinary);
            Check.That(b.FirstStrong==7 && b.FirstHeld==7 && k>0 && b.Lanes[k].FirstJointHold==9 && b.Lanes[k].Qualified==9 &&
                b.Lanes[0].FirstLoss==2 && b.Lanes[0].Qualified==0,"native hold cannot advance projected hold or erase earlier margin loss");
            var rows=Records(BudgetText(b),"RIGHT_RELEASE_BUDGET_STEP_V042230");
            var ret=rows.Single(x=>Val(x,"origin-next-share")=="1|6|"+k);
            Check.That(Val(ret,"pulse-tau-extra-relA-shinShiftMm").Split('|')[2]=="0" && Values(Val(ret,"nativeBox-trialBox-gapMm"))[1]>-1f &&
                Num(Val(ret,"deltaShinW-deltaShinImpulseXYZ").Split('|')[0])>0f,"return torque is pure PD on changed shoe and shin state");
            Check.That(Records(BudgetText(b),"RIGHT_RELEASE_BUDGET_ENDPOINT_V042230").Any(x=>Val(x,"origin-next")=="1|9"),
                "terminal measured shoe and shin snapshot without a following free solve");
        }
        private static void BudgetHoles()
        {
            var b=BudgetSynthetic(9,true).Budget;
            Check.That(b.FirstMissingEntry==8 && b.Least(Budget.Stage.Ordinary)==-1 && b.Lanes.Any(l=>l.FirstJointHold==9 && l.MissingEntry==1),
                "missing native receipt interrupts two actual ready samples");
            b=BudgetSynthetic(12,true).Budget;
            Check.That(b.Lanes.Any(l=>l.Qualified==12) && b.Lanes.All(l=>l.Qualified==0 || l.Qualified==12),"native rejection at 10 resets ready count");
            foreach(var stop in new[]{"MissingAdjacentEndpoint","NativeEndpointMismatch","SourceCoverageOrAge","EntryReceiptMismatch","Precontact","Discontinuity"})
            {
                var q=BudgetSynthetic(6);var t=ShoeTick(7,-1,-1,strong:true);
                switch(stop)
                {
                    case "MissingAdjacentEndpoint": t.IssuedShoe=null; break;
                    case "NativeEndpointMismatch": t.IssuedShoe.Pose.Com+=Vector3.right*.002f;break;
                    case "EntryReceiptMismatch": t.Entry.Floor++; break;
                    case "Precontact": t.Precontact=true;break;
                    case "Discontinuity": t.Step.Sequence++;break;
                }
                q.Observe(t,stop!="SourceCoverageOrAge");
                Check.That(q.Budget.End==stop && q.Budget.Least(Budget.Stage.Ordinary)==-1,"cut "+stop+" actual="+q.Budget.End);
            }
            var noNative=BudgetSynthetic(6);for(int i=7;i<15;i++)
            { var t=ShoeTick(i,-1,-1,strong:true);t.QualifiedIdentity=false;t.Entry.IdentityHeld=false;noNative.Observe(t,true); }
            Check.That(noNative.Budget.Least(Budget.Stage.Ordinary)==-1 && noNative.Budget.Lanes.All(l=>l.FirstJointHold==0),"projected rays cannot create native held time");
        }

        private static void BudgetStrongSeed()
        {
            var q=new Seq();q.Observe(ShoeTick(1,-1,-2.01f,14f,strong:true),true);
            var second=ShoeTick(2,-2.01f,-1,14f,strong:true);q.Observe(second,true);
            var b=q.Budget;
            Check.That(b.StrongAtSeed && b.FirstStrong==1 && b.End=="StrongAtSeedOneStepOnly" &&
                b.Lanes.All(l=>l.PulseSlots==1 && l.ReturnSteps==0 && l.Qualified==0),"no retrospective preparation");
            Check.That(b.Least(Budget.Stage.First)>0 && b.Least(Budget.Stage.FirstWithFive)==-1 && b.Least(Budget.Stage.Pulse)==-1 &&
                b.Least(Budget.Stage.Strong)==-1,"ankle and depth alone cannot repair projected identity or qualify the first strong PRE");
        }
        private static void BudgetLateInputs()
        {
            var q=new Seq();
            for(int n=1;n<=42;n++)
            {
                var t=ShoeTick(n,n==2?-2.01f:-1,n==1?-2.01f:-1,strong:n>=35);
                if(n==35)t.Entry=default;
                if(n==36) { t.Entry.IdentityHeld=false; t.Entry.LegacyReady=false; }
                q.Observe(t,true);
            }
            var b=q.Budget;var selected=Records(IssuedReport(q),"RIGHT_RELEASE_ISSUED_INPUT_V042220")
                .Select(r=>int.Parse(Val(r,"origin-local").Split('|')[1])).ToArray();
            Check.That(b.FirstStrong==35 && b.FirstMissingEntry==35 && b.FirstHeld==37 && b.Lanes.Any(l=>l.Qualified==38),
                "first held alone cannot qualify");
            Check.That(new[]{1,2,3,4,5,34,35,36,37}.All(selected.Contains) && selected.Distinct().Count()==selected.Length &&
                selected.Length<20,"initial return and sparse later native issues saved once each");
            var end=Records(BudgetText(b),"RIGHT_RELEASE_BUDGET_ENDPOINT_V042230");
            Check.That(end.Any(x=>Val(x,"origin-next")=="1|38") && end.Length<12,"bounded landmark poses through late receipt");
        }

        private static Trace.Tick VerticalAt(int n,bool formal,float vy=-.22f,float ay=1.5f)
        {
            var t=ShoeTick(n,-1,-1,dt:.02f); t.Active=formal;t.EventFloor=formal?t.Floor:0;
            var f=t.IssuedShoe; f.Pose.Velocity=Vector3.up*vy; f.Motion.AppliedLinearA=Vector3.up*ay; f.Motion.LinearDrag=.3f;
            f.Predicted=!formal && F.ProjectIssued(f.Pose,f.Motion,out f.Issued);
            t.Vertical=new Height.Sample { Known=true,Lower=f.Lower,ComY=f.Pose.Com.y,Vy=vy,LowerComY=f.LowerCom.y,LowerAnkleVy=.04f,
                Command=new Height.Tether { Known=true,Spring=.5f,Damper=-.3f,Transport=2f,Raw=2.2f,Base=1.2f,Net=ay } };
            return t;
        }
        private static string HeightText(Height h)
        { var text=new StringBuilder();h.Append(text,6);return text.ToString(); }
        private static void BudgetHeightHistory()
        {
            var hist=new Height.FormalHistory();var h=new Height();
            for(int i=1;i<=5;i++) hist.Add(VerticalAt(i,true));
            var a=VerticalAt(6,false);hist.CopyTo(h,a);h.Observe(a,a.IssuedShoe,true);
            var b=VerticalAt(7,false);b.Vertical.ComY=a.IssuedShoe.Issued.Com.y;b.Vertical.Command=default;
            h.Observe(b,b.IssuedShoe,false);
            var rows=Records(HeightText(h),"RIGHT_RELEASE_BUDGET_HEIGHT_STEP_V042230");
            Check.That(h.PrefixCount==3 && rows.Length==5 && rows.Take(3).All(x=>Val(x,"owner")=="Formal" && !x.Contains("nextCeilingMm=")) &&
                Val(rows[0],"origin-issue-next")=="6|3|4","only immediately previous three formal PREs; no free solve during contact");
            var row=rows.Single(x=>Val(x,"origin-issue-next")=="6|6|7");
            var parts=Values(Val(row,"inherited-accel-drag-expectedComDyMm"));
            Check.Near(parts[0],-4.4f,.0001f,"inherited incoming COM velocity");Check.Near(parts[1],.6f,.0001f,"applied acceleration contribution");
            Check.Near(parts[2],.0228f,.0001f,"drag after acceleration");
            Check.Near(Num(Val(row,"comClosureErrorMm")),0f,.0001f,"adjacent physical COM closure");
            var comp=Values(Val(row,"spring-damper-transport-raw-clampDelta-amendDelta-ownerNetAy"));
            Check.Near(comp[0]+comp[1]+comp[2]+comp[4]+comp[5],comp[6],.00001f,"owner decomposition");
            Check.That(rows.Last().Contains("/tether=Missing") && Val(rows.Last(),"origin-issue-next")=="6|7|0","missing owner and unpaired endpoint are explicit");
            foreach(var cut in new[]{"clock","floor","body","time","same-source","unknown-formal-floor"})
            {
                var trace=new Height();var hist2=new Height.FormalHistory();var f=VerticalAt(5,true);var end=VerticalAt(6,false);
                switch(cut)
                {
                    case "clock": end.Step.Sequence++;break;
                    case "floor": end.RightFloorCenter.x+=.003f;break;
                    case "body": end.Vertical.Lower++;break;
                    case "time": end.Step.UnscaledTime=f.Step.UnscaledTime-.1f;break;
                    case "same-source": end.Step.SourceSequence=end.Source.Clock.Sequence=f.Source.Clock.Sequence;break;
                    case "unknown-formal-floor": f.EventFloor=0;break;
                }
                hist2.Add(f);hist2.CopyTo(trace,end);Check.That(trace.PrefixCount==0,"prefix cut "+cut);
            }
            var blocked=new Height();var deep=VerticalAt(8,false,-2f);deep.Inside=false;
            blocked.Observe(deep,deep.IssuedShoe,false);Check.That(blocked.FirstImpossible==0,"height over extrapolated plane has no in-footprint verdict");
            deep.Inside=true;blocked=new Height();blocked.Observe(deep,deep.IssuedShoe,false);
            Check.That(blocked.FirstImpossible==8,"impossible height in support footprint retained even without angular seed");
            var absent=VerticalAt(9,false);absent.Vertical=default;blocked.Observe(absent,null,false);
            Check.That(HeightText(blocked).Contains("bodyReading=Missing"),"missing physical vertical sample is visible");
        }
        private static void BudgetCeiling()
        {
            var f=ShoeTick(1,0,0,angle:0f).IssuedShoe;
            f.Pose.Box.Half=new Vector3(.05f,.02f,.1f);f.Pose.Box.FloorCenter=Vector3.up*1.5f;f.Pose.Box.FloorHalf=new Vector3(.5f,.5f,.5f);
            f.Issued.Com=Vector3.up*2.2f; f.Pose.Box.Center=Vector3.zero;
            foreach(var e in new[]{
                (new Vector3(0,0,0),-.02f),(new Vector3(.045f,0,0),-.005f),(new Vector3(0,.02f,0),0f),
                (new Vector3(.08f,.06f,.1f),.05f),(new Vector3(-.08f,.06f,-.22f),.13f)})
            {
                f.Pose.Box.FootAnkle=f.Pose.Com+e.Item1;
                Check.Near(Height.Ceiling(f),.2f+e.Item2,.000001f,"nearest-face inside or Euclidean distance outside");
                for(int i=0;i<180;i+=3)
                {
                    var rot=Quaternion.AngleAxis(i,Vector3.right)*Quaternion.AngleAxis(i*2f,Vector3.forward);
                    float trial=A.Clearance(f.Pose.Box,f.Issued.Com+rot*e.Item1,rot);
                    Check.That(trial<=Height.Ceiling(f)+1e-6f,"upper bound over arbitrary rotations");
                }
            }
            f.Predicted=false;Check.That(float.IsNaN(Height.Ceiling(f)) && float.IsNaN(Height.Ceiling(null)),"missing issued COM is not a zero clearance");
        }
    }
}
