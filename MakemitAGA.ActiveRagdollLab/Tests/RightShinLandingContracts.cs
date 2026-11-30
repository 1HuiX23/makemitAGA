using System;
using System.Collections.Generic;
using System.Linq;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Physics;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.RightLandingSpeedReplay;
using Budget = MakemitAGA.ActiveRagdollLab.Physics.RightShinLandingBudget;
using Trace = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;

namespace ARL.Contracts
{
    internal static partial class FootTransitionContracts
    {
        internal static void RunShinLanding()
        {
            Check.Run("239 archived prospective onset, incomplete archive and two earlier near-matches",ShinStarts239);
            Check.Run("239 five measured shoe inverse demands and two native ready geometry samples",ShinInverse239);
            Check.Run("239 adjacent controls for both earlier free segments and sealed real loaded intervals",ShinControls239);
            Check.Run("239 controls carry eligible and unknown edges across the exact precontact handoff",ShinControlLink239);
            Check.Run("239 conditional native and half lanes, stale receipts, corrupted endpoints and owner boundaries",ShinLanes239);
            Check.Run("239 independent 3D budgets, damped inverse, changed-parent feedback and finite-difference timing",ShinBudgets239);
            Check.Run("239 normal bilateral late-read slot, source clock, single consumption and bounded storage",ShinLate239);
        }
        private static string[] ShinRows239(string s,string k) => Records(s,"RIGHT_SHIN_LANDING_"+k+"_V042390");
        private static Dictionary<int,Trace.Tick> ShinTicks239(string[][] data,int origin)
        {
            var ticks=SpeedTicks(data,origin);
            foreach(var j in data.Where(r=>r[0]=="Joint" && r[1]==origin.ToString()))
            {
                int n=int.Parse(j[2]); var t=ticks[n];
                t.Coordination.ShinVy=Num(Parts225(j[3],"shoeAnkleV-shoeW-shinAnkleVy")[2]);ticks[n]=t;
            }
            return ticks;
        }
        private static Audit.Row Row239(Trace.Tick t,Trace.Tick previous=default) =>
            new(previous,t,new RightLandingCoordination.Point(t),default,Trace.Next(previous,t));

        private static void ShinStarts239()
        {
            var data=Data("RightShinLanding238");
            foreach(var c in new[]{(3429,3444,Budget.Gate.Eligible),(4197,4208,Budget.Gate.InsufficientDescent),(3262,3310,Budget.Gate.Source)})
            {
                var ticks=ShinTicks239(data,c.Item1);
                var p=ticks[c.Item2-1];var t=ticks[c.Item2];
                Check.That(Trace.Next(p,t) && !RightReleaseIssuedSequence.Strong(p) && RightReleaseIssuedSequence.Strong(t) && Budget.Seed(Row239(t,p))==c.Item3,"true edge before any outcome "+t.Local);
            }
            var current=ShinTicks239(data,3429);var audit=new Audit();Trace.Tick last=default;
            foreach(var t in current.Values.OrderBy(t=>t.Local)) { audit.Observe(last,t);last=t; }
            var s=SpeedReport(audit);
            Check.That(Val(ShinRows239(s,"SUMMARY").Single(),"eligible-saved-omitted")=="1|1|0" &&
                ShinRows239(s,"LANE").All(l=>Val(l,"outcome-local")=="MissingShinReceipt|3444") &&
                ShinRows239(s,"DEMAND").Length==0,"archived poses and exact shoe cannot stand in for a knee command");
        }

        private static void ShinInverse239()
        {
            var t=ShinTicks239(Data("RightShinLanding238"),3429); float dt=t[3444].Step.Dt;
            var seed=t[3444]; var shoe=new LeftLegHeightPreparation.Translation(); float peak=0f;
            var expected=new[]{2.8727f,5.5905f,-4.2965f,-.9105f,-.5058f};
            for(int n=3444;n<=3448;n++)
            {
                var f=t[n].IssuedShoe;var next=t[n+1];float drag=f.Motion.LinearDrag;
                float target=Budget.Weight((n-3443)*dt,dt)*(seed.Lower.y-next.Lower.y);
                var net=Budget.Net(shoe,target,f.Motion.AppliedLinearA,dt,1f-drag*dt);
                var change=net-f.Motion.AppliedLinearA;
                Check.Near(change.y,expected[n-3444],.003f,"inverse shoe demand before the following measured point "+n);
                Check.That(MathF.Abs(change.x)+MathF.Abs(change.z)<1e-6f && net.magnitude<=60f,"native horizontal command and original 3D ball");
                peak=MathF.Max(peak,net.magnitude);
                shoe=shoe.Advance(change,dt,1f-drag*dt);
                Check.Near(shoe.Position.y,target,1e-7f,"damped step realizes the target");
                if(n>=3447)
                {
                    var frame=next.IssuedShoe.Pose;
                    float pred=RightShoeLoadFollow.AdmissionPrediction(frame.Box,next.Foot+shoe.Position,frame.Box.FootR,frame.Com+shoe.Position,
                        frame.Velocity+shoe.Velocity,frame.W);
                    Check.Near(pred*1000f,n==3447?-.8986f:-2.5492f,.003f,"discrete velocity at post-entry PRE");
                    Check.That(RightShoeLoadFollow.GeometryGate(frame.Box,next.Foot+shoe.Position,frame.Box.FootR,next.Coordination.Up,
                        next.BoxMin+shoe.Position.y,pred,(next.Foot-next.Lower).magnitude,out _)=="Ready","native following geometry");
                }
            }
            Check.Near(peak,9.4629f,.003f,"largest changed shoe net, archived controls only");
        }

        private static void ShinControls239()
        {
            var data=Data("RightShinLanding238");
            foreach(var c in new[]{(4204,4260,4281,4215,19,111.52504f),(4972,4999,5021,4978,3,17.672819f)})
            {
                var rows=data.Where(r=>r[0]=="ControlStep" && r[1]==c.Item1.ToString()).Select(r=>r[3]).ToArray();
                Check.That(rows.Length==c.Item2-c.Item1,"whole free segment before the real preview");
                int edges=0;bool prev=false;int lastShared=0;
                for(int i=0;i<rows.Length;i++)
                {
                    var s=rows[i];var stamp=Parts225(s,"origin-local-shared-source");int n=int.Parse(stamp[1]),shared=int.Parse(stamp[2]);
                    Check.That(n==c.Item1+i && (i==0 || shared==lastShared+1) && Parts225(s,"free-miss-depthLatch")[0]=="True","every free PRE, both clocks");
                    var flags=Parts225(s,"motion-phase-strong-swing");bool strong=flags[2]=="True";
                    Check.That(flags[0]=="STEADY","same steady motion until preview");
                    if(i>0 && !prev && strong && flags[1]=="Approach")
                    {
                        edges++;
                        Check.That(n==c.Item4 && int.Parse(Parts225(s,"renderDtMs-heldFixed-openDepth")[2])==n &&
                            Num(Parts225(s,"min-pred-gap-maxAbsNativeRayMm")[0])< -2f,"edge is already latched");
                    }
                    prev=strong;lastShared=shared;
                }
                var ctrl=data.Single(r=>r[0]=="ControlWindow" && r[1]==c.Item1.ToString())[3];
                var native=data.Single(r=>r[0]=="Formal" && r[1]==c.Item1.ToString())[3];
                var census=Parts225(ctrl,"priorFreeSteady-boundary-steps-missing-signals-first-last");
                var clock=Parts225(ctrl,"epoch-shared-source-root-body-floor");var formal=Parts225(native,"epoch-shared-origin-source");
                var bodies=Parts225(native,"root-body-floor-continuity");
                Check.That(edges==1 && Val(ctrl,"pairedPreview")==c.Item2.ToString() && census[0]=="True" && int.Parse(census[1])==rows.Length &&
                    census[2]=="0" && int.Parse(census[3])==(c.Item1==4204?7:6),"earlier 238 wide signal and coverage");
                Check.That(clock[0]==formal[0] && clock[1]==formal[1] && formal[2]==c.Item3.ToString() && clock[2]==formal[3] &&
                    clock.Skip(3).SequenceEqual(bodies.Take(3)) && Val(native,"outcome")=="CLOSED_LOADED_IMPULSE" &&
                    int.Parse(Parts225(native,"seen-closed-incomplete-nonzero-fullScheduled-joined")[5])==c.Item5,"actual formal identity, not a same-local match");
                Check.Near(Num(Val(native,"joinedSignedNs")),c.Item6,.00001f,"native signed ground impulse");
            }
        }

        private static void ShinControlLink239()
        {
            foreach(string variant in new[]{"eligible","missing","wrongPreview"})
            {
                var ticks=ShinTicks239(Data("RightShinLanding238"),3429);
                var audit=new Audit();
                var prev=ticks[3443];prev.Local--;prev.Step.Sequence--;prev.Precontact=true;
                audit.Observe(default,prev);
                for(int n=3443;n<=3447;n++)
                {
                    var t=ticks[n];
                    if(n==3444 && variant=="missing") t.Coordination.ShinVy=float.NaN;
                    t.Precontact=n==3445 || n==3446;
                    t.RightPrecontactOrigin=t.Precontact?3445:0;
                    if(n>=3445) { t.RightOpenDepth=0;t.Miss=t.PendingMiss=false;t.EventFloor=t.Floor; }
                    if(n==3447)
                    {
                        t.Ordinary=t.Active=true;t.RightCloseReason=RightFootPrecontact.End.Handoff;
                        t.RightCloseOrigin=variant=="wrongPreview"?3000:3445;
                    }
                    audit.Observe(prev,t);prev=t;
                }
                var w=ShinRows239(SpeedReport(audit),"CONTROL").Single();
                string expected=variant=="eligible"?"True|2|1|0|1|3444|3444":variant=="missing"?"True|2|1|1|0|0|0":"NA";
                Check.That(Val(w,"priorFreeSteady-boundary-steps-edges-unknown-signals-first-last")==expected &&
                    Val(w,"actualOutcome-joined-Ns")=="Unknown|NA|NA","identified approach and a separately joined load: "+variant);
            }
        }

        // The 238 test did not export a knee command. These explicit test doubles replace
        // that single missing packet to exercise the solver, never the archived evidence test above.
        private static Budget.Receipt IdealPacket(Trace.Tick t,Trace.Tick next)
        {
            return new Budget.Receipt { Measured=true,LowerKnee=t.Coordination.KneeDelta,
                Shin=new LeftShinForecast.Result { State=LeftShinForecast.Status.Predicted,
                    LowerAnkle=next.Lower,LowerKnee=next.Coordination.KneeDelta,
                    Knee=new LeftLegHeightPreparation.KneeMotion { Kp=400f,Kd=40f,Cap=60f,Drag=.25f,HardGap=.03f } } };
        }
        private static void ShinLanes239()
        {
            var ticks=ShinTicks239(Data("RightShinLanding238"),3429);
            foreach(var variant in new[]{"conditioned","mismatch","partial","owner","source","concurrent","knee"})
            {
                var audit=new Audit();Trace.Tick prev=default;
                for(int n=3443;n<=3449;n++)
                {
                    var t=ticks[n];
                    if(n==3447 && variant=="owner") t.Precontact=true;
                    if(n>=3447 && variant=="source") t.Source.Clock.Dt=.08f;
                    audit.Observe(prev,t);
                    if(audit.WantsShin(t.Step,n))
                    {
                        var packet=IdealPacket(t,ticks[Math.Min(n+1,3449)]);
                        if(n==3444 && variant=="mismatch")packet.Shin.UpperKnee.x+=.001f;
                        if(n==3444 && variant=="concurrent")packet.Issue="ConcurrentHipPulse";
                        if(n==3444 && variant=="knee")
                        { packet.Shin.Knee.Raw=packet.Shin.Knee.Applied=Vector3.right*60f; }
                        if(variant!="partial" || n!=3446) Check.That(audit.AttachShin(t,packet),"attach requested matched PRE");
                    }
                    prev=t;
                }
                var report=SpeedReport(audit);var lanes=ShinRows239(report,"LANE");
                var half=lanes.Single(l=>Val(l,"seed-mode")=="3444|Half");
                var target=variant switch { "conditioned"=>"TwoFreeLoadGeometrySteps|3449","mismatch"=>"NativeEndpointMismatch|3445",
                    "partial"=>"MissingEndpoint|3446","owner"=>"Precontact|3446","source"=>"SourceInterval|3446",
                    "concurrent"=>"ConcurrentHipPulse|3444",_=>"KneeBudget|3444" };
                Check.That(Val(half,"outcome-local")==target,"conditioned lane "+variant+" "+Val(half,"outcome-local"));
                if(variant=="conditioned")
                {
                    Check.That(Val(half,"latch-entry-load1-load2")=="0|3447|3448|3449" &&
                        Val(lanes.Single(l=>Val(l,"seed-mode")=="3444|Native"),"outcome-local")=="DepthLatch|3445","distinct entry and two later free PREs");
                    Check.That(ShinRows239(report,"DEMAND").Length==5 && Val(half,"authority")=="FREE_GEOMETRY_ONLY","all five commands, zero native loads manufactured");
                }
            }
        }

        private static void ShinBudgets239()
        {
            var ticks=ShinTicks239(Data("RightShinLanding238"),3429);var t=ticks[3444];
            var r=Row239(t);var packet=IdealPacket(t,ticks[3445]);Budget.State s=default;
            foreach(string kind in new[]{"receipt","clamp","knee","shoe","normal"})
            {
                var row=r;var q=packet;var state=s;
                if(kind=="receipt")q=default;
                if(kind=="clamp")q.Shin.Knee.Applied.x=1f;
                if(kind=="knee")q.Shin.Knee.Applied=q.Shin.Knee.Raw=Vector3.right*60f;
                if(kind=="shoe")
                {
                    row.Law.Applied=row.Law.Tether.Raw=Vector3.right*60f;
                    row.Law.Tether.BaselineAppliedY=0f;
                }
                string gate=Budget.Advance(r,row,q,true,ref state,out var d);
                string expected=kind switch { "receipt"=>"MissingShinReceipt","clamp"=>"KneeCommandMismatch","knee"=>"KneeBudget","shoe"=>"ShoeBudget",_=>null };
                Check.That(gate==expected && (gate==null || state.Elapsed==0f),"independent 3D budget "+kind+" "+gate);
                if(gate==null) s=state;
            }
            var next=Row239(ticks[3445]);next.P.Step.Dt*=.75f;
            var saved=s;var nextPacket=IdealPacket(ticks[3445],ticks[3446]);
            var ok=Budget.Advance(r,next,nextPacket,true,ref s,out var d2);
            Check.That(ok==null,"second source solve under independent caps "+ok);
            var expectedShoe=next.Law.Tether.Raw+(saved.Lower.Velocity-saved.PreviousLowerVelocity)/next.P.Step.Dt;
            Check.That((d2.ShoeFeedback-expectedShoe).magnitude<.0003f &&
                (d2.KneeFeedback+saved.Lower.Position*400f+saved.Lower.Velocity*40f).magnitude<.0003f,"pre-clamp changed knee and delayed parent acceleration use current dt");
            Check.Near(Budget.Weight(0f,t.Step.Dt),0f,0f,"ramp at start");Check.Near(Budget.Weight(t.Step.Dt,t.Step.Dt),.25f,1e-6f,"first actual weight");
        }

        private static void ShinLate239()
        {
            var input=ShinTicks239(Data("RightShinLanding238"),3429);var trace=new Trace();
            for(int n=3443;n<=3445;n++)
            {
                var t=input[n];t.Source.Valid=true;t.Source.Continuity=1;
                // A paired replay of the archived right foot needs the synthetic peer on the same root.
                var left=Receipt(n,t.Step.Sequence,t.Source.Clock.Sequence,false);
                left.Step=t.Step;left.Source=t.Source;left.Source.Root=t.Source.Root;
                left.Body=t.Body-1; left.Floor=left.PriorFloor=left.EventFloor=t.Floor;
                if(n%2==0) {trace.Submit(0,left);trace.Submit(1,t);}else{trace.Submit(1,t);trace.Submit(0,left);}
                var replay=trace.PendingRightShin(t.Step,n,out var current);
                if(n==3443) { Check.That(replay==null,"silent before onset");continue; }
                Check.That(replay!=null && current.Local==n,"normal post-bilateral late read "+n);
                var wrong=t; wrong.Source.Clock.Sequence++;
                Check.That(!replay.AttachShin(wrong,default) && replay.AttachShin(t,IdealPacket(t,input[n+1])) &&
                    !replay.AttachShin(t,default) && !replay.WantsShin(t.Step,n-1),"exact key, single consumption");
            }
            trace.Seal();
            Check.That(trace.PendingRightShin(input[3445].Step,3445,out _)==null,"sealed run cannot accept a late command");
            var audit=new Audit();
            for(int i=0;i<27;i++)
            {
                audit.Cut("Boundary");audit.Observe(default,input[3443]);audit.Observe(input[3443],input[3444]);
            }
            var report=SpeedReport(audit);
            Check.That(Val(ShinRows239(report,"SUMMARY").Single(),"eligible-saved-omitted")=="27|24|3" && SpeedReport(audit)==report,
                "storage cap keeps the opportunity denominator and STOP is idempotent");
        }
    }
}
