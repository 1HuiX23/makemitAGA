using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Physics;
using Motor = MakemitAGA.ActiveRagdollLab.Physics.RightApproachAnklePreparation;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;
using Tick = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace.Tick;
using Seq = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseIssuedSequence;
using Replay = MakemitAGA.ActiveRagdollLab.Physics.RightPostPrecontactReplay;
using Rot = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseShoeRotation;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;
using Arms = MakemitAGA.ActiveRagdollLab.Physics.PelvisDynamicReceiverIsolation;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit;

namespace ARL.Contracts
{
    internal static partial class FootTransitionContracts
    {
        internal static void RunApproachAnkle()
        {
            Check.Run("237 one-solve changed-state replay reaches two free geometry steps only on 236 B", Approach237Replay);
            Check.Run("243 both arms retain the 237 B right ankle on the same short fresh source interval", Approach237Arms);
            Check.Run("237 one physical pair per timeout, motor veto, discontinuity and captured receipt provenance", Approach237Boundaries);
            Check.Run("237 175 archived observed edges and five positive native controls", Approach237History);
            Check.Run("237 only an exact same-bout ordinary ledger can contribute actual load", Approach237Ledger);
            Check.Run("237 duplicate source, skipped render and elapsed-time vetoes survive bounded diagnostic storage", Approach237TimingAndCapacity);
        }

        private static Dictionary<int,Tick> Approach237Ticks(string[][] rows,int origin)
        {
            var ticks=ReadApproach224(rows,origin);
            // 235 records render durations and held source IDs. Use relative source time where
            // absolute timestamps were not archived. 236 additionally supplies the actual PRE times.
            int seq=0;
            float time=0;
            foreach (int n in ticks.Keys.OrderBy(n=>n).ToArray())
            {
                var t=ticks[n];
                if (t.Source.Clock.Sequence!=seq) time+=t.Source.Clock.Dt;
                var joint=rows.SingleOrDefault(r=>r[0]=="Joint" && r[1]==origin.ToString() && r[2]==n.ToString());
                if (joint!=null) time=Num(Parts225(joint[3],"solveDt-sourceTime-sourceDt-age")[1]);
                seq=t.Source.Clock.Sequence;
                t.Source.Clock.Time=time; t.Step.FixedTime=t.Step.UnscaledTime=(n-origin+1)*t.Step.Dt;
                if (t.IssuedShoe!=null) { t.IssuedShoe.Source=t.Source.Clock; t.IssuedShoe.Step=t.Step; }
                ticks[n]=t;
            }
            return ticks;
        }

        private static Motor.Sample Approach237Sample(in Tick t,int lower) => new() {
            Frame=new Frame { Step=t.Step,Source=t.Source.Clock,Local=t.Local,Root=t.Source.Root,Body=t.Body,Floor=t.Floor,
                CurrentGait=true,FreshSequence=t.Fresh,Age=t.Age,Continuity=t.Source.Continuity,Gap=(t.Foot-t.Lower).magnitude },
            Lower=lower,Free=!t.Active && !t.Precontact,Strong=Seq.Strong(t),Steady=t.Motion=="STEADY",
            Phase=t.Phase,Ordinary=t.Ordinary,Recovery=t.Recovery,Miss=t.Miss,Sole=t.BoxMin,PredictedSole=float.NaN
        };

        private static (Motor motor,Tick tick) Approach237Edge(string arm,int seed,bool matchingPreview=true)
        {
            var rows=Data("RightApproach236");
            int origin=seed==3310?3262:4197;
            var ticks=Approach237Ticks(rows,origin);
            var window=rows.Single(r=>r[0]=="Window" && r[1]==origin.ToString())[3];
            var link=Parts225(window,"origin-kind-preview-control");
            Check.That(link[1]=="Timeout","archived timeout exit");
            int preview=int.Parse(link[2]),lower=ticks[seed].IssuedShoe.Lower;
            var motor=new Motor(arm);
            // Supply the minimum linked preceding owner frame. All free STEP rows are historical.
            var prior=Approach237Sample(ticks[origin],lower);
            prior.Frame.Step.Sequence--; prior.Frame.Local--; prior.Frame.Step.FixedTime=prior.Frame.Step.UnscaledTime=0;
            prior.Free=false;prior.Preview=preview;prior.Authorized=matchingPreview?prior.Frame.Floor:0;
            motor.Read(prior);
            for(int n=origin;n<=seed;n++)
            {
                var now=Approach237Sample(ticks[n],lower);
                if(n==origin)now.ClosedPreview=preview;
                bool edge=motor.Read(now);
                if(n==seed)Check.That(edge==matchingPreview,"time-matched weak to strong Approach after linked preview");
            }
            return (motor,ticks[seed]);
        }
        private static bool Choose237(Motor.Request request,in Tick t,out Rot.Solve chosen)
        {
            var f=t.IssuedShoe;
            return request.Select(f.Motion.Angular.Drive,f.Pair.RealizedRelativeA,f.RelativeTarget,f.TargetW,f.TargetFF,out chosen);
        }
        private static string Report237(Motor motor,Audit ledger=null)
        { var b=new StringBuilder();motor.Append(b,ledger);return b.ToString(); }

        private static void Approach237Arms()
        {
            foreach(int seed in new[]{4208,3310})
            foreach(string arm in new[]{Arms.DynamicHipArmA,Arms.DynamicHipArmB})
            {
                var (motor,t)=Approach237Edge(arm,seed);
                var request=motor.Prepare(t,t.IssuedShoe);
                Check.That(request!=null,"matched original geometry and owner before native torque");
                bool select=Choose237(request,t,out var solve);
                bool physical=seed==4208;
                Check.That(select==physical,"both arms use the same admitted seed");
                if(seed==4208)
                {
                    Check.Near(solve.PredictedBox*1000,-1.6337f,.003f,"first trial endpoint");
                    Check.That(solve.ExtraTorque.sqrMagnitude>1e-14f && solve.Torque.magnitude<=.350001f &&
                        solve.RelativeA<=30.001f,"actuator limits");
                    Check.That(((t.IssuedShoe.Motion.Angular.Drive-solve.Torque)*t.Step.Dt-solve.LowerDeltaImpulse).magnitude<1e-7f,
                        "opposing change in shin momentum");
                }
                Check.That(!Choose237(request,t,out _),"cannot issue the same request twice");
                request.Finish(true);request.Finish(true);
                var ticks=Approach237Ticks(Data("RightApproach236"),seed==4208?4197:3262);
                for(int n=seed+1;n<=seed+3;n++)motor.Read(Approach237Sample(ticks[n],t.IssuedShoe.Lower));
                motor.Seal();
                var report=Report237(motor);
                var w=Records(report,"RIGHT_APPROACH_ANKLE_WINDOW_V042370").Single();
                Check.That(Val(w,"action")==(seed==3310?"SourceInterval":physical?"Applied":"Observed"),"native source interval and actual write");
                Check.That(Val(w,"bout-end")=="FirstMiss|"+(seed+3) && Val(w,"actualOutcome-joined-Ns")=="NoSameBoutOrdinary|0|NA",
                    "archived native trajectory contributes no counterfeit loads");
                Check.That(Records(report,"RIGHT_APPROACH_ANKLE_STEP_V042370").Length==3,"three following native PREs up to the actual miss");
            }
        }

        private static void Approach237Replay()
        {
            var rows=Data("RightApproach236");
            foreach (var run in new[]{(origin:4197,seed:4208,last:4213),(origin:3262,seed:3310,last:3317)})
            {
                var ticks=Approach237Ticks(rows,run.origin);
                var lane=new Replay.Lane(Replay.Policy.CoupledTether,ticks[run.seed].IssuedShoe,Motor.Share);
                Rot.Solve native=default;
                RightShoeLoadFollow follow=null;
                for (int n=run.seed;n<=run.last;n++)
                {
                    var t=ticks[n];var f=t.IssuedShoe;
                    Check.That(!t.Active && t.DescentShoe.Free && Rot.VerifyNative(f)==null,"free native input");
                    if(n>run.seed)
                    {
                        Check.That(Rot.NativeCornerError(native,f)<=LandingFootTraction.LandingMargin &&
                            MathF.Abs(t.BoxMin-native.PredictedBox)<=LandingFootTraction.LandingMargin,"native corners and next PRE");
                        Check.That(Rot.CloseSolve(lane.Solve,f,out lane.Pose)==null,"close changed shoe and opposing shin together");
                    }
                    lane.Measure(t,f,Replay.SourceSpeed(t),Seq.Strong(t),n==run.seed,poseLead:true);
                    if (run.seed==4208) Approach237Joints(rows,t,lane.Pose);
                    if(n==lane.Conditional) follow=new RightShoeLoadFollow(Replay.Timing.PoseLead,run.seed,t,lane);
                    if(follow!=null) follow.Read(t,f,true);
                    if(n==run.last)break;
                    Check.That(Rot.IssueVerified(f,Rot.State.Native(f),false,0,out native)==null &&
                        lane.Move.Advance(f,lane.Pose,out _)==null &&
                        Rot.IssueVerified(f,lane.Pose,n==run.seed,Motor.Share,lane.Move.Position,out lane.Solve)==null,"execute one pulse then ordinary feedback");
                    Check.That((lane.Solve.ExtraTorque.sqrMagnitude>1e-14f)==(n==run.seed),"no further preparation after the seed");
                }
                Check.That(lane.Conditional==run.seed+3 && follow!=null,"conditional ordinary after four PREs");
                if (follow.End==null)follow.Stop("AvailableInputEnds",run.last);
                var b=new StringBuilder();follow.Append(b,run.origin,0);
                var geometry=Records(b.ToString(),"RIGHT_SHOE_LOAD_FOLLOW_GEOMETRY_V042280");
                var first=Values(Val(geometry[0],"min-cornerPrediction-ankleGapMm"));
                var second=Values(Val(geometry[1],"min-cornerPrediction-ankleGapMm"));
                bool good=run.seed==4208;
                Check.Near(first[0],good?-.7948f:11.6279f,.004f,"following actual input: candidate clearance");
                Check.Near(first[1],good?-.4338f:18.7892f,.004f,"corner velocity prediction");
                Check.Near(second[0],good?-.5497f:20.1568f,.004f,"second candidate clearance");
                if(good)
                {
                    Check.Near(first[2],2.6582f,.003f,"first 3D gap");
                    Check.Near(second[2],2.0145f,.003f,"second 3D gap");
                }
                Check.That(good ? follow.End=="TwoFreeGeometrySteps" :
                    geometry.All(row=>Val(row,"gate-streak")=="CurrentHeight|0"),"distinct geometry outcomes, without claiming solver load");
            }
        }

        private static void Approach237Joints(string[][] rows,in Tick t,in Rot.State pose)
        {
            int n=t.Local;
            var raw=rows.Single(r=>r[0]=="Joint" && r[2]==n.ToString())[3];
            var ids=Parts225(raw,"root-body-lower-floor").Select(int.Parse).ToArray();
            var fields=Parts225(raw,"upper-parent-kneeDeltaM-hipGapM");
            var f=t.IssuedShoe;
            Check.That(ids.SequenceEqual(new[]{t.Source.Root,t.Body,f.Lower,t.Floor}),"same physical chain and floor");
            float hip=Num(fields[3]),knee=BudgetV(fields[2]).magnitude;
            float length=Num(rows.Single(r=>r[0]=="Built")[3].Split('/')[1]);
            // Triangle inequality also covers an off-centre shin COM. Add one micrometre
            // for the six-decimal length printed by the build, without assuming a symmetric shoe.
            double lever=length+.000001+(t.Lower-f.LowerCom).magnitude;
            var q=pose.LowerR*Quaternion.Inverse(f.LowerR);
            double u2=q.x*q.x+q.y*q.y+q.z*q.z;
            double maxShift=2*lever*Math.Sqrt(u2/(u2+q.w*q.w));
            Check.That(hip<.030f && knee+maxShift<.030,"original hip gap and conservative changed-state knee bound");
        }

        private static void Approach237TimingAndCapacity()
        {
            var (_,baseline)=Approach237Edge(Arms.DynamicHipArmB,4208);
            var motor=new Motor(Arms.DynamicHipArmB);
            int limit=BilateralFootTransitionTrace.MaxPerSideKind;
            // One independent timeout followed by one free weak-to-strong edge per synthetic bout.
            int physical=0;
            for(int i=0;i<limit+4;i++)
            {
                int start=20+i*5;
                var t=baseline;var f=t.IssuedShoe;t.Local=start+3;
                Motor.Sample At(int n)
                {
                    var sample=Approach237Sample(baseline,f.Lower);
                    sample.Frame.Local=sample.Frame.Step.Sequence=n;
                    sample.Frame.Source.Sequence=sample.Frame.Step.SourceSequence=n;
                    sample.Frame.Step.FixedTime=sample.Frame.Step.UnscaledTime=sample.Frame.Source.Time=n*.016f;
                    return sample;
                }
                var preview=At(start);preview.Free=false;preview.Preview=start;preview.Authorized=preview.Frame.Floor;
                motor.Read(preview);
                var close=At(start+1);close.Strong=false;close.ClosedPreview=start;motor.Read(close);
                var weak=At(start+2);weak.Strong=false;motor.Read(weak);
                var seed=At(start+3);
                if(i==0) { seed.Frame.Source=weak.Frame.Source;seed.Frame.Step.SourceSequence=seed.Frame.Source.Sequence; }
                if(i==1) { seed.Frame.Source.Sequence++;seed.Frame.Step.SourceSequence++; }
                if(i==2) seed.Frame.Source.Time=weak.Frame.Source.Time+.070f;
                Check.That(motor.Read(seed),"new weak-to-strong opportunity");
                t.Step=f.Step=seed.Frame.Step;t.Source.Clock=f.Source=seed.Frame.Source;t.Entry.Local=f.Local=t.Local;
                var req=motor.Prepare(t,f);
                bool selected=Choose237(req,t,out _);
                Check.That(selected==(i>=3),"keyed short source interval independent of detail capacity");
                req.Finish(selected);if(selected)physical++;
                var weakAgain=At(start+4);weakAgain.Strong=false;
                Check.That(!motor.Read(weakAgain),"no extra slot on the weak edge");
            }
            motor.Seal();var detail=Report237(motor);
            var summary=Records(detail,"RIGHT_APPROACH_ANKLE_SUMMARY_V042370").Single();
            var counts=Parts225(summary,"edges-examined-crossings-observed-applied-omitted");
            Check.That(physical==limit+1 && int.Parse(counts[4])==physical && int.Parse(counts[5])==4 &&
                Records(detail,"RIGHT_APPROACH_ANKLE_WINDOW_V042370").Length==limit,"bounded detail never gates physical decisions");
        }

        private static void Approach237Boundaries()
        {
            var (unlinked,tu)=Approach237Edge(Arms.DynamicHipArmB,4208,false);
            Check.That(unlinked.Prepare(tu,tu.IssuedShoe)==null,"wrong preview authority");
            foreach(string stop in new[]{"conflict","stop","missing","loaded","latched","veto","fault","provenance","next"})
            {
                var (m,t)=Approach237Edge(Arms.DynamicHipArmB,4208);var f=t.IssuedShoe;
                var sample=Approach237Sample(t,f.Lower);
                Check.That(!m.Read(sample),"identical duplicate cannot create an edge");
                if(stop=="loaded")t.Active=true;
                if(stop=="latched")t.NativeDepthLatch=t.Local-1;
                if(stop=="missing")f.Geometry=false;
                var request=m.Prepare(t,f);
                if(stop is "loaded" or "latched" or "missing")
                { Check.That(request==null,"blocked before command: "+stop);continue; }
                if(stop=="conflict") { sample.Frame.Floor++;m.Read(sample); }
                if(stop=="stop")m.Seal();
                if(stop=="next") { sample.Frame.Step.Sequence++;sample.Frame.Local++;m.Read(sample); }
                if(stop=="provenance")
                {
                    f.ApproachPrepared=true;
                    Check.That(Rot.VerifyNative(f)=="PhysicalApproachPreparation","a physically changed ankle cannot be replayed as ordinary");
                    var b=new StringBuilder();new Seq.NativeInput(f).Append(b,4197,true);
                    Check.That(b.ToString().Contains("/physicalApproach237=True"),"archive includes physical command provenance");
                }
                bool applied=Choose237(request,t,out _);
                Check.That(applied==(stop is "fault" or "veto"),"cannot use stale, mismatched, stopped or amended data");
                if(applied)
                {
                    request.Finish(false,writeFault:stop=="fault");
                    Check.That(Report237(m).Contains("/action="+(stop=="fault"?"WriteFailed":"MotorBudgetVeto")+"/"),"read veto separated from pair write failure");
                    Check.That(m.Prepare(t,f)==null,"no retry or second write");
                }
            }
        }

        private static void Approach237History()
        {
            var data=Data("RightApproach236");var edges=data.Where(r=>r[0]=="Edge").ToArray();
            var eligible=edges.Where(r=>{
                var h=Values(Val(r[3],"min-issuedNext-gap-maxAbsRayMm"));
                return Val(r[3],"reject")=="Height" && Motor.Shallow(h[0]*.001f) &&
                    OrdinaryFootEntry.TooDeep(h[1]*.001f) && h[2]*.001f<=RightReleaseDescent.Radius;
            }).ToArray();
            Check.That(edges.Length==175 && edges.Select(r=>r[1]).Distinct().Count()==14 &&
                eligible.Select(r=>r[2]).OrderBy(n=>n).SequenceEqual(new[]{"3310","4208"}),"historical PRE filter before timing veto");
            var loaded=data.Where(r=>r[0]=="Loaded").ToArray();
            Check.That(loaded.Select(r=>r[2]).SequenceEqual(new[]{"2811","4083","4746","5375","5439"}),"native loaded right entries");
            float total=0;
            foreach(var row in loaded)
            {
                var kind=Parts225(row[3],"kind-motion-priorPrecontact");int preview=int.Parse(kind[2]),entry=int.Parse(row[2]);
                Check.That(preview>0 && preview<entry && kind[0]=="Ordinary" && kind[1]=="STEADY" &&
                    Parts225(row[3],"seen-closed-incomplete-nonzero-fullScheduled-joined")[5]=="4","four matched solves per formal control");
                Check.That(!eligible.Any(r=>r[1]==row[1] && int.Parse(r[2])>=preview && int.Parse(r[2])<=entry),"candidate does not intercept successful preview to entry");
                total+=Num(Val(row[3],"joinedSignedNs"));
            }
            Check.Near(total,118.1099f,.001f,"five observed impulse sums in Ns");
        }

        private static void Approach237Ledger()
        {
            foreach(bool match in new[]{true,false})
            {
                var (m,t)=Approach237Edge(Arms.DynamicHipArmB,4208);
                var request=m.Prepare(t,t.IssuedShoe);Check.That(Choose237(request,t,out _),"command chosen");request.Finish(true);
                var entry=Approach237Sample(t,t.IssuedShoe.Lower);
                entry.Frame.Step.Sequence++;entry.Frame.Local++;entry.Free=false;entry.Ordinary=true;entry.Authorized=entry.Frame.Floor;
                m.Read(entry);m.Seal();
                var ledger=new Audit();var f=entry.Frame;
                if(!match)f.Root++;
                var row=new Audit.Step { Frame=f,Formal=true,Authorized=f.Floor,Strong=true,Motion="STEADY",
                    FivePoints=true,Identity=true,Inside=true,LoadsKnown=true,Loads=LeftHandoffAudit.Load.Full,
                    Base="READY",Gate="ADMITTED",Eligible=true,Ready=2 };
                ledger.Pre(row,Audit.Start.Ordinary);ledger.Callback(f,f.Floor,false,"STAY",2.5f);
                row.Frame.Step.Sequence++;row.Frame.Local++;row.Formal=false;row.Life="RELEASE_ON_STRONG_STANCE_EXIT";
                ledger.Pre(row,Audit.Start.None);ledger.Seal();
                var result=Records(Report237(m,ledger),"RIGHT_APPROACH_ANKLE_WINDOW_V042370").Single();
                Check.That(Val(result,"actualOutcome-joined-Ns")==(match?"CLOSED_LOADED_IMPULSE|1|2.5":"NoMatchingLedger|NA|NA"),
                    "real load on same role, clocks, identity and release; a different body root contributes nothing");
            }
        }
    }
}
