using System;
using System.Globalization;
using System.IO;
using System.Linq;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Physics;
using A = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffActuation;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffAudit;
using H = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffHeight;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;

namespace ARL.Contracts
{
    internal static class HandoffPhysicalBrakeContracts
    {
        internal static void Run()
        {
            Check.Run("190 arms select the same height controller, with one bounded signed decision", Selection);
            Check.Run("190 second physical step requires the previous ordinary zero on the right identity", PreviousSolve);
            Check.Run("190 incremental writes respect formal, freshness, peer and load boundaries", Boundaries);
            Check.Run("190 compensation uses the current physical dt, never integrates a measured pose twice", VariableTime);
            Check.Run("190 physical owner commits once and preserves native uncertainty", Commit);
            Check.Run("190 physical window score requires a closed native impulse after the brake", Ledger);
            Check.Run("190 real command path replays five 189 windows and both native positive controls", History);
        }

        private sealed class Port : A.ITethers
        {
            internal int LowerCalls,FootCalls;
            internal float LowerTotal,FootTotal;
            internal bool FailFoot;
            public void AddLower(Vector3 delta) { LowerCalls++; LowerTotal+=delta.y; }
            public void AddFoot(Vector3 delta)
            {
                FootCalls++;
                if (FailFoot) throw new InvalidOperationException();
                FootTotal+=delta.y;
            }
        }

        private static Audit.Row Row(Frame f,Audit.Phase phase,int origin,Vector3 free)
        {
            var r=HandoffHeightContracts.Row(f,phase,origin);
            r.HasLiveLoad=phase!=Audit.Phase.Retained;
            r.Height.FreeDelta=free;
            return r;
        }

        private static (A owner, Audit.Row ordinary, Port port) Start(A.Mode mode,Vector3 free)
        {
            var owner=new A(); var port=new Port(); var f=LeftReleaseContactContracts.Sample();
            var prep=Row(f,Audit.Phase.Retained,f.Local,Vector3.zero);
            var d=owner.Visit(prep,mode,port);
            Check.That(d.State==A.Result.Unchanged && !d.BrakeEvaluated,"common zero retained command");
            var h=Row(LeftReleaseContactContracts.Next(f),Audit.Phase.Ordinary,f.Local,free);
            return (owner,h,port);
        }

        private static void Selection()
        {
            Check.That(A.ForArm(PelvisDynamicReceiverIsolation.DynamicHipArmA)==A.Mode.HeightBrakeAndRadial &&
                A.ForArm(PelvisDynamicReceiverIsolation.DynamicHipArmB)==A.Mode.HeightBrakeAndRadial &&
                A.ForArm("unrelated")==A.Mode.ReadOnly,"actual arm selectors");
            var free=new Vector3(.003f,-.008f,0f);
            foreach (var mode in new[]{A.Mode.Height,A.Mode.HeightAndBrake})
            {
                var s=Start(mode,free); var r=s.ordinary; var d=s.owner.Visit(r,mode,s.port);
                bool live=mode==A.Mode.HeightAndBrake;
                Check.That(d.Decision==LeftHandoffBrake.Decision.Brake && d.BrakeEvaluated && d.CommittedBrake==live,"same trigger, single treatment");
                Check.That(s.port.LowerCalls==(live ? 1 : 0) && s.port.FootCalls==0,"real port receives the incremental write only in B");
                Check.Near(d.FinalGap.magnitude,live ? .00474f : free.magnitude,.00000002f,"physical goal");
                Check.That(d.FootNet.y==0f && d.KneeNet.x==0f && d.KneeNet.z==0f,"shoe and tangential authority");
            }
            foreach (var x in new[]{.004735f,.004745f,.0048f,.0051f})
            {
                var s=Start(A.Mode.HeightAndBrake,new Vector3(x,-.008f,0f));
                var d=s.owner.Visit(s.ordinary,A.Mode.HeightAndBrake,s.port);
                if (x<=H.GuardGap)
                    Check.Near(d.FinalGap.magnitude,x<=LeftHandoffBrake.PhysicalAim ? .00474f : .00475f,1e-7f,"inner aim only when horizontally feasible");
                else Check.That(!d.CommittedBrake && s.port.LowerCalls==0 && d.Decision==(x>.005f ?
                    LeftHandoffBrake.Decision.HorizontalHard : LeftHandoffBrake.Decision.HorizontalReserve),"horizontal-only veto");
            }
            var inside=Start(A.Mode.HeightAndBrake,Vector3.up*-.004745f);
            var hold=inside.owner.Visit(inside.ordinary,A.Mode.HeightAndBrake,inside.port);
            Check.That(hold.Decision==LeftHandoffBrake.Decision.Hold && !hold.CommittedBrake,"inner target does not widen trigger");
            var cap=Start(A.Mode.HeightAndBrake,Vector3.up*-.016f); var c=cap.ordinary;
            c.Height.Knee.Raw=c.Height.Knee.Issued=new Vector3(59.8f,0f,0f);
            var bounded=cap.owner.Visit(c,A.Mode.HeightAndBrake,cap.port);
            Check.That(bounded.Decision==LeftHandoffBrake.Decision.BrakeLimited && bounded.CommittedBrake &&
                bounded.KneeNet.magnitude<=60.00001f && bounded.FinalGap.magnitude>H.GuardGap,"limited request cannot spend tangential room twice");
            var hard=Start(A.Mode.HeightAndBrake,Vector3.up*-.031f);
            Check.That(hard.owner.Visit(hard.ordinary,A.Mode.HeightAndBrake,hard.port).State==A.Result.HardGap &&
                hard.port.LowerCalls==0,"foreign hard-gap branch is not repaired into eligibility");
        }

        private static void PreviousSolve()
        {
            foreach (string kind in new[]{"zero","missing","wrong_floor","wrong_step","wrong_source","wrong_body","preview","exit","unread","nonzero","cancelled"})
            {
                var s=Start(A.Mode.HeightAndBrake,Vector3.up*-.009f); var h=s.ordinary;
                var first=s.owner.Visit(h,A.Mode.HeightAndBrake,s.port); Check.That(first.CommittedBrake,"H is prospective");
                var f=h.Frame; int floor=f.Floor;
                if (kind=="wrong_floor") floor++;
                if (kind=="wrong_step") f.Step.Sequence++;
                if (kind=="wrong_body") f.Body++;
                if (kind=="wrong_source") f.Source.Sequence++;
                if (kind!="missing") s.owner.ObserveCallback(f,floor,kind=="preview","STAY",
                    kind=="unread" ? float.NaN : kind=="nonzero" || kind=="cancelled" ? 1f : 0f);
                if (kind=="exit") s.owner.ObserveCallback(f,floor,false,"EXIT",float.NaN);
                if (kind=="cancelled") s.owner.ObserveCallback(f,floor,false,"STAY",-1f);
                var next=Row(LeftReleaseContactContracts.Next(h.Frame),Audit.Phase.Formal,h.Origin,Vector3.up*-.009f);
                var d=s.owner.Visit(next,A.Mode.HeightAndBrake,s.port);
                bool clean=kind=="zero";
                Check.That(d.Planned && d.BrakeEvaluated==clean && d.PreviousOrdinaryZero==clean && d.CarriedBrake==clean,
                    "only the closed zero solve carries into the incremental policy "+kind);
                if (!clean) Check.That(d.ParentComp==0f && d.KneeNet.y==d.UnbrakedY,"common live height path survives declined extra "+kind);
                next.Frame=LeftReleaseContactContracts.Next(next.Frame);
                Check.That(s.owner.Visit(next,A.Mode.HeightAndBrake,s.port).State==A.Result.Finished,"H+2 does not own a command");
            }
            var at=Start(A.Mode.HeightAndBrake,Vector3.zero);
            var entry=at.ordinary; at.owner.Visit(entry,A.Mode.HeightAndBrake,at.port);
            at.owner.ObserveCallback(entry.Frame,entry.Frame.Floor,false,"ENTER",0f);
            var f1=LeftReleaseContactContracts.Next(entry.Frame);
            var second=Row(f1,Audit.Phase.Formal,entry.Origin,Vector3.up*-.008f);
            Check.That(at.owner.Visit(second,A.Mode.HeightAndBrake,at.port).CommittedBrake,"valid first trigger directly at H+1");
            at=Start(A.Mode.HeightAndBrake,Vector3.up*-.009f);entry=at.ordinary;entry.HasLiveLoad=false;
            Check.That(!at.owner.Visit(entry,A.Mode.HeightAndBrake,at.port).BrakeEvaluated && at.port.LowerCalls==0,"no unbound formal receipt");
        }

        private static void Boundaries()
        {
            foreach (string kind in new[]{"recovery","already_loaded","partial_load","other_floor","stale","peer","hip_budget","five_points","not_strong","pulse"})
            {
                var s=Start(A.Mode.HeightAndBrake,Vector3.up*-.010f);
                var h=s.ordinary;
                switch (kind)
                {
                    case "recovery": h.Phase=Audit.Phase.Recovery; break;
                    case "already_loaded": h.HasLiveLoad=h.LiveLoaded=h.GateEligible=true; h.Loads=Audit.Load.Full; break;
                    case "partial_load": h.Loads|=Audit.Load.Foot; break;
                    case "other_floor": h.Authorized++; break;
                    case "stale": h.Frame.Age=1f; break;
                    case "peer": h.Height.Right.Foot.Precontact=true; break;
                    case "hip_budget": h.Height.Hips.LeftRatio=1.3f; break;
                    case "five_points": h.Height.State=H.Status.FivePoints; break;
                    case "not_strong": h.Strong=false; break;
                    case "pulse": h.Height.State=H.Status.Pulse; break;
                }
                var d=s.owner.Visit(h,A.Mode.HeightAndBrake,s.port);
                Check.That(!d.Planned && !d.CommittedBrake && s.port.LowerCalls==0 && s.port.FootCalls==0,"outside physical brake scope "+kind);
            }
        }

        private static void VariableTime()
        {
            var s=Start(A.Mode.HeightAndBrake,new Vector3(.003f,-.008f,0f));
            var a=Start(A.Mode.Height,new Vector3(.003f,-.008f,0f));
            var h=s.ordinary; h.Height.Knee.Drag=2f;
            var da=a.owner.Visit(h,A.Mode.Height,a.port); var db=s.owner.Visit(h,A.Mode.HeightAndBrake,s.port);
            var shadow=h; shadow.Actuation=da;
            Check.That(LeftHandoffBrake.Issue(shadow,default,out var t0,LeftHandoffBrake.PhysicalAim)==LeftHandoffBrake.Status.Complete,"independent propagation");
            Check.Near(db.KneeNet.y,t0.KneeY,.00003f,"first solve agrees with conditioned replay");
            s.owner.ObserveCallback(h.Frame,h.Frame.Floor,false,"STAY",0f); a.owner.ObserveCallback(h.Frame,h.Frame.Floor,false,"STAY",0f);
            var h1=Row(LeftReleaseContactContracts.Next(h.Frame,.013f),Audit.Phase.Formal,h.Origin,new Vector3(.002f,-.012f,0f));
            h1.Height.Knee.Drag=1.5f; h1.Height.Ankle.Drag=.75f;
            h1.Height.FreeSole=.003f; h1.Height.FreeProjected=.005f;
            da=a.owner.Visit(h1,A.Mode.Height,a.port); h1.Actuation=da;
            Check.That(LeftHandoffBrake.Issue(h1,t0,out var t1,LeftHandoffBrake.PhysicalAim)==LeftHandoffBrake.Status.Complete,"two-step oracle");
            var live=HandoffActuationContracts.Live(h1,new H.Trial { Lower=t0.Lower,PreviousLowerDeltaV=t0.DeltaV });
            db=s.owner.Visit(live,A.Mode.HeightAndBrake,s.port);
            Check.That(db.CarriedBrake && db.Planned,"accepted current PRE");
            Check.Near(db.KneeNet.y,t1.KneeY,.00008f,"no double integration");
            Check.Near(db.FootNet.y,da.FootNet.y,.00008f,"shoe net conserved with changed parent feed-forward");
            Check.Near(db.ParentComp-da.ParentComp,t1.ParentComp,.00008f,"true second dt");
        }

        private static void Commit()
        {
            var s=Start(A.Mode.HeightAndBrake,Vector3.up*-.012f); var h=s.ordinary;
            h.Height.FreeSole=.004f; h.Height.FreeProjected=.007f;
            s.port.FailFoot=true;
            var fault=s.owner.Visit(h,A.Mode.HeightAndBrake,s.port);
            Check.That(fault.State==A.Result.WriteFault && !fault.CommittedBrake && !fault.Safe &&
                s.port.LowerCalls==2 && s.port.LowerTotal==0f && s.port.FootCalls==1,"undo only returned Lower call");
            Check.That(s.owner.Visit(h,A.Mode.HeightAndBrake,s.port).State==fault.State && s.port.LowerCalls==2,"no retry after partial write");
            s=Start(A.Mode.HeightAndBrake,Vector3.up*-.012f); h=s.ordinary;
            var committed=s.owner.Visit(h,A.Mode.HeightAndBrake,s.port);
            var publish=s.owner.MarkPublishFault();
            Check.That(committed.CommittedBrake && publish.CommittedBrake && publish.KneeNet.y==committed.KneeNet.y &&
                !publish.Safe && s.owner.AlreadyVisited(h.Frame.Step,out var state) && !A.SafeResult(state),"publish failure retains actual native writes");
            Check.That(s.owner.Visit(h,A.Mode.HeightAndBrake,s.port).State==A.Result.PublishFault && s.port.LowerCalls==1,"repeat cannot return success after failed publication");
        }

        private static string Score(bool includeClosingStep)
        {
            var s=Start(A.Mode.HeightAndBrake,Vector3.up*-.012f); var h=s.ordinary; int o=h.Origin;
            var audit=new Audit(true); var f=LeftReleaseContactContracts.Sample();
            var prep=Row(f,Audit.Phase.Proposal,o,Vector3.zero);
            audit.Pre(prep); audit.Confirm(f.Step,true);
            audit.Pre(h); var first=s.owner.Visit(h,A.Mode.HeightAndBrake,s.port);
            audit.AttachPhysical(h.Frame.Step,h.Height,first);
            s.owner.ObserveCallback(h.Frame,h.Frame.Floor,false,"STAY",0f);
            audit.Callback(h.Frame,h.Frame.Floor,false,"STAY",0f);
            f=LeftReleaseContactContracts.Next(h.Frame); var next=Row(f,Audit.Phase.Formal,o,Vector3.zero);
            audit.Pre(next); var carried=s.owner.Visit(next,A.Mode.HeightAndBrake,s.port);
            audit.AttachPhysical(f.Step,next.Height,carried); audit.Callback(f,f.Floor,false,"STAY",0f);
            f=LeftReleaseContactContracts.Next(f); var endpoint=Row(f,Audit.Phase.Formal,o,Vector3.zero);
            endpoint.LiveLoaded=endpoint.GateEligible=true; endpoint.Loads=Audit.Load.Full;
            audit.Pre(endpoint); audit.Callback(f,f.Floor+1,false,"STAY",500f); audit.Callback(f,f.Floor,false,"STAY",.6f);
            if (includeClosingStep) audit.Pre(Row(LeftReleaseContactContracts.Next(f),Audit.Phase.Boundary,o,Vector3.zero));
            return audit.Seal();
        }

        private static void Ledger()
        {
            var text=Score(true);
            Check.That(text.Contains("BRAKE_LIVE_V041900") && text.Contains("/directBrakeCommitted=True") &&
                text.Contains("/previousOrdinaryZero-carried=True|True"),"measured actions in STOP ledger");
            Check.That(text.Contains("windowsTriggered-directWrite-closedJoined-closedJoinedAfterWrite=1|1|1|1"),"correct floor and interval");
            Check.That(Score(false).Contains("windowsTriggered-directWrite-closedJoined-closedJoinedAfterWrite=1|1|0|0"),"open final solve does not count as closed contact");
        }

        private static float Number(string s) => float.Parse(s,CultureInfo.InvariantCulture);
        private static float[] Numbers(string s) => s.Split('|').Select(Number).ToArray();
        private static Vector3 Vec(float[] numbers,int i=0) => new Vector3(numbers[i],numbers[i+1],numbers[i+2]);

        internal static Audit.Row Recorded(string[] fields)
        {
            int origin=int.Parse(fields[0]), local=int.Parse(fields[1]), shared=int.Parse(fields[2]), source=int.Parse(fields[3]);
            float dt=Number(fields[4])*.001f;
            var f=LeftReleaseContactContracts.Sample(local,shared,source,dt:dt);
            f.Step.FixedTime=f.Step.UnscaledTime=shared*dt; f.Age=Number(fields[5])*.001f;
            var phase=Enum.Parse<Audit.Phase>(fields[6]); var r=Row(f,phase,origin,Vector3.zero);
            r.Geometry=fields[7]; r.Min=Number(fields[8])*.001f; r.Pred=Number(fields[9])*.001f;
            r.Delta=Vec(Numbers(fields[10]))*.001f; r.Loads=(Audit.Load)int.Parse(fields[11]);
            r.LiveLoaded=r.GateEligible=r.Loads==Audit.Load.Full; r.Gate=fields[19];
            if (fields[14]=="NA") { r.Height.State=H.Status.Endpoint; return r; }
            var bases=Numbers(fields[14]); var nets=Numbers(fields[15]); var heights=Numbers(fields[16]);
            r.Height.Knee.Kp=r.Height.Ankle.Kp=400f; r.Height.Knee.Kd=r.Height.Ankle.Kd=40f;
            r.Height.Knee.Drag=r.Height.Ankle.Drag=.25f;
            r.Height.Knee.Raw=r.Height.Knee.Issued=Vec(bases);
            r.Height.Ankle.Raw=r.Height.Ankle.Issued=Vec(bases,3);
            float response=(1f-.25f*dt)*dt*dt;
            // Invert the same-step signed foot amendment from its prospective receipt.
            // No next measured position is used to reconstruct a prospective input.
            float dy=(nets[4]-bases[4])*response;
            r.Height.FreeSole=heights[0]*.001f-dy; r.Height.FreeProjected=heights[1]*.001f-2f*dy;
            if (phase==Audit.Phase.Retained)
            {
                // Only the applied common commands survive in retained rows. Use an
                // equivalent warm-up input to reproduce those commands and the parent state.
                // These constructed retained ankle vectors are not historical measurements.
                float lift=nets[1]-bases[1];
                r.Height.FreeDelta.y=r.Height.FreeSole+(lift==0f ? 0f : H.GuardGap+response*lift);
            }
            else
            {
                r.Height.FreeDelta=Vec(Numbers(fields[17]))*.001f; r.Height.FreeKnee=Vec(Numbers(fields[18]))*.001f;
            }
            return r;
        }

        private static void History()
        {
            using var stream=typeof(HandoffPhysicalBrakeContracts).Assembly.GetManifestResourceStream("ARL.Contracts.LeftHandoff189");
            using var reader=new StreamReader(stream);
            var all=reader.ReadToEnd().Split('\n',StringSplitOptions.RemoveEmptyEntries)
                .Where(line=>char.IsDigit(line[0])).Select(line=>line.Split('\t')).ToArray();
            int retained=0, formal=0, nativeSteps=0, nativeWindows=0, direct=0, carried=0, conditionalStrict=0;
            foreach (var window in all.GroupBy(r=>int.Parse(r[0])))
            {
                int h=window.Where(r=>r[6]=="Ordinary").Select(r=>int.Parse(r[1])).Single();
                var a=new A(); var b=new A(); var pa=new Port(); var pb=new Port();
                H.Trial relative=default;
                bool joined=false,strict=true;
                foreach (var f in window)
                {
                    var r=Recorded(f); int j=r.Frame.Local-h; float dt=r.Frame.Step.Dt;
                    if (j<0) retained++; else formal++;
                    var callbacks=Numbers(f[12]);
                    if (r.Loads==Audit.Load.Full && callbacks[3]>0f) { nativeSteps++; joined=true; }
                    if (j==1 || j==2)
                    {
                        var candidate=r.Delta+Vector3.up*(relative.Foot.Y-relative.Lower.Y);
                        strict &= candidate.magnitude<=H.GuardGap && r.Min>=0f && r.Min<=.002f && r.Pred>=0f && r.Pred<=.002f;
                        if (window.Key==3436) Check.Near(candidate.magnitude*1000f,j==1 ? 4.74009f : 3.53621f,.0004f,"measured geometry under the conditional translation model");
                    }
                    if (j>1)
                    {
                        Check.That(a.Visit(r,A.Mode.Height,pa).State==A.Result.Finished && b.Visit(r,A.Mode.HeightAndBrake,pb).State==A.Result.Finished,
                            "no 190 writes past H+1");
                        continue;
                    }
                    var live=j==1 ? HandoffActuationContracts.Live(r,relative) : r;
                    var baseCmd=a.Visit(r,A.Mode.Height,pa); var trial=b.Visit(live,A.Mode.HeightAndBrake,pb);
                    Check.That(baseCmd.Planned && trial.Planned && baseCmd.Safe && trial.Safe,"captured live entry "+window.Key+"/"+j);
                    var net=Numbers(f[15]);
                    Check.Near((baseCmd.KneeNet-Vec(net)).magnitude,0f,.00010f,"A replays the 189 B Lower net");
                    Check.Near((baseCmd.FootNet-Vec(net,3)).magnitude,0f,.00015f,"A replays the 189 B Foot net");
                    Check.Near((trial.FootNet-baseCmd.FootNet).magnitude,0f,.0001f,"unchanged shoe net on the conditioned plant");
                    Check.That(trial.KneeNet.magnitude<=60.00001f && trial.FootNet.magnitude<=60.00001f &&
                        trial.KneeNet.x==baseCmd.KneeNet.x && trial.KneeNet.z==baseCmd.KneeNet.z,"actual vectors respect existing balls");
                    if (window.Key!=3436 || j<0) Check.That(trial.KneeNet.y==baseCmd.KneeNet.y && !trial.CommittedBrake,
                        "identical actual commands on positive and horizontal controls");
                    if (trial.CommittedBrake) { direct++; Check.That(window.Key==3436 && j==0,"one direct brake"); }
                    if (trial.CarriedBrake) { carried++; Check.That(window.Key==3436 && j==1,"one completed prior response"); }
                    if (j==0 || j==1)
                    {
                        float delta=trial.KneeNet.y-baseCmd.KneeNet.y;
                        if (window.Key==3436) Check.Near(delta,j==0 ? -6.80438f : 5.27024f,.001f,"signed direct and subsequent native feedback");
                        var before=relative.Lower;
                        relative.Lower=before.Advance(delta,dt,1f-r.Height.Knee.Drag*dt);
                        relative.Foot=relative.Foot.Advance(trial.FootNet.y-baseCmd.FootNet.y,dt,1f-r.Height.Ankle.Drag*dt);
                        relative.PreviousLowerDeltaV=relative.Lower.V-before.V;
                        Check.That(callbacks[0]+callbacks[1]>0f && callbacks[2]==0f && callbacks[3]==0f && callbacks[4]==0f,
                            "preceding solve actually reported readable zero");
                        a.ObserveCallback(r.Frame,r.Frame.Floor,false,"STAY",0f);
                        b.ObserveCallback(r.Frame,r.Frame.Floor,false,"STAY",0f);
                    }
                }
                if (strict) conditionalStrict++;
                if (joined) nativeWindows++;
                Check.That(joined==(window.Key==4245 || window.Key==5126),"observed native positive controls");
                Check.That(strict==(joined || window.Key==3436),"189 data and controlled replay have distinct windows");
            }
            Check.That(retained==62 && formal==34 && nativeWindows==2 && nativeSteps==5 &&
                direct==1 && carried==1 && conditionalStrict==3,"full 189 exposure and positive/negative controls");
        }
    }
}
