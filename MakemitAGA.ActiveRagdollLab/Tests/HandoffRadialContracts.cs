using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Physics;
using A = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffActuation;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffAudit;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;

namespace ARL.Contracts
{
    internal static class HandoffRadialContracts
    {
        private const A.Mode Control=A.Mode.HeightAndBrake, Trial=A.Mode.HeightBrakeAndRadial;

        internal static void Run()
        {
            Check.Run("191 nearest admissible shin vector, no partial or out-of-budget radial write", Selection);
            Check.Run("191 H+1 vector compensation requires the closed same-foot and same-floor ordinary solve", Continuation);
            Check.Run("191 vector commit, inverse and publication receipts preserve the entire delta", Commit);
            Check.Run("191 observed radial writes and native load use distinct closed-solve counters", Ledger);
            Check.Run("191 command path replays both 190 runs, four missed windows and six native positives", () => History(190));
            Check.Run("191 five 189 windows cover two second-step horizontal rejections and the vertical control", () => History(189));
        }

        private sealed class Port : A.ITethers
        {
            internal Vector3 Lower, Foot;
            internal int LowerCalls, FootCalls;
            internal bool FailFoot, FailUndo;
            public void AddLower(Vector3 delta)
            {
                LowerCalls++;
                if (FailUndo && LowerCalls==2) throw new InvalidOperationException();
                Lower+=delta;
            }
            public void AddFoot(Vector3 delta)
            {
                FootCalls++;
                if (FailFoot) throw new InvalidOperationException();
                Foot+=delta;
            }
        }

        private static Audit.Row Prepare(Frame frame,Audit.Phase phase,int origin)
        {
            var r=HandoffHeightContracts.Row(frame,phase,origin);
            r.HasLiveLoad=phase!=Audit.Phase.Retained;
            r.Height.FreeDelta=Vector3.zero;
            r.Height.FreeFootprint=Interior();
            return r;
        }
        private static FootBoxGeometry.PlanarFootprint Interior() =>
            FootBoxGeometry.Footprint(Vector3.zero,Quaternion.identity,Vector3.zero,
                new Vector3(.05f,.03f,.12f),Vector3.zero,new Vector3(1f,.1f,1f));

        private static (A,Port,Audit.Row) Start(A.Mode mode,Vector3 gap)
        {
            var owner=new A(); var port=new Port(); var f=LeftReleaseContactContracts.Sample();
            var prep=Prepare(f,Audit.Phase.Retained,f.Local);
            Check.That(owner.Visit(prep,mode,port).State==A.Result.Unchanged,"quiet retained setup");
            var h=Prepare(LeftReleaseContactContracts.Next(f),Audit.Phase.Ordinary,f.Local);
            h.Height.FreeDelta=gap;
            return (owner,port,h);
        }

        private static void Selection()
        {
            var gap=new Vector3(.006f,-.004f,-.003f);
            foreach (var mode in new[]{Control,Trial})
            {
                var (owner,port,h)=Start(mode,gap);
                var d=owner.Visit(h,mode,port);
                Check.That(d.Radial==A.RadialDecision.Available &&
                    d.CommittedRadial==(mode==Trial) && !d.CommittedBrake,"only B writes horizontal candidate");
                var target=mode==Trial ? gap.normalized*LeftHandoffBrake.PhysicalAim : gap;
                Check.Near((d.FinalGap-target).magnitude,0f,2e-8f,"shortest displacement along the original 3D gap");
                Check.That(port.Lower.Equals(d.KneeNet-d.KneeBase) && d.FootNet.Equals(d.FootBase),"one measured shin vector, same shoe");
            }
            foreach (var input in new[]{new Vector3(.00475f,-.003f,0f),new Vector3(0f,-.01f,0f)})
            {
                var (owner,port,h)=Start(Trial,input);
                var d=owner.Visit(h,Trial,port);
                Check.That(d.Radial==A.RadialDecision.None && d.CommittedBrake,"existing vertical branch owns the boundary and interior");
            }
            foreach (var kind in new[]{"stale","floor","identity","strong","halfLoad","hip","hardAnkle"})
            {
                var (owner,port,h)=Start(Trial,gap);
                switch (kind)
                {
                    case "stale": h.Frame.Age=1f; break;
                    case "floor": h.Authorized++; break;
                    case "identity": h.Height.Foot++; break;
                    case "strong": h.Strong=false; break;
                    case "halfLoad": h.Loads|=Audit.Load.Lower; break;
                    case "hip": h.Height.Hips.LeftRatio=1.2f; break;
                    case "hardAnkle": h.Delta=Vector3.right*.031f; break;
                }
                var d=owner.Visit(h,Trial,port);
                Check.That(!d.Planned && d.Radial==A.RadialDecision.None && port.LowerCalls+port.FootCalls==0,
                    "existing admission and identity guards precede the radial proposal: "+kind);
            }
            foreach (bool cap in new[]{true,false})
            {
                var (owner,port,h)=Start(Trial,Vector3.right*.009f);
                if (cap) h.Height.Knee.Raw=h.Height.Knee.Issued=Vector3.right*59f;
                else h.Height.FreeKnee=Vector3.right*.028f;
                var d=owner.Visit(h,Trial,port);
                Check.That(d.Planned && d.Radial==(cap ? A.RadialDecision.KneeBudget : A.RadialDecision.KneeHardGap) &&
                    !d.CommittedRadial && port.LowerCalls==0 && d.FinalGap.Equals(d.UnbrakedGap),"infeasible candidate preserves full baseline plan");
            }
        }

        private static void Continuation()
        {
            foreach (var kind in new[]{"zero","missing","wrongFloor","wrongBody","exit","unread","nonzero","edge","missingFootprint","shoeCap","loaded","peer"})
            {
                var (owner,port,h)=Start(Trial,new Vector3(.009f,-.003f,.004f));
                var first=owner.Visit(h,Trial,port);
                Check.That(first.CommittedRadial,"seed radial write");
                if (kind!="missing")
                {
                    var f=h.Frame; if (kind=="wrongBody") f.Body++;
                    owner.ObserveCallback(f,h.Frame.Floor+(kind=="wrongFloor" ? 1 : 0),false,"STAY",
                        kind=="unread" ? float.NaN : kind=="nonzero" ? .01f : 0f);
                    if (kind=="exit") owner.ObserveCallback(f,h.Frame.Floor,false,"EXIT",float.NaN);
                }
                var next=Prepare(LeftReleaseContactContracts.Next(h.Frame,.013f),Audit.Phase.Formal,h.Origin);
                next.Height.FreeDelta=new Vector3(.008f,-.002f,.003f);
                if (kind=="edge")
                    next.Height.FreeFootprint=FootBoxGeometry.Footprint(new Vector3(-.95f,0f,0f),Quaternion.identity,
                        Vector3.zero,new Vector3(.05f,.03f,.12f),Vector3.zero,new Vector3(1f,.1f,1f));
                if (kind=="missingFootprint") next.Height.FreeFootprint=default;
                if (kind=="shoeCap") next.Height.Ankle.Raw=next.Height.Ankle.Issued=Vector3.right*-59f;
                if (kind=="loaded") next.Loads=Audit.Load.Full;
                if (kind=="peer") next.Height.Right.Foot.Precontact=true;
                var before=port.LowerCalls; var d=owner.Visit(next,Trial,port);
                if (kind=="zero")
                {
                    float dt=h.Frame.Step.Dt;
                    var velocity=first.RadialAmendment*(dt*(1f-h.Height.Knee.Drag*dt));
                    var comp=next.Height.Ankle.Kp*(velocity*dt)+next.Height.Ankle.Kd*velocity+velocity/next.Frame.Step.Dt;
                    Check.That(d.CarriedRadial && d.Planned && d.PreviousOrdinaryZero && !d.CarriedBrake,"authorized vector carry");
                    Check.Near(d.FootNet.x,next.Height.Ankle.Issued.x-comp.x,.0002f,"X parent compensation uses the new fixed dt");
                    Check.Near(d.FootNet.z,next.Height.Ankle.Issued.z-comp.z,.0002f,"Z parent compensation");
                    var actual=next.Height.FreeDelta+(d.FootNet-d.FootBase)*
                        ((1f-next.Height.Ankle.Drag*next.Frame.Step.Dt)*next.Frame.Step.Dt*next.Frame.Step.Dt)-
                        (d.KneeNet-d.KneeBase)*((1f-next.Height.Knee.Drag*next.Frame.Step.Dt)*next.Frame.Step.Dt*next.Frame.Step.Dt);
                    Check.Near((actual-d.FinalGap).magnitude,0f,1e-7f,"fresh PRE plus only this solve's net force changes");
                }
                else if (kind=="edge" || kind=="missingFootprint" || kind=="shoeCap" || kind=="loaded" || kind=="peer")
                    Check.That(!d.Planned && !d.CommittedRadial && port.LowerCalls==before &&
                        !d.UsedRadialCarry && d.State==(kind=="edge" || kind=="missingFootprint" ? A.Result.ShoeFootprint : kind=="shoeCap" ? A.Result.NativeClamp :
                            kind=="loaded" ? A.Result.NativeLoad : A.Result.PeerActive),"guard before either write: "+kind);
                else Check.That(!d.PreviousOrdinaryZero && !d.CarriedRadial && !d.CommittedRadial &&
                    d.Radial==A.RadialDecision.None && d.FootNet.x==d.FootBase.x && d.FootNet.z==d.FootBase.z,"no carry or second trigger: "+kind);
            }
        }

        private static void Commit()
        {
            foreach (bool failedUndo in new[]{false,true})
            {
                var (owner,port,h)=Start(Trial,new Vector3(-.009f,-.001f,.003f));
                h.Height.FreeSole=.004f; h.Height.FreeProjected=.007f;
                port.FailFoot=true; port.FailUndo=failedUndo;
                var d=owner.Visit(h,Trial,port);
                Check.That(d.State==(failedUndo ? A.Result.RollbackFault : A.Result.WriteFault) &&
                    !d.CommittedRadial && !d.Safe && port.LowerCalls==2 && port.FootCalls==1 &&
                    (failedUndo || port.Lower.Equals(Vector3.zero)),"both planar components undone when possible");
                Check.That(owner.Visit(h,Trial,port).State==d.State && port.LowerCalls==2,"same solve never retries a partial write");
            }
            var (done,success,row)=Start(Trial,new Vector3(.007f,-.004f,-.003f));
            var issued=done.Visit(row,Trial,success);
            var fault=done.MarkPublishFault();
            Check.That(issued.CommittedRadial && fault.CommittedRadial && fault.KneeNet.Equals(issued.KneeNet) &&
                done.Visit(row,Trial,success).State==A.Result.PublishFault && success.LowerCalls==1,"accepted force survives failed publication");
        }

        private static void Ledger()
        {
            foreach (var mode in new[]{Control,Trial})
            foreach (var ending in new[]{"full","collider","wrongFloor","open"})
            {
                var (owner,port,h)=Start(mode,new Vector3(.007f,-.003f,0f));
                var audit=new Audit(true); int o=h.Origin;
                var f=LeftReleaseContactContracts.Sample();
                audit.Pre(Prepare(f,Audit.Phase.Proposal,o)); audit.Confirm(f.Step,true);
                audit.Pre(h); var d=owner.Visit(h,mode,port);
                audit.AttachPhysical(h.Frame.Step,h.Height,d);
                audit.Callback(h.Frame,h.Frame.Floor,false,"STAY",0f);
                f=LeftReleaseContactContracts.Next(h.Frame);
                audit.Pre(Prepare(f,Audit.Phase.Formal,o)); audit.Callback(f,f.Floor,false,"STAY",0f);
                f=LeftReleaseContactContracts.Next(f); var loaded=Prepare(f,Audit.Phase.Formal,o);
                if (ending!="collider") { loaded.Loads=Audit.Load.Full; loaded.LiveLoaded=loaded.GateEligible=true; }
                audit.Pre(loaded); audit.Callback(f,f.Floor+(ending=="wrongFloor" ? 1 : 0),false,"STAY",.5f);
                if (ending!="open") audit.Pre(Prepare(LeftReleaseContactContracts.Next(f),Audit.Phase.Boundary,o));
                string expected="1|1|"+(mode==Trial ? "1" : "0")+"|0|"+(mode==Trial && ending=="full" ? "1" : "0");
                Check.That(audit.Seal().Contains("/windowsExposed-feasible-direct-carried-closedJoinedAfterRadial="+expected),
                    "candidate, physical write and later closed authorized impulse: "+mode+"/"+ending);
            }
        }

        private static float F(string text) => float.Parse(text,CultureInfo.InvariantCulture);
        private static Vector3 Vector(string text,int index=0)
        {
            var v=text.Split('|');
            return new Vector3(F(v[index]),F(v[index+1]),F(v[index+2]));
        }

        // Conditional plant relative to the recorded trajectory. The next measured pose
        // is used for scoring, never as an input to the preceding command.
        private struct Plant
        {
            internal Vector3 Lower, Velocity, PreviousDv, Foot, FootVelocity;
            internal Audit.Row Apply(Audit.Row r)
            {
                var k=r.Height.Knee; var a=r.Height.Ankle; float dt=r.Frame.Step.Dt;
                var dk=-k.Kp*Lower-k.Kd*Velocity;
                var da=a.Kp*(Lower-Foot)+a.Kd*(Velocity-FootVelocity)+PreviousDv/dt;
                k.Raw+=dk; k.Issued=k.Raw; a.Raw+=da; a.Issued=a.Raw;
                r.Height.Knee=k; r.Height.Ankle=a;
                var lowerNext=Lower+(Velocity+dk*dt)*((1f-k.Drag*dt)*dt);
                var footV=(FootVelocity+da*dt)*(1f-a.Drag*dt);
                var footNext=Foot+footV*dt;
                r.Height.KneeGap+=Lower; r.Delta+=Foot-Lower;
                r.Min+=Foot.y; r.Pred+=Foot.y+FootVelocity.y*dt;
                r.Height.FreeKnee+=lowerNext; r.Height.FreeDelta+=footNext-lowerNext;
                r.Height.FreeSole+=footNext.y; r.Height.FreeProjected+=footNext.y+footV.y*dt;
                return r;
            }

            internal void Advance(in Audit.Row r,Vector3 lowerDelta,Vector3 footDelta)
            {
                float dt=r.Frame.Step.Dt;
                var v=(Velocity+lowerDelta*dt)*(1f-r.Height.Knee.Drag*dt);
                PreviousDv=v-Velocity; Velocity=v; Lower+=v*dt;
                FootVelocity=(FootVelocity+footDelta*dt)*(1f-r.Height.Ankle.Drag*dt); Foot+=FootVelocity*dt;
            }
        }

        private static Audit.Row Recorded(string[] fields)
        {
            // 190 B lacks numeric prospective knee vectors. Use the observed run-wide
            // peak as an equivalent hard-gate fixture and check the orientation-free
            // triangle bound separately. The runtime always reads the actual vectors.
            var f=fields;
            if (fields[17]!="NA" && fields[18]=="NA")
            {
                f=(string[])fields.Clone();
                float dt=F(f[4])*.001f;
                float lift=(Vector(f[15]).y-Vector(f[14]).y)*(1f-.25f*dt)*dt*dt*1000f;
                f[18]=f[21]+"|"+(-lift).ToString("R",CultureInfo.InvariantCulture)+"|0";
            }
            var r=HandoffPhysicalBrakeContracts.Recorded(f);
            // Numeric room to the floor edge was not in these historical logs.
            // The zero-margin and missing-input paths have separate contract coverage.
            r.Height.FreeFootprint=Interior();
            return r;
        }

        private static readonly Dictionary<int,(int tick,float h1,float h2)> Changed = new()
        {
            [2579]=(0,4.74000f,4.66128f), [5649]=(0,4.74013f,4.25123f),
            [4473]=(0,4.74010f,4.53290f), [6029]=(0,4.73996f,3.33355f),
            [2504]=(1,4.68203f,4.74023f), [5867]=(1,4.69711f,4.74002f)
        };

        private static void History(int version)
        {
            using var stream=typeof(HandoffRadialContracts).Assembly.GetManifestResourceStream("ARL.Contracts.LeftHandoff"+version);
            using var reader=new StreamReader(stream);
            var windows=reader.ReadToEnd().Split('\n',StringSplitOptions.RemoveEmptyEntries)
                .Where(line=>char.IsDigit(line[0])).Select(line=>line.Split('\t')).GroupBy(row=>int.Parse(row[0]));
            int writes=0, positive=0, fullSteps=0, measured=0, nativeRows=0;
            foreach (var window in windows)
            {
                var first=window.Single(f=>f[6]=="Ordinary");
                int h=int.Parse(first[1]);
                var recordedMode=version==190 && first[20]=="B" ? Control : A.Mode.Height;
                var known=new A(); var reference=new A(); var variant=new A();
                var pk=new Port(); var pa=new Port(); var pb=new Port(); Plant control=default, trial=default;
                bool hadLoad=false, changed=Changed.TryGetValue(window.Key,out var expected);
                foreach (var f in window)
                {
                    var r=Recorded(f); int j=r.Frame.Local-h; nativeRows++;
                    var counts=f[12].Split('|').Select(int.Parse).ToArray();
                    if (r.Loads==Audit.Load.Full && counts[3]>0) { fullSteps++; hadLoad=true; }
                    if (j==1 || j==2)
                    {
                        var delta=r.Delta+trial.Foot-trial.Lower; measured++;
                        Check.That(delta.magnitude<=LeftHandoffHeight.GuardGap && r.Min+trial.Foot.y>=0f && r.Min+trial.Foot.y<=.002f &&
                            r.Pred+trial.Foot.y+trial.FootVelocity.y*r.Frame.Step.Dt>=0f &&
                            r.Pred+trial.Foot.y+trial.FootVelocity.y*r.Frame.Step.Dt<=.002f,"strict two-PRE geometry "+window.Key+"/"+j);
                        if (changed) Check.Near(delta.magnitude*1000f,j==1 ? expected.h1 : expected.h2,.0005f,"independent same-state target "+window.Key+"/"+j);
                        if (version==190 && f[20]=="B") Check.That(F(f[21])*.001f+trial.Lower.magnitude<.03f,"knee peak plus entire translation in every orientation");
                    }
                    if (j>1)
                    {
                        Check.That(variant.Visit(r,Trial,pb).State==A.Result.Finished,"H+2 belongs to native admission");
                        continue;
                    }
                    var baseline=known.Visit(r,recordedMode,pk);
                    var a=reference.Visit(j==1 ? control.Apply(r) : r,Control,pa);
                    var b=variant.Visit(j==1 ? trial.Apply(r) : r,Trial,pb);
                    Check.That(baseline.Planned && a.Planned && b.Planned,"three actual owners planned "+window.Key+"/"+j+"/"+b.State);
                    var lower=Vector(f[15]); var foot=Vector(f[15],3);
                    Check.Near((baseline.KneeNet-lower).magnitude,0f,.00016f,"native measured shin write");
                    Check.Near((baseline.FootNet-foot).magnitude,0f,.00016f,"native measured shoe write");
                    if (recordedMode==Control) Check.That(a.KneeNet.Equals(baseline.KneeNet) && a.FootNet.Equals(baseline.FootNet),"191 A preserves 190 B exactly");
                    Check.That(!a.CommittedRadial && b.KneeNet.magnitude<=60.00001f && b.FootNet.magnitude<=60.00001f,"physical budgets and arm isolation");
                    Check.Near((b.FootNet-foot).magnitude,0f,.0002f,"net shoe vector preserved on modeled plant");
                    if (version==190 && j>=0)
                        Check.Near((baseline.FinalGap-Vector(f[22])*.001f).magnitude,0f,2e-8f,"prospective forecast from log");
                    if (!changed) Check.That(a.KneeNet.Equals(b.KneeNet) && a.FootNet.Equals(b.FootNet),"no radial change on a positive or vertical control");
                    Check.That(b.CommittedRadial==(changed && j==expected.tick),"physical write at expected tick "+window.Key+"/"+j);
                    if (b.CommittedRadial) writes++;
                    if (j<0) continue;
                    control.Advance(r,a.KneeNet-baseline.KneeNet,a.FootNet-baseline.FootNet);
                    trial.Advance(r,b.KneeNet-baseline.KneeNet,b.FootNet-baseline.FootNet);
                    Check.That(counts[0]+counts[1]>0 && counts[2]+counts[3]+counts[4]==0,"same unloaded solve reported readable zero");
                    foreach (var owner in new[]{known,reference,variant})
                        owner.ObserveCallback(r.Frame,r.Frame.Floor,false,"STAY",0f);
                }
                if (hadLoad) { positive++; Check.That(!changed,"native positive is a preserved control"); }
            }
            Check.That(version==190 ? writes==4 && positive==6 && fullSteps==27 && measured==20 && nativeRows==198 :
                writes==2 && positive==2 && fullSteps==5 && measured==10 && nativeRows==96,"complete fixture accounting");
        }
    }
}
