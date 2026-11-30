using System;
using System.Globalization;
using System.IO;
using System.Linq;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Physics;
using A = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffActuation;
using H = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffHeight;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffAudit;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;

namespace ARL.Contracts
{
    internal static class HandoffActuationContracts
    {
        internal static void Run()
        {
            Check.Run("188 live poses reproduce the 187 child commands without integrating the same displacement twice", LiveEquivalence);
            Check.Run("188 preserves tangential impulses, native vector caps, scope, callback and load ownership", Limits);
            Check.Run("188 commits once, compensates completed writes, and closes after native uncertainty", Failures);
            Check.Run("188 records overflow separately from physical eligibility and defers to native formal admission", AuditCapacityAndNative);
            Check.Run("188 joins the authorized impulse to its own complete schedule and closed interval", Outcomes);
            Check.Run("188 separates native outcomes from 187 conditional geometry in five recorded handoffs", Historical);
        }

        private sealed class Port : A.ITethers
        {
            internal int Knees, Feet;
            internal float Knee, Foot;
            internal bool FailLower, FailFoot, FailUndo;
            public void AddLower(Vector3 d)
            {
                Knees++;
                if (FailLower || (FailUndo && Knees>1)) throw new InvalidOperationException();
                Knee+=d.y;
            }
            public void AddFoot(Vector3 d)
            {
                Feet++;
                if (FailFoot) throw new InvalidOperationException();
                Foot+=d.y;
            }
        }
        private static Audit.Row Sample(Frame f, Audit.Phase phase,int origin)
        {
            var r=HandoffHeightContracts.Row(f,phase,origin);
            r.Height.Knee.Raw=r.Height.Knee.Issued=new Vector3(3f,1f,-4f);
            r.Height.Ankle.Raw=r.Height.Ankle.Issued=new Vector3(-2f,-1f,3f);
            r.Height.Knee.Drag=1f; r.Height.Ankle.Drag=.5f;
            r.Height.FreeDelta=new Vector3(.001f,.008f,-.001f);
            return r;
        }

        // Construct a measured live PRE and its two free predictions in an ordinary
        // translation-only plant. The reference model receives the untouched baseline.
        internal static Audit.Row Live(Audit.Row r, H.Trial prior)
        {
            float dt=r.Frame.Step.Dt;
            var k=r.Height.Knee; var a=r.Height.Ankle;
            float dk=-k.Kp*prior.Lower.Y-k.Kd*prior.Lower.V;
            float da=a.Kp*(prior.Lower.Y-prior.Foot.Y)+a.Kd*(prior.Lower.V-prior.Foot.V)+prior.PreviousLowerDeltaV/dt;
            k.Raw.y+=dk; k.Issued=k.Raw; a.Raw.y+=da; a.Issued=a.Raw;
            var lf=prior.Lower.Advance(dk,dt,1f-k.Drag*dt);
            var ff=prior.Foot.Advance(da,dt,1f-a.Drag*dt);
            r.Height.Knee=k; r.Height.Ankle=a;
            r.Height.KneeGap.y+=prior.Lower.Y; r.Delta.y+=prior.Foot.Y-prior.Lower.Y;
            r.Min+=prior.Foot.Y; r.Pred+=prior.Foot.Y+prior.Foot.V*dt;
            r.Height.FreeSole+=ff.Y; r.Height.FreeProjected+=ff.Y+ff.V*dt;
            r.Height.FreeDelta.y+=ff.Y-lf.Y; r.Height.FreeKnee.y+=lf.Y;
            return r;
        }

        private static void LiveEquivalence()
        {
            var b=new A(); var a=new A(); var port=new Port(); var controlPort=new Port();
            var f=LeftReleaseContactContracts.Sample(); int o=f.Local;
            H.Trial prior=default;
            for (int j=0;j<7;j++)
            {
                var phase=j<4 ? Audit.Phase.Retained : j==4 ? Audit.Phase.Ordinary : Audit.Phase.Formal;
                var baseline=Sample(f,phase,o);
                baseline.Height.FreeDelta.y+=j*.0003f;
                if (j==4) { baseline.Height.FreeSole=.006f; baseline.Height.FreeProjected=.012f; }
                if (j==5) { baseline.Height.FreeSole=.009f; baseline.Height.FreeProjected=.011f; }
                var live=Live(baseline,prior);
                float currentK=port.Knee, currentF=port.Foot;
                var d=b.Visit(live,A.Mode.Height,port);
                var c=a.Visit(baseline,A.Mode.ReadOnly,controlPort);
                if (j==6)
                {
                    Check.That(d.State==A.Result.Finished && c.State==A.Result.Finished,"H+2 belongs to native admission");
                    Check.That(port.Knee==currentK && port.Foot==currentF,"endpoint carries no extra command"); break;
                }
                Check.That(c.State==A.Result.Baseline && controlPort.Knees==0 && controlPort.Feet==0,"A keeps both normal commands");
                Check.That(H.Issue(baseline,prior,out var t)==H.Status.Captured && t.BandOverlap,"187 independent command");
                Check.That(d.State==A.Result.Applied || d.State==A.Result.Unchanged,"B receipt "+j+" "+d.State+"/"+d.Input);
                Check.Near(d.KneeNet.y,t.KneeY,.00012f,"same net Lower command at "+j);
                Check.Near(d.FootNet.y,t.FootY,.00012f,"same net Foot command at "+j);
                Check.Near(d.NextMin,t.FreeNextMin,.000001f,"no second application of measured clearance shift");
                Check.Near(d.NextPred,t.FreeNextPred,.000001f,"no second application of measured point velocity");
                Check.Near(port.Knee-currentK,d.KneeNet.y-live.Height.Knee.Issued.y,.00003f,"native force delta only");
                Check.Near(port.Foot-currentF,d.FootNet.y-live.Height.Ankle.Issued.y,.00003f,"shoe COM delta only");
                Check.That(d.KneeNet.x==d.KneeBase.x && d.KneeNet.z==d.KneeBase.z &&
                    d.FootNet.x==d.FootBase.x && d.FootNet.z==d.FootBase.z,"both planar vectors identical");
                if (j<4) Check.Near(d.FootNet.y,baseline.Height.Ankle.Issued.y,.00012f,"planted shoe keeps the reference write");
                prior=t; f=LeftReleaseContactContracts.Next(f,j==1 ? .016f : .02f);
            }
        }

        private static void Limits()
        {
            var f=LeftReleaseContactContracts.Sample(); var r=Sample(f,Audit.Phase.Retained,f.Local);
            var limited=r; limited.Height.Knee.Raw=limited.Height.Knee.Issued=new Vector3(48f,0f,0f);
            limited.Height.FreeDelta.y=.024f;
            var d=new A().Visit(limited,A.Mode.Height,new Port());
            Check.That(d.State==A.Result.Applied && d.KneeNet.magnitude<=60.00001f,"60 m/s2 sphere");
            Check.Near(d.KneeNet.y,36f,.00002f,"48 horizontal leaves 36 vertical");
            var bad=r; bad.Height.Right.Foot.Active=true;
            Check.That(new A().Visit(bad,A.Mode.Height,null).State==A.Result.PeerActive,"active right foot");
            bad=r; bad.Height.Right.Foot.Precontact=true;
            Check.That(new A().Visit(bad,A.Mode.Height,null).State==A.Result.PeerActive,"unloaded peer reservation");
            bad=r; bad.Loads|=Audit.Load.Foot;
            Check.That(new A().Visit(bad,A.Mode.Height,null).State==A.Result.NativeLoad,"any other load property owns the solve");
            bad=r; bad.Height.FreeKnee.x=.031f;
            Check.That(new A().Visit(bad,A.Mode.Height,null).State==A.Result.HardGap,"foreseen knee hard envelope");
            bad=r; bad.Height.Ankle.Raw=new Vector3(0,80,0); bad.Height.Ankle.Issued=new Vector3(0,60,0);
            Check.That(new A().Visit(bad,A.Mode.Height,null).State==A.Result.NativeClamp,"spherical native clipping changes the inferred response");
            bad=r; bad.Height.State=H.Status.Pulse;
            Check.That(new A().Visit(bad,A.Mode.Height,null).Input==H.Status.Pulse,"other pulse cannot overlap the pair");
            bad=r; bad.Frame.Age=.12f;
            Check.That(new A().Visit(bad,A.Mode.Height,null).Input==H.Status.Stale,"stale source");
            bad=r; bad.Authorized++;
            Check.That(new A().Visit(bad,A.Mode.Height,null).Input==H.Status.Floor,"authorized Main identity");
            var controller=new A(); var port=new Port(); controller.Visit(r,A.Mode.Height,port);
            var future=Sample(LeftReleaseContactContracts.Next(f),Audit.Phase.Ordinary,f.Local);
            future.Height.FreeSole=.02f; future.Height.FreeProjected=-.02f;
            int calls=port.Knees+port.Feet;
            Check.That(controller.Visit(future,A.Mode.Height,port).State==A.Result.NoBand && calls==port.Knees+port.Feet,
                "contradictory projected and measured height bands");
            future=Sample(LeftReleaseContactContracts.Next(future.Frame),Audit.Phase.Formal,f.Local);
            Check.That(controller.Visit(future,A.Mode.Height,port).State==A.Result.Cut,"no resumed intervention after missing evidence");
            controller=new A(); controller.Visit(r,A.Mode.Height,new Port());
            var jump=Sample(LeftReleaseContactContracts.Next(LeftReleaseContactContracts.Next(f)),Audit.Phase.Retained,f.Local);
            Check.That(controller.Visit(jump,A.Mode.Height,null).State==A.Result.Clock,"missing physical step");
            controller=new A(); controller.Visit(r,A.Mode.Height,new Port()); var changed=Sample(LeftReleaseContactContracts.Next(f),Audit.Phase.Retained,f.Local);
            changed.Height.Lower--;
            Check.That(controller.Visit(changed,A.Mode.Height,null).State==A.Result.Identity,"same foot with a different Lower");
            Check.That(new A().Visit(changed,A.Mode.Height,null).State==A.Result.NoStart,"no mid-episode entry");
        }

        private static void Failures()
        {
            var f=LeftReleaseContactContracts.Sample(); var r=Sample(f,Audit.Phase.Retained,f.Local);
            var broken=new Port { FailLower=true }; var owner=new A();
            Check.That(owner.Visit(r,A.Mode.Height,broken).State==A.Result.WriteFault && broken.Feet==0,"an uncertain first write stops");
            Check.That(owner.Visit(r,A.Mode.Height,broken).State==A.Result.WriteFault && broken.Knees==1,"no retry of uncertain native call");
            foreach (bool failedUndo in new[]{false,true})
            {
                var writer=new Port(); owner=new A();
                r.Height.FreeDelta.y=.002f;  // an eligible zero-delta seed
                Check.That(owner.Visit(r,A.Mode.Height,writer).State==A.Result.Unchanged,"seed without a native amendment");
                var h=Sample(LeftReleaseContactContracts.Next(f),Audit.Phase.Ordinary,f.Local);
                h.Height.FreeSole=.004f; h.Height.FreeProjected=.007f; h.Height.FreeDelta.y=.019f;
                writer.FailFoot=true; writer.FailUndo=failedUndo;
                var d=owner.Visit(h,A.Mode.Height,writer);
                Check.That(!d.Safe && d.State==(failedUndo ? A.Result.RollbackFault : A.Result.WriteFault),"two-write transaction");
                Check.That(writer.Knees==2 && writer.Feet==1 && (failedUndo || writer.Knee==0f),"inverse only completed Lower call");
                var again=owner.Visit(h,A.Mode.Height,writer);
                Check.That(again.State==d.State && writer.Knees==2 && writer.Feet==1,"no duplicate native amendment");
            }
            owner=new A(); r=Sample(f,Audit.Phase.Retained,f.Local); var p=new Port();
            owner.Visit(r,A.Mode.Height,p); var altered=r; altered.Frame.Step.Dt+=.001f;
            Check.That(owner.Visit(altered,A.Mode.Height,p).State==A.Result.Clock && p.Knees==1,"same solve with a conflicting clock");
        }

        private static void AuditCapacityAndNative()
        {
            var trace=new Audit(true); var control=new A(); var p=new Port();
            var f=LeftReleaseContactContracts.Sample();
            for(int j=0;j<=Audit.MaxWindows;j++)
            {
                var row=Sample(f,Audit.Phase.Retained,f.Local); var proposal=row;
                proposal.Phase=Audit.Phase.Proposal; proposal.Height=default;
                trace.Pre(proposal); trace.Confirm(f.Step,true);
                Check.That(trace.CanRecordPhysical(f.Step)==(j<Audit.MaxWindows),"bounded observation slot");
                var d=control.Visit(row,A.Mode.Height,p); trace.AttachPhysical(f.Step,row.Height,d);
                Check.That(d.State==A.Result.Applied && p.Knees==j+1,"all confirmed origins still reach physical control");
                f=LeftReleaseContactContracts.Next(f); var boundary=Sample(f,Audit.Phase.Boundary,row.Origin);
                boundary.Formal=false; trace.Pre(boundary); f=LeftReleaseContactContracts.Next(f);
            }
            Check.That(trace.Seal().Contains("windows-dropped-positiveSTOP-unmatched-faults=16|1|0|0|0"),"dropped evidence counted");
            var gate=new StanceLoadAdmission(); gate.Select(true); control=new A();
            int origin=f.Local;
            control.Visit(Sample(f,Audit.Phase.Retained,origin),A.Mode.Height,p);
            var g=new FootStanceOnlyAuthorizedContactLifecycle.EntryGeometry { Valid=true,MotionValid=true,FullFootprint=true,
                MinClearance=.001f,PredictedMinClearance=.0015f,AnchorGap=.0045f,SourceAge=.015f };
            for(int j=0;j<3;j++)
            {
                f=LeftReleaseContactContracts.Next(f); var phase=j==0 ? Audit.Phase.Ordinary : Audit.Phase.Formal;
                var row=Sample(f,phase,origin); int before=p.Knees+p.Feet;
                Check.That(gate.Step(true,f.Step,f.Local,f.Floor,j>0,g) && gate.Eligible==(j==2),"native gate admits only on second consecutive geometry");
                row.GateEligible=gate.Eligible; row.Gate=gate.CurrentReason;
                var d=control.Visit(row,A.Mode.Height,p);
                if (j==2) Check.That(d.State==A.Result.Finished && p.Knees+p.Feet==before,"native gate receives the H+2 solve");
            }
            Check.That(p.Knees>0,"registered native writes in scope");
        }

        private static void Outcomes()
        {
            var audit=new Audit(true); var f=LeftReleaseContactContracts.Sample(); int origin=f.Local;
            var sequence=new[]{Audit.Phase.Proposal,Audit.Phase.Ordinary,Audit.Phase.Formal,Audit.Phase.Formal,
                Audit.Phase.Formal,Audit.Phase.Formal,Audit.Phase.Boundary};
            for(int j=0;j<sequence.Length;j++)
            {
                var r=Sample(f,sequence[j],origin); r.HasLiveLoad=j>=1;
                r.Formal=j>=1 && j<6; r.LiveLoaded=j>=2 && j<=5; r.Loads=r.LiveLoaded ? Audit.Load.Full : Audit.Load.Collider;
                audit.Pre(r); if (j==0) audit.Confirm(f.Step,true);
                if (j<6)
                {
                    audit.Callback(f,f.Floor,j==0,"STAY",j==4 ? 0f : .2f);
                    audit.Callback(f,f.Floor+7,j==0,"STAY",99f);
                }
                f=LeftReleaseContactContracts.Next(f,j==2 ? .015f : .02f);
            }
            var text=audit.Seal();
            Check.That(text.Contains("/formal-full-fullWithImpulse=5|4|3") && text.Contains("/firstFull-firstJoined=42|42"),text);
            Check.That(text.Contains("/longestClosedFullSteps-ms=4|75") && text.Contains("/longestClosedJoinedSteps-ms=2|35") && text.Contains("/end=RELEASE"),"consecutive joined dt and gap");
            Check.That(!text.Contains("HEIGHT_SUMMARY_V041870"),"no counterfactual adjustment of the physical runs");
            audit=new Audit(true); f=LeftReleaseContactContracts.Sample();
            var entry=Sample(f,Audit.Phase.Proposal,origin); entry.Formal=false; audit.Pre(entry); audit.Confirm(f.Step,true);
            f=LeftReleaseContactContracts.Next(f); entry=Sample(f,Audit.Phase.Ordinary,origin);
            entry.Formal=true; entry.HasLiveLoad=entry.LiveLoaded=true; entry.Loads=Audit.Load.Full;
            audit.Pre(entry); audit.Callback(f,f.Floor,false,"STAY",float.NaN);
            text=audit.Seal();
            Check.That(text.Contains("/formal-full-fullWithImpulse=1|1|0") && text.Contains("/unclosedOrUnread-omitted=1|0/end=TRACE_STOP") &&
                text.Contains("/H1H2StrictGeometry=NA"),"no duration or false zero proof on an unclosed solve");
        }

        private static void Historical()
        {
            using var file=typeof(HandoffActuationContracts).Assembly.GetManifestResourceStream("ARL.Contracts.LeftHandoff187");
            using var reader=new StreamReader(file);
            var rows=reader.ReadToEnd().Split('\n',StringSplitOptions.RemoveEmptyEntries).Skip(2).Select(s=>s.Split('\t')).ToArray();
            float F(string v)=>float.Parse(v,CultureInfo.InvariantCulture);
            var formal=rows.Where(v=>v[4]=="Ordinary" || v[4]=="Formal").ToArray();
            Check.That(formal.Length==22 && formal.All(v=>v[8]=="2" && v[9]=="0" && v[10]=="0" && F(v[11])==0f && v[12]!="NA"),
                "complete native left release cohort contains zero scheduled loads");
            Check.That(rows.Count(v=>v[4]=="Retained")==61 && rows.Count(v=>v[4]=="Retained" && v[9]=="1")==59,"unloaded hits");
            var stop=rows.Single(v=>v[4]=="StopControl");
            Check.That(stop[1]=="2893" && stop[12]=="2894" && stop[8]=="255" && stop[9]=="1" &&
                MathF.Abs(F(stop[11])-5.90265226f)<.00001f,"independent real loaded positive control");
            int passed=0, guarded=0, native=0;
            foreach (var window in formal.GroupBy(v=>v[0]))
            {
                var first=window.Single(v=>v[4]=="Ordinary"); int h=int.Parse(first[1]);
                var pair=window.Where(v=>int.Parse(v[1])==h+1 || int.Parse(v[1])==h+2).ToArray();
                Check.That(pair.Length==2 && pair.All(v=>v[14]=="True" && v[15]!="NA" && int.Parse(v[12])==int.Parse(v[1])+1),
                    "adjacent H+1/H+2 from the same origin");
                bool Clear(string[] v,int s,int p,int g,float gap) => F(v[s])>=0f && F(v[p])>=0f &&
                    F(v[s])<=2 && F(v[p])<=2 && F(v[g])<=gap;
                if (pair.All(v=>Clear(v,15,16,17,5f))) passed++;
                if (pair.All(v=>Clear(v,15,16,17,4.75f))) guarded++;
                if (pair.All(v=>Clear(v,5,6,7,5f))) native++;
            }
            Check.That(native==0 && passed==4 && guarded==3,"187 native vs two conditional thresholds");
        }
    }
}
