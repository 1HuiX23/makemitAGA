using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using MakemitAGA.ActiveRagdollLab.Physics;
using UnityEngine;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffAudit;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;
using Geometry = MakemitAGA.ActiveRagdollLab.Physics.FootStanceOnlyAuthorizedContactLifecycle.EntryGeometry;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // Native eight-corner acquisition is in the game assembly. Supply its value receipt to the real admission owner here.
    internal sealed partial class FootStanceOnlyAuthorizedContactLifecycle
    {
        internal struct EntryGeometry
        {
            internal bool Valid, MotionValid, FullFootprint;
            internal float MinClearance, PredictedMinClearance, AnchorGap, SourceAge;
        }
    }
}

namespace ARL.Contracts
{
    internal static class LeftHandoffContracts
    {
        internal static void Run()
        {
            Check.Run("left handoff pairs both controllers before retaining solve evidence", Staging);
            Check.Run("a second provisional pair shares the old release boundary without sharing callbacks", Adjacent);
            Check.Run("left handoff callback identity, phase, unknown impulse and next fixed settle", Callbacks);
            Check.Run("left handoff STEP follows a material point during rolling and translation", Motion);
            Check.Run("left handoff stops at clock, source, actor, floor or body discontinuity", Continuity);
            Check.Run("left handoff STOP requires complete layer writes, a fresh impulse and stable endpoints", LoadedControl);
            Check.Run("left handoff trace remains bounded and preserves terminal release and control", Capacity);
            Check.Run("left handoff reads the production two-step admission and first blocking predicate", Admissions);
            Check.Run("open qualified handoff solves avoid per-step managed allocations", Allocation);
            Check.Run("five real 185 R1 handoff endpoints and the independent loaded STOP", Endpoints);
        }

        private static Frame Next(Frame f) => LeftReleaseContactContracts.Next(f);
        private static Audit.Row Sample(Frame f, Audit.Phase p, int origin) => new Audit.Row {
            Frame=f, Phase=p, Origin=origin, Authorized=f.Floor, SourcePhase=p == Audit.Phase.StopControl ? "STOP" : "TURN",
            Material=Box(f.Ankle,Quaternion.identity,Vector3.zero), Measured=true, Predicted=true, Inside=true,
            Gait=new FootGaitEvidence(5,true,f.Floor,.001f,Vector3.up,-.01f,.05f), Strong=true,
            Formal=p != Audit.Phase.Boundary && p != Audit.Phase.Proposal && p != Audit.Phase.Retained,
            GaitState="STANCE_CANDIDATE", Life="TEST_LIFECYCLE", Geometry="OBSERVER", Min=.001f, Pred=.0015f,
            Base=p == Audit.Phase.StopControl ? "READY" : "AWAIT_FRESH_FORMAL_CALLBACK",
            Gate=p == Audit.Phase.StopControl ? "ADMITTED_HELD" : "NO_AUTHORIZED_CONTACT",
            Ready=p == Audit.Phase.StopControl ? 2 : 0, HasLiveLoad=p == Audit.Phase.Formal, LiveLoaded=false,
            GateEligible=p == Audit.Phase.StopControl, Loads=p == Audit.Phase.StopControl ? Audit.Load.Full : Audit.Load.Collider
        };
        private static void Has(string text, string value) => Check.That(text.Contains(value, StringComparison.Ordinal), value);
        private static void Lacks(string text, string value) => Check.That(!text.Contains(value, StringComparison.Ordinal), value);
        private static string RowText(string text, string phase) =>
            text.Split('\n').Single(l => l.StartsWith("LEFT_HANDOFF_STEP_") && l.Contains("/phase=" + phase + "/"));

        private static void Staging()
        {
            var f=LeftReleaseContactContracts.Sample(); var audit=new Audit();
            var row=Sample(f,Audit.Phase.Proposal,f.Local); audit.Pre(row);
            Check.That(!audit.Listening, "provisional left collider has no audit authority");
            audit.Confirm(f.Step,false);
            Has(audit.Seal(),"windows-dropped-positiveSTOP-unmatched-faults=0|0|0|0|0");
            audit=new Audit(); audit.Pre(Sample(f,Audit.Phase.Ordinary,f.Local-12));
            Has(audit.Seal(),"untrackedHandoffs=1");
            audit=new Audit(); audit.Pre(row); audit.Confirm(Next(f).Step,true);
            Check.That(!audit.Tracking,"stale commit");
            audit.Pre(row); audit.Confirm(f.Step,true); Check.That(audit.Tracking,"confirmed pair");
            var h=Next(f); audit.Pre(Sample(h,Audit.Phase.Ordinary,f.Local));
            var n=Next(h); var boundary=Sample(n,Audit.Phase.Boundary,0); boundary.Authorized=0; audit.Pre(boundary);
            string s=audit.Seal(); Has(s,"/end=RELEASE/rows-omitted=2|0"); Has(RowText(s,"Boundary"),"/origin="+f.Local+"/");
            Check.That(s==audit.Seal(),"repeated stop/status preserves immutable summary");
        }

        private static void Adjacent()
        {
            var audit = new Audit();
            var start = LeftReleaseContactContracts.Sample();
            audit.Pre(Sample(start, Audit.Phase.Proposal, start.Local));
            audit.Confirm(start.Step, true);
            var handoff = Next(start);
            audit.Pre(Sample(handoff, Audit.Phase.Ordinary, start.Local));
            var second = Next(handoff);
            audit.Pre(Sample(second, Audit.Phase.Proposal, second.Local));
            Check.That(!audit.Listening, "no native callback can qualify a provisional pair");
            audit.Confirm(second.Step, true);
            audit.Callback(second, second.Floor, true, "STAY", .125f);
            string log = audit.Seal();
            Has(log, "windows-dropped-positiveSTOP-unmatched-faults=2|0|0|0|0");
            Has(RowText(log, "Boundary"), "/origin=" + start.Local + "/");
            Has(RowText(log, "Boundary"), "/fullScheduleAndNonzero=NA/");
            Has(log, "/origin=" + second.Local + "/phase=Retained/");
            Has(log, "/sumReadableSignedNormalNs=0.125/");
        }

        private static void Callbacks()
        {
            var f=LeftReleaseContactContracts.Sample(); var audit=new Audit();
            audit.Pre(Sample(f,Audit.Phase.Proposal,f.Local)); audit.Confirm(f.Step,true);
            audit.Callback(f,f.Floor,true,"STAY",1f);
            audit.Callback(f,f.Floor,false,"STAY",99f);
            var h=Next(f); audit.Pre(Sample(h,Audit.Phase.Ordinary,f.Local));
            audit.Callback(f,f.Floor,false,"STAY",40f);
            var other=h; other.Body--; audit.Callback(other,h.Floor,false,"STAY",50f);
            audit.Callback(h,h.Floor-1,false,"STAY",60f);
            audit.Callback(h,h.Floor,false,"ENTER",0f); audit.Callback(h,h.Floor,false,"STAY",float.NaN);
            audit.Callback(h,h.Floor,false,"STAY",.017243469f); audit.Callback(h,h.Floor,false,"EXIT",20f);
            var n=Next(h); n.Source=h.Source; n.Step.SourceSequence=h.Source.Sequence;
            var boundary=Sample(n,Audit.Phase.Boundary,f.Local); boundary.Authorized=0; audit.Pre(boundary);
            string s=audit.Seal(); Has(s,"1|0|0|4|0"); Has(RowText(s,"Ordinary"),"/enter-stay-exit-nonzero-unread=1|2|1|1|1");
            Has(RowText(s,"Ordinary"),"/sumReadableSignedNormalNs=0.017243"); Has(RowText(s,"Retained"),"/sumReadableSignedNormalNs=1/");
            Has(RowText(s,"Ordinary"),"/nextLocal-ankleXZmm-soleMaterialXZmm="+n.Local+"|0|0");
        }

        private static HandoffMaterial Box(Vector3 ankle,Quaternion r,Vector3 offset)
        {
            var h=new Vector3(.1f,.05f,.15f);
            return new HandoffMaterial { Collider=-77, LocalCenter=offset, LocalHalf=h, Center=ankle+r*offset,
                X=r*(Vector3.right*h.x), Y=r*(Vector3.up*h.y), Z=r*(Vector3.forward*h.z) };
        }

        private static void Motion()
        {
            var f=LeftReleaseContactContracts.Sample();
            var rotation=Quaternion.AngleAxis(30f,Vector3.forward);
            foreach (var offset in new[] {Vector3.zero,new Vector3(.025f,.008f,.09f)})
            {
                var a=Sample(f,Audit.Phase.Formal,1); var b=Sample(Next(f),Audit.Phase.Formal,1);
                var lever=offset-Vector3.up*.05f;
                b.Frame.Ankle=f.Ankle+lever-rotation*lever;
                a.Material=Box(f.Ankle,Quaternion.identity,offset);
                b.Material=Box(b.Frame.Ankle,rotation,offset);
                a.After(b);
                Check.That(a.HasAnkleTravel && a.HasSoleTravel && a.MaterialReason==HandoffMaterial.Reason.Measured,"both endpoints known");
                Check.Near(a.SoleTravel,0f,.000001f,"same flat face center stays on the floor with an offset box");
                if (offset.sqrMagnitude==0f) Check.Near(a.AnkleTravel,.025f,.000001f,"rolling ankle");
            }
            var first=Sample(f,Audit.Phase.Formal,1); var c=Sample(Next(f),Audit.Phase.Formal,1);
            var translation=new Vector3(.012f,.041f,-.005f);
            c.Frame.Ankle+=translation; c.Material.Center+=translation; c.Material.X*=1.0000002f;
            first.After(c); Check.Near(first.SoleTravel,.013f,.000001f,"world basis roundoff preserves the measured material point");
            var tilted=Box(f.Ankle,rotation,Vector3.zero); var scaled=tilted; scaled.X*=1.1f;
            Check.That(tilted.Follow(scaled,out float travel)==HandoffMaterial.Reason.Measured,"deformed transform of same local shape");
            Check.Near(travel,FootTransitionSource.Planar(scaled.X-tilted.X).magnitude,.000001f,"same signed corner uses the new basis");
            c.Material.LocalHalf.x*=2; first.After(c);
            Check.That(first.HasAnkleTravel && !first.HasSoleTravel && first.MaterialReason==HandoffMaterial.Reason.Shape,"native shape changed");
            c.Material.Collider--; first.After(c); Check.That(first.MaterialReason==HandoffMaterial.Reason.Collider,"replacement collider");
            c.Measured=false; first.After(c); Check.That(first.MaterialReason==HandoffMaterial.Reason.Geometry,"geometry missing");
            c.Measured=true; c.Material=first.Material; c.Material.X=Vector3.zero; first.After(c);
            Check.That(first.MaterialReason==HandoffMaterial.Reason.Transform,"degenerate basis");
            c.Material=first.Material; c.Material.Fault=true; first.After(c);
            Check.That(first.MaterialReason==HandoffMaterial.Reason.CaptureFault && first.HasAnkleTravel,"material read failure leaves ankle evidence intact");
            c.Frame.Root--; first.After(c); Check.That(first.MaterialReason==HandoffMaterial.Reason.Clock && !first.HasAnkleTravel,"no cross-identity motion");
        }

        private static void Continuity()
        {
            for(int k=0;k<9;k++)
            {
                var f=LeftReleaseContactContracts.Sample(); var a=new Audit();
                int origin=f.Local;
                a.Pre(Sample(f,Audit.Phase.Proposal,origin)); a.Confirm(f.Step,true); f=Next(f);
                a.Pre(Sample(f,Audit.Phase.Ordinary,origin));
                var n=Next(f);
                switch(k)
                {
                    case 0: n.Step.Epoch++; n.Source.Epoch++; break;
                    case 1: n.Step.Sequence++; break;
                    case 2: n.Local++; break;
                    case 3: n.Root--; break;
                    case 4: n.Body--; break;
                    case 5: n.Floor--; break;
                    case 6: n.Continuity++; break;
                    case 7: n.Source.Time=f.Source.Time; break;
                    case 8: n.Step.SourceSequence++; break;
                }
                a.Pre(Sample(n,Audit.Phase.Formal,origin)); string s=a.Seal();
                Has(s,"end=IDENTITY_OR_CLOCK_BREAK"); Has(RowText(s,"Ordinary"),"/nextLocal-ankleXZmm-soleMaterialXZmm=NA|NA|NA"); Lacks(s,"/phase=Formal/");
            }
        }

        private static void LoadedControl()
        {
            var f=LeftReleaseContactContracts.Sample(); var n=Next(f);
            for(int bit=1;bit<=128;bit*=2)
            {
                var audit=new Audit(); var r=Sample(f,Audit.Phase.StopControl,f.Local); r.Loads &= ~(Audit.Load)bit;
                audit.Pre(r); Check.That(!audit.Listening,"missing layer "+bit);
            }
            for(int k=0;k<7;k++)
            {
                var audit=new Audit(); var r=Sample(f,Audit.Phase.StopControl,f.Local);
                if(k==0) r.SourcePhase="IDLE"; if(k==1) r.GateEligible=false;
                audit.Pre(r);
                audit.Callback(f,f.Floor,k==2,"STAY",k==3 ? 0f : k==4 ? float.NaN : 5.3808074f);
                var next=Sample(n,Audit.Phase.None,0); if(k==5) next.Authorized=0;
                audit.Pre(next); string s=audit.Seal();
                if(k==6) { Has(RowText(s,"StopControl"),"loadMask-liveRetainedFull=255|NA"); Has(s,"/base=READY/admission-ready-eligible=ADMITTED_HELD|2|True"); Has(s,"/fullScheduleAndNonzero=True/"); Has(s,"0|0|1|0|0"); }
                else Lacks(s,"/phase=StopControl/");
                if(k==5) Has(s,"censoredSTOP=1");
            }
            var stop=new Audit(); stop.Pre(Sample(f,Audit.Phase.StopControl,f.Local)); stop.Callback(f,f.Floor,false,"STAY",4f);
            Has(stop.Seal(),"censoredSTOP=1");
        }

        private static void Capacity()
        {
            var a=new Audit(); var f=LeftReleaseContactContracts.Sample();
            for(int i=0;i<Audit.MaxWindows+2;i++)
            {
                int o=f.Local; a.Pre(Sample(f,Audit.Phase.Proposal,o)); a.Confirm(f.Step,true);
                f=Next(f); a.Pre(Sample(f,Audit.Phase.Ordinary,o));
                if(i==0) for(int j=0;j<Audit.RowsPerWindow;j++) { f=Next(f); a.Pre(Sample(f,Audit.Phase.Formal,o)); }
                f=Next(f); a.Pre(Sample(f,Audit.Phase.Boundary,o)); f=Next(f);
            }
            a.Pre(Sample(f,Audit.Phase.StopControl,f.Local)); a.Callback(f,f.Floor,false,"STAY",1f);
            f=Next(f); a.Pre(Sample(f,Audit.Phase.None,0));
            string s=a.Seal(); Has(s,"windows-dropped-positiveSTOP-unmatched-faults=16|2|1|0|0");
            Has(s,"end=RELEASE/rows-omitted=64|2");
            Check.That(s.Split('\n').Count(l=>l.Contains("/phase=Boundary/"))==Audit.MaxWindows,"boundary survives truncation");
        }

        private static Geometry Good() => new Geometry { Valid=true, MotionValid=true, FullFootprint=true,
            MinClearance=.002f, PredictedMinClearance=-.003f, AnchorGap=.005f, SourceAge=.1f };
        private static void Admissions()
        {
            var gate=new StanceLoadAdmission(); gate.Select(true); var f=LeftReleaseContactContracts.Sample();
            void Step(Geometry g,bool auth,string reason,int ready,bool load)
            {
                Check.That(gate.Step(true,f.Step,f.Local,f.Floor,auth,g),"real admission stepped");
                Check.That(gate.Matches(f.Step,f.Local) && gate.CurrentReason==reason && gate.CurrentReady==ready &&
                    gate.Eligible==load && !gate.Matches(Next(f).Step,Next(f).Local),"current reason and hold "+reason);
                f=Next(f);
            }
            var g=Good(); g.FullFootprint=false; g.MinClearance=.008f; g.PredictedMinClearance=.009f; g.AnchorGap=.011f; g.SourceAge=.12f;
            Step(g,false,"NO_AUTHORIZED_CONTACT",0,false); Step(g,true,"WAIT_FOOTPRINT",0,false);
            g.FullFootprint=true; Step(g,true,"WAIT_CLEARANCE",0,false); g.MinClearance=.001f;
            Step(g,true,"WAIT_PREDICTED_CLEARANCE",0,false); g.PredictedMinClearance=.002f;
            Step(g,true,"WAIT_ANCHOR",0,false); g.AnchorGap=.005f;
            Step(g,true,"WAIT_SOURCE_AGE",0,false); Step(Good(),true,"WAIT_TWO_FIXED_SAMPLES",1,false);
            Step(g,true,"WAIT_SOURCE_AGE",0,false); Step(Good(),true,"WAIT_TWO_FIXED_SAMPLES",1,false);
            Step(Good(),true,"ADMITTED",2,true); Step(default,true,"ADMITTED_HELD",2,true);
            f.Floor--; Step(Good(),true,"WAIT_TWO_FIXED_SAMPLES",1,false); Step(default,false,"NO_AUTHORIZED_CONTACT",0,false);
        }

        private static void Allocation()
        {
            var first = LeftReleaseContactContracts.Sample();
            int origin = first.Local;
            var audit = new Audit();
            audit.Pre(Sample(first, Audit.Phase.Proposal, origin));
            audit.Confirm(first.Step, true);
            var f = Next(first);
            audit.Pre(Sample(f, Audit.Phase.Ordinary, origin));
            audit.Callback(f, f.Floor, false, "STAY", 0f);
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int step = 0; step < 32; step++)
            {
                f = Next(f);
                audit.Pre(Sample(f, Audit.Phase.Formal, origin));
                audit.Callback(f, f.Floor, false, "STAY", .01f);
            }
            long bytes = GC.GetAllocatedBytesForCurrentThread() - before;
            Check.That(bytes == 0, "managed bytes during 32 buffered solves: " + bytes);
        }

        private static void Endpoints()
        {
            using var stream=typeof(LeftHandoffContracts).Assembly.GetManifestResourceStream("ARL.Contracts.LeftHandoff185");
            using var reader=new StreamReader(stream);
            var rows=reader.ReadToEnd().Split('\n',StringSplitOptions.RemoveEmptyEntries).Skip(2).Select(x=>x.Split('\t')).ToArray();
            var controls=rows.Where(r=>r[1]=="loadedSTOP").ToArray();
            Check.That(rows.Length==21 && controls.Length==1,"20 historic endpoints plus one independent STOP");
            float F(string s)=>float.Parse(s,CultureInfo.InvariantCulture);
            int I(string s)=>int.Parse(s,CultureInfo.InvariantCulture);
            int dominatedY=0,dominatedXZ=0,tangentFirst=0,stanceExits=0,swingExits=0,smallHit=0;
            foreach(var group in rows.Where(r=>r[1]!="loadedSTOP").GroupBy(r=>r[0]))
            {
                var records=group.ToDictionary(r=>r[1]); var h=records["ordinary"]; var last=records["last"]; var end=records["release"];
                Check.That(I(h[4])-I(group.Key)==12 && I(last[4])+1==I(end[4]) && I(end[3])-I(h[3])==I(end[4])-I(h[4]),"native clocks for "+group.Key);
                foreach(var r in group)
                {
                    var f=LeftReleaseContactContracts.Sample(I(r[4]),I(r[3]),I(r[5]),I(r[7]));
                    f.Step.Epoch=f.Source.Epoch=I(r[2]); f.Floor=I(r[6]);
                    var row=Sample(f,Audit.Phase.Formal,I(group.Key));
                    row.Gait=new FootGaitEvidence(I(r[14]),r[15]=="1",f.Floor,F(r[16])*.001f,Vector3.up,F(r[18]),F(r[17]));
                    row.Strong=row.Gait.Stance; Check.That(row.Strong==(r[19]=="1"),"source gait matches reported decision");
                    if(r[1]=="release")
                    {
                        if(row.Describe().Contains("/strongFirst=TANGENT_SPEED/")) tangentFirst++;
                        if(r[23]=="RELEASE_ON_STRONG_STANCE_EXIT") stanceExits++;
                        if(r[23]=="RELEASE_ON_TRANSITION_TO_SWING") swingExits++;
                    }
                    if(r[1]=="ordinary")
                    {
                        row.Delta=new Vector3(F(r[8]),F(r[9]),F(r[10]))*.001f; row.KnownGap=true;
                        Check.Near(row.Delta.magnitude*1000f,F(r[11]),.0001f,"real total ankle gap");
                        if(Math.Abs(row.Delta.y)>.005f) dominatedY++;
                        if(FootTransitionSource.Planar(row.Delta).magnitude>.005f) dominatedXZ++;
                        var g=Good(); g.MinClearance=F(r[12])*.001f;g.PredictedMinClearance=F(r[13])*.001f;
                        g.AnchorGap=row.Delta.magnitude;g.SourceAge=.016f;
                        // This hypothetical evaluation explains geometry only. Actual first handoff awaits a new callback.
                        var gate=new StanceLoadAdmission();gate.Select(true);
                        Check.That(gate.Step(true,f.Step,f.Local,f.Floor,false,default) && gate.CurrentReason=="NO_AUTHORIZED_CONTACT","no early admission");
                        f=Next(f); Check.That(gate.Step(true,f.Step,f.Local,f.Floor,true,g) && gate.CurrentReason=="WAIT_ANCHOR","handoff geometry alone is insufficient");
                        Check.That(r[20]=="0" && r[21]=="0","real handoff callback zero and no full load");
                    }
                    if(r[1]=="last")
                    {
                        Check.That(F(r[12])>2f && r[13]=="NA" && r[21]=="0","last measured sole above limit; prediction unobserved");
                        if(r[20]!="NA") { row.Callback("STAY",F(r[20])); Check.That(row.Nonzero==1 && row.Loads!=Audit.Load.Full,"unloaded nonzero"); smallHit++; }
                    }
                }
            }
            // 5569 exceeds both speed limits; the source phase row can explain both from its raw values.
            Check.That(dominatedY==3 && dominatedXZ==2 && tangentFirst==3 && stanceExits==4 && swingExits==1 && smallHit==1,"historical handoffs and nonzero count");
            var c=controls[0]; Check.That(c[4]=="3569" && c[21]=="1" && c[22]=="3570","independent actual PRE");
            var s=LeftReleaseContactContracts.Sample(I(c[4])); var audit=new Audit();
            audit.Pre(Sample(s,Audit.Phase.StopControl,s.Local));audit.Callback(s,s.Floor,false,"STAY",F(c[20]));
            audit.Pre(Sample(Next(s),Audit.Phase.None,0));Has(RowText(audit.Seal(),"StopControl"),"sumReadableSignedNormalNs=5.380807");
        }
    }
}
