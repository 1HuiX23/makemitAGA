using System;
using System.IO;
using System.Linq;
using System.Text;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Physics;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit;
using Handoff = MakemitAGA.ActiveRagdollLab.Physics.RightReturnHandoff;
using Height = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffHeight;
using Near = MakemitAGA.ActiveRagdollLab.Physics.RightNearGroundCandidate;
using Rescue = MakemitAGA.ActiveRagdollLab.Physics.RightFirstReadyRescue;

namespace ARL.Contracts
{
    internal static partial class RightReturnContracts
    {
        private static string[][] Data214()
        {
            using var r=new StreamReader(typeof(RightReturnContracts).Assembly.GetManifestResourceStream("ARL.Contracts.RightReturn214"));
            return r.ReadToEnd().Split('\n',StringSplitOptions.RemoveEmptyEntries).Where(l=>l[0]!='#').Select(l=>l.Split('\t')).ToArray();
        }
        private static Vector3 MmVector(string[] p,int at) => new Vector3(F(p[at]),F(p[at+1]),F(p[at+2]))*.001f;
        private static Height.Input Law214(in Audit.Step r,string[] c)
        {
            var i=RightNearGroundContracts.Input(r,F(c[7])*.001f,F(c[8])*.001f);
            if (c[9]=="NA") { i.State=Height.Status.Endpoint; return i; }
            i.Knee=RecordedLaw(c,9); i.Ankle=RecordedLaw(c,14);
            i.FreeKnee=MmVector(c,19); i.FreeDelta=MmVector(c,22);
            return i;
        }
        private static void ArchivedHandoff215()
        {
            var data=Data214();
            foreach (int entry in new[]{2886,5242,5929})
            {
                var lane=new Handoff.Lane();
                Height.Input previous=default;
                int n=0;
                foreach (var c in data.Where(p=>p[0]=="R" && I(p[1])==entry))
                {
                    var f=LeftReleaseContactContracts.Sample(I(c[2]),I(c[3]),I(c[4]),dt:1f/60f);
                    var r=RightNearGroundContracts.Row(f);
                    r.Next=f.Local+1; r.Stay=1;
                    r.Min=F(c[5])*.001f; r.Pred=F(c[6])*.001f;
                    // The two unlinked windows lack detailed measured ankle vectors in compact output.
                    // Condition on the previous free ankle and keep the observed conditional gap as a check.
                    if (n>0)
                    {
                        var v=previous.FreeDelta;
                        r.GapY=v.y; r.GapXZ=MathF.Sqrt(v.x*v.x+v.z*v.z); r.Frame.Gap=v.magnitude;
                    }
                    if (entry==5929) r=ArchiveRow(data.Single(p=>p[0]=="P" && p[2]==c[2]));
                    var i=Law214(r,c);
                    i.KneeGap=previous.FreeKnee;
                    lane.Visit(r,true,i);
                    if (c[9]!="NA")
                    {
                        Check.Near(lane.Plan.Selected.FootY,F(c[25]),.00002f,"214 logged final acceleration");
                        Check.Near(lane.Plan.Selected.End.FootY*1000f,F(c[26]),.00002f,"214 cumulative vertical displacement");
                    }
                    if (n!=0)
                    {
                        Check.Near(lane.Read.Min*1000f,F(c[27]),.00005f,"214 measured conditional sole");
                        Check.Near(lane.Read.Projected*1000f,F(c[28]),.00005f,"214 measured conditional projected sole");
                        Check.Near(lane.Read.Gap*1000f,F(c[29]),.001f,"214 measured conditional gap");
                    }
                    if (n==1)
                    {
                        var d=lane.Plan;
                        Check.That(d.Selected.State==Near.Status.Shift && d.Selected.End.Altered,"all three differ from the native command history");
                        Check.Near(d.PD.ShoeAy-i.Ankle.Issued.y,2.52f,.00001f,"PD response to -0.90 mm and retained velocity");
                        Check.Near(d.ExtraShoe*1000f,entry==2886 ? -.297388f : entry==5242 ? -.206107f : 0f,.00002f,"extra relative to ordinary PD");
                        Check.That((entry==5929)==d.OrdinaryOnly && d.ExtraShin==0,"ordinary and extra are disjoint");
                        Check.That(d.Old.State==(entry==5929 ? Near.Status.Hold : Near.Status.Shift),"rerun old law on the prepared state");
                        if (entry==5929)
                        {
                            Check.Near(d.Min*1000f,1.405476f,.00001f,"PD-only sole");
                            Check.Near(d.Pred*1000f,-.429788f,.00001f,"PD-only projection");
                            Check.Near(d.Gap*1000f,1.90629f,.00001f,"PD-only 3D ankle");
                        }
                    }
                    previous=i; n++;
                }
                if (entry!=5929)
                    Check.That(lane.Reason==Handoff.End.Pair && lane.First==entry+4 && lane.Second==entry+5,
                        "two original clean geometric pairs retained");
                else Check.That(lane.Reason==Handoff.End.Open && lane.Solves==2 && lane.ExtraSolves==1 && lane.Rebased==0,
                    "decision precedes the actual owner receipt and subsequent callbacks");
            }
        }

        // Linked poses, receipts and the original write flag come from the compact log. 214 did
        // not log the net write or 5933's knee and full law. Build a conditional test case with
        // explicit inputs for those missing quantities, independently of the observed final impulse.
        private static (Audit.Step r,Height.Input i)[] Overlap214(float projected=0f)
        {
            var data=Data214();
            var values=data.Where(p=>p[0]=="P").Select(p=>
            {
                var r=ArchiveRow(p);
                r.LinkedPrecontact=5908;
                var c=data.SingleOrDefault(z=>z[0]=="R" && z[2]==p[2]);
                var i=c!=null ? Law214(r,c) : RightNearGroundContracts.Input(r,F(p[15])*.001f,projected);
                i.Knee.Drag=i.Ankle.Drag=.25f;
                i.Ankle.Kp=400; i.Ankle.Kd=40;
                if (r.Full) i.State=Height.Status.Endpoint;
                return (r,i);
            }).ToArray();
            for (int n=1;n<values.Length;n++) values[n].i.KneeGap=values[n-1].i.FreeKnee;
            // Only the native flag is historical. This command is inferred from the archived
            // native law and is admitted solely in cases explicitly providing a publication receipt.
            ref var item=ref values[3];
            var law=Near.Plan(item.r,item.i,default,false);
            Check.That(law.State==Near.Status.Shift && law.End.LowerY==0,"native downward shoe-only decision");
            item.r.ShoeWrite=new Handoff.Write(Handoff.Owner.BeforeFirst,item.i.Ankle.Issued,law.FootY);
            return values;
        }

        private sealed class HandoffFoot : Rescue.IFoot
        {
            internal int Calls, Published;
            public bool Owns(in LeftReleaseContact.Frame f,Vector3 original,int ready) => f.Local==5932 && ready==0;
            public void AddVertical(float delta) { Check.That(delta<0,"native shoe correction"); Calls++; }
            public void Publish(int n,Vector3 original,Vector3 net) { Check.That(n==5932 && net.y<original.y,"matched publication"); Published++; }
        }

        private static void HandoffReport215()
        {
            var seq=Overlap214();
            var a=new Audit(withNearGround:true,firstReady:Rescue.Mode.Apply,beforeFirst:true,
                earlyPolicy:RightBeforeFirstAudit.Policy.ObserveShallowExit,landingPhase:true);
            var foot=new HandoffFoot();
            foreach (var (archive,i) in seq)
            {
                var r=archive;
                // Future flags, loads from later PREs and cached net commands must not drive the choice.
                r.Enter=r.Stay=r.Nonzero=r.Next=0; r.Impulse=0; r.ShoeWriteAttempt=false; r.ShoeWrite=default;
                bool entry=r.Frame.Local==5929;
                var proof=entry ? new RightFootPrecontact.EntryProof(r.Frame,5908,RightFootPrecontact.End.Handoff,5929,20,20,20) : default;
                a.Pre(r,entry ? Audit.Start.Ordinary : Audit.Start.None,proof);
                var seed=a.AttachNearGround(r.Frame.Step,r.Frame.Local,i,default,out var follow);
                a.CompleteShoe(r.Frame.Step,r.Frame.Local,i,RightBeforeFirstAudit.Policy.ObserveShallowExit,
                    Rescue.Mode.Apply,foot,seed,follow);
                a.Callback(r.Frame,r.Authorized,false,"STAY",(float)archive.Impulse);
            }
            var last=seq[^1].r;
            var leave=RightNearGroundContracts.Row(LeftReleaseContactContracts.Next(last.Frame,last.Frame.Step.Dt));
            leave.Formal=false; leave.Authorized=0; leave.Life="RELEASE"; a.Pre(leave); a.Seal();
            var b=new StringBuilder(); a.Append(b);
            var lines=b.ToString().Split('\n');
            string One(string prefix)=>lines.Single(l=>l.StartsWith(prefix,StringComparison.Ordinal));
            Check.That(foot.Calls==1 && foot.Published==1,"one original native write through normal arbitration");
            Check.That(One("RIGHT_RETURN_RECHECK_WINDOW_V042140/entry=5929/").Contains("/p214=NativeIntervention|5931|5933|2|True|0|0"),"same 214 reference lane still cuts");
            string n=One("RIGHT_RETURN_HANDOFF_STEP_V042150/entry-local-shared-source=5929|5932|");
            Check.That(n.Contains("/preparedGate=WAIT_CLEARANCE") && n.Contains("/ordinaryOnly=True/oldTrial=Hold") &&
                n.Contains("/nativeWrite=BeforeFirst/originalXYZ-netY="),"measured native and conditional commands clearly distinguished");
            string window=One("RIGHT_RETURN_HANDOFF_WINDOW_V042150/");
            Check.That(window.Contains("/end=Pair/extra-ordinarySolves=1|2/closedOverlap-rebasedAt=5932|5932/conditionalFirst-second=5933|5934/") &&
                window.Contains("/nativeJoinedSteps-Ns=1|") && window.EndsWith("noLoadCredit=True"),"two conditional endpoints, only the observed native prefix had an impulse");
            Check.That(One("RIGHT_RETURN_HANDOFF_SUMMARY_V042150/scope=AllOrdinarySteady").Contains(
                "/alteredSeeds-withOrdinary-overlap-rebased=1|1|1|1/geometryPairs-cleanNativeZeroPairs=1|0/alteredNativePositive-conditionalPairs=1|1"),"changed native positive remains a changed positive");
            Check.That(One("RIGHT_RETURN_HANDOFF_SUMMARY_V042150/scope=LeftLinkedOrdinary").Contains("=0|0|0|0/geometryPairs"),"no invented left link");
            var again=new StringBuilder(); a.Append(again);
            Check.That(again.ToString()==b.ToString() && foot.Calls==1 && foot.Published==1,"repeated stop audit is deterministic with no physical port writes");

            // Earlier 214 selections with no original force intervention retain exactly their conditional geometry.
            var old=Archive213();
            foreach (int entry in new[]{2749,5102,5947})
            {
                var h=new Handoff.Lane();
                int seed=entry==2749 ? 2754 : entry+2;
                var commands=old.Where(p=>p[0]=="C" && I(p[1])==entry).ToDictionary(p=>I(p[2]));
                foreach (var p in old.Where(p=>p[0]=="P" && I(p[1])==entry && I(p[2])>=seed))
                {
                    var r=Pose213(p);
                    commands.TryGetValue(r.Frame.Local,out var c);
                    h.Visit(r,true,ConditionalInput213(r,p,c,0,0));
                    if (h.Reason!=Handoff.End.Open) break;
                }
                Check.That(entry==5102 ? h.Reason==Handoff.End.BudgetCut :
                    h.Reason==Handoff.End.Pair && h.First==seed+2 && h.Second==seed+3,"213 archive conditional window "+entry);
            }
        }

        private static void HandoffCuts215()
        {
            foreach (string variant in new[]{"ok","missingNet","wrongOwner","wrongOriginal","wrongNet","nonzero","unread","exit","cancelled",
                "noNext","stale","wrongPeer","differentDt","residual","wrongKnee","competing","seedWrite","postExtra","laterNonzero",
                "endpoint","short","releaseAtWrite","missingCapture","secondWrite","lowProjection","highProjection"})
            {
                var rows=Overlap214(variant=="lowProjection" ? -.0008f : variant=="highProjection" ? .0008f : 0f);
                ref var write=ref rows[3]; ref var next=ref rows[4];
                var w=write.r.ShoeWrite;
                switch (variant)
                {
                    case "missingNet": write.r.ShoeWrite=default; break;
                    case "wrongOwner": write.r.ShoeWrite=new Handoff.Write(Handoff.Owner.FirstReady,w.Original,w.NetY); break;
                    case "wrongOriginal": write.r.ShoeWrite=new Handoff.Write(w.By,w.Original+Vector3.right,w.NetY); break;
                    case "wrongNet": write.r.ShoeWrite=new Handoff.Write(w.By,w.Original,w.NetY+.01f); break;
                    case "nonzero": write.r.Nonzero=1; write.r.Impulse=3; break;
                    case "unread": write.r.Unread=1; break;
                    case "exit": write.r.Exit=1; break;
                    case "cancelled": write.r.Nonzero=2; write.r.Impulse=0; break;
                    case "noNext": write.r.Next++; break;
                    case "stale": next.r.Frame.Age=.101f; break;
                    case "wrongPeer": next.i.Right.Foot.Body--; break;
                    case "differentDt": next.r.Frame.Step.Dt+=.00001f; next.i.Step=next.r.Frame.Step; next.i.Right.Foot.Step=next.i.Step; break;
                    case "residual": next.r.Pred+=.00001f; break;
                    case "wrongKnee": next.i.KneeGap.y+=.00001f; break;
                    case "competing": write.i.FreeSole+=.0009f; break;
                    case "seedWrite": rows[2].r.ShoeWriteAttempt=true; break;
                    case "postExtra": next.i.FreeSole=.0025f; break;
                    case "secondWrite": next.r.ShoeWriteAttempt=true; break;
                    case "laterNonzero": next.r.Nonzero=1; next.r.Impulse=.1; break;
                    case "endpoint": rows[5].r.Nonzero=7; rows[5].r.Impulse=12345; break;
                }
                var h=new Handoff.Lane();
                for (int j=2;j<rows.Length && h.Reason==Handoff.End.Open;j++)
                {
                    h.Visit(rows[j].r,variant!="missingCapture" || j!=4,rows[j].i);
                    if (j==3 && (variant=="short" || variant=="releaseAtWrite")) { h.Close(variant=="releaseAtWrite"); break; }
                }
                var expected=variant switch {
                    "ok" or "endpoint" or "lowProjection" or "highProjection"=>Handoff.End.Pair,
                    "missingNet" or "wrongOwner" or "wrongNet" or "wrongOriginal"=>Handoff.End.UnknownWrite,
                    "unread" or "exit"=>Handoff.End.UnknownContact,
                    "nonzero" or "cancelled" or "laterNonzero"=>Handoff.End.NativeNonzero,
                    "noNext"=>Handoff.End.Clock, "short"=>Handoff.End.Censored,
                    "stale" or "wrongPeer"=>Handoff.End.ReadCut,
                    "residual" or "wrongKnee"=>Handoff.End.NativeEndpointMismatch, "differentDt"=>Handoff.End.ProjectionDt,
                    "competing" or "seedWrite" or "secondWrite"=>Handoff.End.CompetingWrite,
                    "missingCapture"=>Handoff.End.NoReceipt, "releaseAtWrite"=>Handoff.End.ReleaseAtWrite,
                    _=>Handoff.End.ExtraAfterHandoff };
                Check.That(h.Reason==expected,"215 "+variant+" ended "+h.Reason+" expected "+expected);
                if (expected==Handoff.End.Pair)
                {
                    Check.That(h.First==5933 && h.Second==5934 && h.Rebased==5932,"pair ends before the loaded solve");
                    Check.Near(h.RemovedY*1000f,-.554643f,.00002f,"one native correction removed");
                    Check.That(h.Errors.Max<=Handoff.NativeReadbackTolerance,"native geometry agrees with the original write");
                }
            }
        }
    }
}
