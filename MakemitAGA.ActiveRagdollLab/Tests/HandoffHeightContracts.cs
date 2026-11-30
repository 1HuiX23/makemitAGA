using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using MakemitAGA.ActiveRagdollLab.Physics;
using UnityEngine;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffAudit;
using H = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffHeight;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;
using Command = MakemitAGA.ActiveRagdollLab.Model.HipAnchorPairReport.Command;

namespace ARL.Contracts
{
    internal static class HandoffHeightContracts
    {
        internal static void Run()
        {
            Check.Run("187 retained preparation spends only native Y room and preserves the shoe command", Actuators);
            Check.Run("187 ordinary handoff conditions exactly the next two PREs without borrowing a callback", Pair);
            Check.Run("187 two bodies, two hips, peer support, finite budgets and clocks stay bound", Boundaries);
            Check.Run("187 prospective clearance uses eight corner velocities around the advanced COM", Corners);
            Check.Run("187 replays the 90 measured 186 rows without inventing missing budget receipts", Historic);
        }

        private static H.Law Law(Vector3 issued) => new H.Law { Raw=issued, Issued=issued, Cap=60f, Selected=60f,
            Kp=600f, Kd=24f, Drag=0f, Hard=.03f };

        internal static Audit.Row Row(Frame f, Audit.Phase phase, int origin)
        {
            bool formal=phase!=Audit.Phase.Retained;
            var peer=new LandingPulseWindow.Foot { Step=f.Step, Source=f.Source, Age=f.Age, Local=f.Local+17,
                Root=f.Root, Body=-41, SourceContinuity=3, Floor=f.Floor };
            return new Audit.Row { Frame=f, Phase=phase, Origin=origin, Authorized=f.Floor, KnownGap=true, Measured=true,
                Predicted=true, Inside=true, Formal=formal, Strong=formal, Gait=new FootGaitEvidence(5,true,f.Floor,.001f,Vector3.up,0f,0f),
                Geometry="GATE", Base=phase==Audit.Phase.Ordinary ? "AWAIT_FRESH_FORMAL_CALLBACK" : formal ? "READY" : "FORMAL_OFF",
                Gate=formal ? "WAIT_CLEARANCE" : "NO_AUTHORIZED_CONTACT", Loads=Audit.Load.Collider,
                Delta=Vector3.up*.002f, Min=.001f, Pred=.001f,
                Height=new H.Input { State=H.Status.Captured, Step=f.Step, Source=f.Source, Local=f.Local, Upper=-21, Lower=-22, Foot=f.Body, Right=new H.Peer { Foot=peer },
                    Hips=new H.Hip { Known=true, Parent=-23, Left=-21, Right=-24, LeftN=3f, RightN=4f, LeftRatio=.5f, RightRatio=.5f },
                    Knee=Law(Vector3.zero), Ankle=Law(Vector3.zero), FreeDelta=Vector3.up*.003f,
                    FreeSole=.001f, FreeProjected=.001f } };
        }
        private static string Report(Audit.Row[] rows)
        {
            var b=new StringBuilder(); H.AppendWindow(b,rows[0].Origin,rows,rows.Length,"RELEASE"); return b.ToString();
        }

        private static void Actuators()
        {
            var f=LeftReleaseContactContracts.Sample();
            var r=Row(f,Audit.Phase.Retained,f.Local);
            r.Height.Knee=Law(new Vector3(48f,0f,0f)); r.Height.FreeDelta=Vector3.up*.024f;
            r.Height.Ankle=Law(new Vector3(0f,5f,0f));
            Check.That(H.Issue(r,default,out var t)==H.Status.Captured && t.KneeLimited,"saturated Lower solve");
            Check.Near(t.KneeY,36f,.00002f,"48 horizontal at 60 cap leaves 36 vertical");
            Check.Near(t.Lower.Y,36f*f.Step.Dt*f.Step.Dt,.000001f,"no teleport");
            Check.That(t.Foot.Y==0 && t.Foot.V==0 && t.FootY==5f,"no changed foot or reused extra contact impulse");
            var future=r; future.Nonzero=1; future.Unread=1; future.Impulse=3000f; future.Next=999;
            Check.That(H.Issue(future,default,out var independent)==H.Status.Captured && independent.Lower.Y==t.Lower.Y &&
                independent.FootY==t.FootY,"upcoming callback and endpoint cannot select a command");
            var n=Row(LeftReleaseContactContracts.Next(f,.01f),Audit.Phase.Retained,f.Local);
            n.Height.Knee.Drag=2f;
            Check.That(H.Issue(n,t,out var second)==H.Status.Captured,"new physical dt and native command");
            Check.Near(second.CancelParent,n.Height.Ankle.Kp*t.Lower.Y+n.Height.Ankle.Kd*t.Lower.V+t.Lower.V/.01f,.0001f,"parent feedforward uses current dt");
            Check.Near(second.Lower.V,(t.Lower.V+second.KneeY*.01f)*.98f,.00001f,"multi-step state retains velocity and drag");
            Check.That(second.Foot.V==0f && second.Foot.Y==0f,"plant unaffected across steps");
            var backed=r; backed.Height.FreeKnee=Vector3.right*.031f;
            Check.That(H.Issue(backed,default,out _)==H.Status.HardGap,"30 mm joint hard gate");
            backed=r; backed.Height.Knee=Law(new Vector3(60f,0,0));
            Check.That(H.Issue(backed,default,out var zero)==H.Status.Captured && zero.KneeY==0 && zero.KneeLimited,"no normal authority left");
            long bytes=GC.GetAllocatedBytesForCurrentThread();
            for(int j=0;j<1000;j++) H.Issue(r,default,out _);
            Check.That(GC.GetAllocatedBytesForCurrentThread()==bytes,"hot pure forecast does not allocate");
        }

        private static Audit.Row[] Sequence()
        {
            var f=LeftReleaseContactContracts.Sample(); int o=f.Local;
            var steps=new[] {Audit.Phase.Retained,Audit.Phase.Ordinary,Audit.Phase.Formal,Audit.Phase.Formal,Audit.Phase.Formal};
            var rows=new Audit.Row[steps.Length];
            for(int j=0;j<steps.Length;j++)
            {
                rows[j]=Row(f,steps[j],o); rows[j].Stay=1; rows[j].Next=f.Local+1;
                f=LeftReleaseContactContracts.Next(f);
            }
            rows[0].Nonzero=1;
            rows[1].Height.FreeSole=rows[2].Min=.006f; rows[1].Height.FreeProjected=rows[2].Pred=.012f;
            rows[2].Height.FreeSole=rows[3].Min=.009f; rows[2].Height.FreeProjected=rows[3].Pred=.011f;
            rows[2].Delta=Vector3.up*.006f; rows[3].Delta=Vector3.up*.009f;
            rows[3].Height.State=H.Status.Endpoint; rows[3].Height.Ankle=default; rows[3].Height.Knee=default;
            return rows;
        }
        private static void Pair()
        {
            var rows=Sequence(); string s=Report(rows);
            Check.That(s.Contains("/end=Complete/eligible-guarded-nonpenetrating=2|2|2/pairGuard-pairClear=True|True"),s);
            Check.That(s.Contains("/issued-firstCut=3|NA") && !s.Contains("/local="+rows[4].Frame.Local+"/"),"last PRE requires no next actuator or later lucky sample");
            rows[2].Base="NO_AUTHORIZED_NORMAL"; s=Report(rows);
            Check.That(s.Contains("eligible-guarded-nonpenetrating=1|1|1/pairGuard-pairClear=False|False"),"both authorized PREs required");
            rows=Sequence(); rows[1].Nonzero=1; s=Report(rows);
            Check.That(s.Contains("/end=ContactUnknown") && s.Contains("pairGuard-pairClear=False|False"),"formal nonzero cannot be reused");
            rows=Sequence(); rows[1].Unread=1; Check.That(Report(rows).Contains("/end=ContactUnknown"),"unread is unknown");
            rows=Sequence(); rows[2].Delta.x=.0051f;
            Check.That(Report(rows).Contains("pairGuard-pairClear=False|False"),"vertical change cannot fix excessive XZ");
            rows=Sequence();
            H.Issue(rows[0],default,out var prep); H.Issue(rows[1],prep,out var first); H.Issue(rows[2],first,out var second);
            rows[3].Pred=-.0005f-second.Foot.Y-second.Foot.V*rows[3].Frame.Step.Dt;
            Check.That(Report(rows).Contains("pairGuard-pairClear=True|False"),"nonpenetration stricter than guarded band");
            rows=Sequence(); Array.Resize(ref rows,3); Check.That(Report(rows).Contains("/end=Censored"),"truncated pair");
            rows=Sequence(); rows[1].Phase=Audit.Phase.Recovery; Check.That(Report(rows).Contains("/end=NoOrdinary"),"recovered contact is a different cohort");

            var audit=new Audit(); var r=Sequence(); var proposal=r[0]; proposal.Phase=Audit.Phase.Proposal; proposal.Height=default;
            audit.Pre(proposal); audit.AttachHeight(proposal.Frame.Step,r[0].Height);
            Check.That(!audit.WantsHeight(proposal.Frame.Step),"left-only proposal cannot collect authority");
            audit.Confirm(proposal.Frame.Step,true); audit.AttachHeight(proposal.Frame.Step,r[0].Height);
            for(int j=1;j<r.Length;j++)
            {
                var x=r[j]; x.Height=default; audit.Pre(x);
                Check.That(audit.WantsHeight(x.Frame.Step)==(j<=3) && audit.HeightReadbackOnly==(j==3),"capture horizon "+j);
                audit.AttachHeight(x.Frame.Step,r[j].Height);
            }
            Check.That(audit.Seal().Contains("pairGuard-pairClear=True|True"),"actual window stages, confirms and joins typed inputs");
        }

        private static void Boundaries()
        {
            var r=Sequence()[1]; var saved=r;
            void Reject(H.Status expected) { Check.That(H.Issue(r,default,out _)==expected,expected.ToString()); r=saved; }
            r.Height=default; Reject(H.Status.MissingReceipt);
            r.Height.State=H.Status.Pulse; Reject(H.Status.Pulse);
            r.Frame.Age=.11253f; Reject(H.Status.Stale); r.Frame.Age=float.NaN; Reject(H.Status.Stale);
            r.Loads=Audit.Load.Full; Reject(H.Status.NativeLoad); r.LiveLoaded=true; Reject(H.Status.NativeLoad);
            r.Height.Ankle.Issued=Vector3.up*80; r.Height.Ankle.Raw=r.Height.Ankle.Issued; r.Height.Ankle.Selected=80; Reject(H.Status.Reserve);
            r.Height.Knee.Raw.x=float.NaN; Reject(H.Status.Law); r.Height.Ankle.Issued.x=4; Reject(H.Status.Law);
            r.Height.Source.Time+=1f; Reject(H.Status.Clock); r.Height.Local--; Reject(H.Status.Clock);
            r.Height.Right.Foot.Source.Sequence--; Reject(H.Status.Peer); r.Height.Right.Foot.Floor--; Reject(H.Status.Peer);
            r.Height.Right.Foot.Body=r.Frame.Body; Reject(H.Status.Peer); r.Height.Right.Loaded=true; Reject(H.Status.PeerSupport);
            r.Height.Hips.LeftRatio=1.02f; Reject(H.Status.HipBudget); r.Height.Hips.RightGap=float.NaN; Reject(H.Status.HipBudget);
            r.Height.Hips.Known=false; Reject(H.Status.HipPair); r.Height.Lower=r.Height.Foot; Reject(H.Status.LegIdentity);
            r.Delta=Vector3.forward*.03f; Reject(H.Status.HardGap); r.Inside=false; Reject(H.Status.Floor);
            var rows=Sequence(); rows[2].Height.Right.Foot.SourceContinuity++; Check.That(Report(rows).Contains("/end=Peer/"),"no right continuity bridge");
            rows=Sequence(); rows[2].Frame.Local++; Check.That(Report(rows).Contains("/end=Clock/"),"no skipped PRE");
            rows=Sequence(); rows[2].Height.Hips.Parent--; Check.That(Report(rows).Contains("/end=LegIdentity/"),"same physical pelvis");
            rows=Sequence();
            rows[0].Height.Right.Loaded=rows[0].Height.Right.Foot.Active=rows[0].Height.Right.Geometry=rows[0].Height.Right.Inside=rows[0].Height.Right.Normal=true;
            rows[1].Height.Right.Foot.Was=true; Check.That(Report(rows).Contains("/end=PeerSupport/"),"cut when measured opposite load is released");
            rows=Sequence();
            for (int j=0;j<2;j++)
            {
                rows[j].Height.Right.Loaded=rows[j].Height.Right.Foot.Active=rows[j].Height.Right.Geometry=true;
                rows[j].Height.Right.Inside=rows[j].Height.Right.Normal=true;
            }
            rows[1].Height.Right.Foot.Was=true; rows[1].Height.Right.Min=.003f;
            Check.That(Report(rows).Contains("/end=PeerSupport/"),"measured supporting shoe lifts out of band");
            var shortLog=new StringBuilder();
            H.AppendWindow(shortLog,rows[0].Origin,rows,1,"RELEASE",2,rows[1].Frame.Local);
            Check.That(shortLog.ToString().Contains("/handoff="+rows[1].Frame.Local+"/") && shortLog.ToString().Contains("/end=Censored"),"truncation cannot hide an observed ordinary handoff");
            var l=new Command { JointSolved=true, Step=r.Frame.Step, Fixed=5, ParentId=-3, ChildId=-5, Force=Vector3.up*4f,PeerForce=Vector3.right*3f };
            var p=l; p.Fixed=7; p.ChildId=-7; p.Force=l.PeerForce; p.PeerForce=l.Force;
            Check.That(H.Hip.Pair(l,p,r.Frame.Step,5,7).Bounded && H.Hip.Pair(l,p,r.Frame.Step,5,7).RightN==3f,"both post-clamp hip commands, different leg local counters");
            p.ReceiverBudgetRatio=float.NaN; Check.That(!H.Hip.Pair(l,p,r.Frame.Step,5,7).Bounded,"no implicit finite budget");
            p.PeerForce=Vector3.zero; Check.That(!H.Hip.Pair(l,p,r.Frame.Step,5,7).Known,"foreign joint solution");
        }

        private static void Corners()
        {
            var box=new RightKneePivot.Frame { Dt=.02f, Center=Vector3.right*.01f, Half=new Vector3(.15f,.02f,.04f), FloorCenter=Vector3.zero,FloorHalf=Vector3.up*.1f };
            var foot=new RightFootLandingForecast.Result { R=Quaternion.identity, Foot=Vector3.up*.125f, Com=Vector3.up*.12f, W=Vector3.forward*3 };
            float expected=.125f-.02f-.1f+(.2f+3f*(.01f-.15f))*.02f;
            Check.Near(H.Projected(box,foot,Vector3.up*.2f),expected,1e-7f,"rolling corner changes projected floor distance");
        }

        private static void Historic()
        {
            using var file=typeof(HandoffHeightContracts).Assembly.GetManifestResourceStream("ARL.Contracts.LeftHandoff186");
            using var reader=new StreamReader(file);
            var rows=reader.ReadToEnd().Split('\n',StringSplitOptions.RemoveEmptyEntries).Skip(2).Select(s=>s.Split('\t')).ToArray();
            float F(string s)=>float.Parse(s,CultureInfo.InvariantCulture);
            int I(string s)=>int.Parse(s,CultureInfo.InvariantCulture);
            var targets=rows.Where(r=>r[1]=="Retained").ToArray();
            var formal=rows.Where(r=>r[1]=="Ordinary" || r[1]=="Formal").ToArray();
            Check.That(rows.Length==90 && targets.Length==56 && targets.Sum(r=>I(r[18]))==56 && targets.Sum(r=>I(r[19]))==55,"native retained ledger");
            Check.That(formal.Length==28 && formal.All(r=>r[16]=="2" && r[19]=="0" && r[20]=="0") && formal.Count(r=>r[14]=="WAIT_CLEARANCE")==21 &&
                formal.Count(r=>r[14]=="WAIT_PREDICTED_CLEARANCE")==2,"formal wait predicates and true zero callbacks");
            int[] origin={3270,4030,4805,5561}, h={3282,4043,4817,5573}, duration={4,4,15,5};
            for(int j=0;j<h.Length;j++)
            {
                var group=formal.Where(r=>I(r[0])==origin[j]).ToArray();
                Check.That(group.Length==duration[j] && I(group[0][4])==h[j] && group[0][13]=="AWAIT_FRESH_FORMAL_CALLBACK" &&
                    F(group[0][9])>7f && F(group[1][12])>2f,"measured first handoff and predicted lift "+h[j]);
                var first=targets.First(r=>I(r[0])==origin[j]);
                var f=LeftReleaseContactContracts.Sample(I(first[4]),I(first[3]),I(first[5]),-12,F(first[6])*.001f);
                var sample=Row(f,Audit.Phase.Retained,origin[j]); sample.Height=default;
                Check.That(H.Issue(sample,default,out _)==H.Status.MissingReceipt,"historic rows contain no native actuator record");
            }
            // Purely geometric historical upper bound. An identical vertical shift of the
            // shoe must satisfy both endpoints; this cannot certify an actuator command.
            int Fits(float lo,float radius)
            {
                int windows=0;
                foreach (var g in formal.GroupBy(r=>r[0]))
                {
                    int last=0; float priorLo=0f, priorHi=0f;
                    foreach (var r in g)
                    {
                        if (r[1]!="Formal" || r[13]!="READY" || r[17]!="True" || F(r[7])>100f) continue;
                        float x=F(r[8]),z=F(r[10]),y=F(r[9]);
                        float room=radius*radius-x*x-z*z;
                        if (room<0f) continue;
                        float v=MathF.Sqrt(room),m=F(r[11]),p=F(r[12]);
                        float a=MathF.Max(0f,MathF.Max(MathF.Max(m-2f,p-2f),y-v));
                        float b=MathF.Min(MathF.Min(m-lo,p-lo),y+v);
                        if (a>b) continue;
                        int n=I(r[4]);
                        if (last==n-1 && MathF.Max(a,priorLo)<=MathF.Min(b,priorHi)) { windows++; break; }
                        last=n; priorLo=a; priorHi=b;
                    }
                }
                return windows;
            }
            Check.That(Fits(-3f,5f)==4 && Fits(-1.75f,4.75f)==3 && Fits(0f,4.75f)==2,"186 full-segment free translations, distinct from H+1/+2 native-budget trials");
            var stale=rows.Single(r=>r[1]=="Boundary" && r[0]=="2649"); Check.That(F(stale[7])>100f && formal.All(r=>r[0]!="2649"),"stale window had no ordinary contact");
            var stop=rows.Single(r=>r[1]=="StopControl"); Check.That(stop[4]=="2930" && stop[21]=="2931" && stop[16]=="255" && F(stop[23])>5.8f,"independent loaded control");
            Check.That(rows.Count(r=>r[1]!="Boundary" && r[22]!="NA")==17 && stop[22]=="NA","known material travel cannot be inferred for missing samples");
        }
    }
}
