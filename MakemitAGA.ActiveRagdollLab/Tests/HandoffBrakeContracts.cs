using System;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using UnityEngine;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffAudit;
using Brake = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffBrake;
using Height = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffHeight;
using Native = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffActuation;
using Stance = MakemitAGA.ActiveRagdollLab.Physics.StanceLoadAdmission;

namespace ARL.Contracts
{
    internal static class HandoffBrakeContracts
    {
        internal static void Run()
        {
            Check.Run("189 prospective trigger, opposite sign and native positive controls", Prospective);
            Check.Run("189 two commands use current dt, signed parent feedback and an unchanged shoe", Continuation);
            Check.Run("189 full vector caps, clearance, clipping and immutable XZ", Bounds);
            Check.Run("189 joins the correct callback interval and admits the next loaded endpoint only", Joining);
            Check.Run("189 bounded STOP audit excludes partial, orphan and recovery windows", Censoring);
            Check.Run("189 STOP replay joins physical receipts, measured horizontal misses and native controls", Integration);
            Check.Run("189 replays 53 actual 188 formal rows without inferring missing PRE predictions", Historical);
        }

        private sealed class Port : Native.ITethers
        {
            public void AddLower(Vector3 delta) { }
            public void AddFoot(Vector3 delta) { }
        }

        // Issue the real 188 B commands on controlled PRE inputs, then return its three
        // recorded ordinary rows. The counterfactual itself has no port for actuator calls.
        private static Audit.Row[] Rows(Vector3 first,Vector3 second,Action<Audit.Row[]> setup=null)
        {
            var f=LeftReleaseContactContracts.Sample(); int origin=f.Local;
            var port=new Port(); var native=new Native();
            var start=HandoffHeightContracts.Row(f,Audit.Phase.Retained,origin);
            native.Visit(start,Native.Mode.Height,port);
            var rows=new Audit.Row[3];
            for (int i=0;i<3;i++)
            {
                f=LeftReleaseContactContracts.Next(f,i==1 ? .015f : .02f);
                var r=HandoffHeightContracts.Row(f,i==0 ? Audit.Phase.Ordinary : Audit.Phase.Formal,origin);
                r.Stay=1; r.Next=f.Local+1; r.HasLiveLoad=true;
                r.Height.FreeDelta=i==0 ? first : second;
                r.Height.Knee.Drag=i==1 ? 2f : 0f; r.Height.Ankle.Drag=1f;
                if (i==2) { r.Height.State=Height.Status.Endpoint; r.Height.Ankle=default; r.Height.Knee=default; }
                rows[i]=r;
            }
            setup?.Invoke(rows);
            for (int i=0;i<rows.Length;i++) rows[i].Actuation=native.Visit(rows[i],Native.Mode.Height,port);
            return rows;
        }
        private static Brake.Outcome Window(Audit.Row[] rows,out string report,int take=3,int omitted=0)
        {
            var b=new StringBuilder(); var r=rows[0];
            var o=Brake.AppendWindow(b,r.Origin,r.Frame.Local,rows,take,omitted,"RELEASE");
            report=b.ToString(); return o;
        }
        private static Brake.Trial Issue(in Audit.Row row,in Brake.Trial before)
        {
            var state=Brake.Issue(row,before,out var t);
            Check.That(state==Brake.Status.Complete,"issue "+state+" native "+row.Actuation.State);
            return t;
        }
        private static Vector3 V(float x,float y,float z=0f) => new Vector3(x,y,z);

        private static void Prospective()
        {
            var rows=Rows(V(.003f,-.008f),V(0f,-.008f));
            var r=rows[0]; var t=Issue(r,default);
            float room=MathF.Sqrt(Height.GuardGap*Height.GuardGap-.003f*.003f);
            Check.That(t.Choice==Brake.Decision.Brake && t.DeltaA<0f && t.Lower.Y<0f,"negative Foot–Lower calls for downward Lower");
            Check.Near(t.Lower.Y,-.008f+room,.00000002f,"minimal feasible translation at the predicted XZ");
            Check.Near(t.Gap.magnitude,Height.GuardGap,1e-7f,"3D guard, not the vertical component");
            Check.That(t.FootY==r.Actuation.FootNet.y && t.BaseGap.x==t.Gap.x && t.Gap.z==t.BaseGap.z,"shoe and tangents held");
            r.Nonzero=5; r.Stay=0; r.Unread=2; r.Next=999; r.Impulse=1e5f;
            var again=Issue(r,default);
            Check.That(again.Choice==t.Choice && again.DeltaA==t.DeltaA,"post-solve fields cannot select a command");
            foreach (var y in new[] {-.003f,0f,.003f,.009f})
            {
                rows=Rows(V(0f,y),V(0f,.002f));
                var h=Issue(rows[0],default); var n=Issue(rows[1],h);
                Check.That(h.Choice==Brake.Decision.Hold && h.KneeY==rows[0].Actuation.KneeNet.y && h.Lower.Y==0f &&
                    n.Choice==Brake.Decision.Hold && n.DeltaA==0f,"bit-identical native B when no extra braking is needed");
            }
        }

        private static void Continuation()
        {
            var rows=Rows(V(.003f,-.008f),V(.002f,-.012f));
            var h=Issue(rows[0],default); var next=Issue(rows[1],h);
            var law=rows[1].Height.Ankle; float dt=rows[1].Frame.Step.Dt;
            float comp=law.Kp*h.Lower.Y+law.Kd*h.Lower.V+h.DeltaV/dt;
            Check.Near(next.ParentComp,comp,1e-5f,"parent position, velocity and last completed delta V at current dt");
            Check.Near(law.Raw.y+comp+next.FootAmendment,rows[1].Actuation.FootNet.y,.00001f,"foot output preserved after changed parent feedback");
            float v=(h.Lower.V+next.DeltaA*dt)*(1f-rows[1].Height.Knee.Drag*dt);
            Check.Near(next.Lower.Y,h.Lower.Y+v*dt,1e-7f,"same offset propagated exactly once");
            Check.Near(next.DeltaV,v-h.Lower.V,1e-7f,"FF uses velocity increment");
            rows[1].Delta=h.BaseGap+Vector3.up*.0001f;
            rows[2].Delta=next.BaseGap+Vector3.up*.0001f;
            var o=Window(rows,out var log);
            Check.That(o.Reads==2 && o.Changed && !o.BaseGate && o.Gate && !o.BaseStrict && o.Strict,"both measured endpoints repairable in controlled trajectory");
            Check.That(log.Contains("forecastErrorBaseXYZmm=") && log.Contains("freeLowerMinusUpperXYZmm="),"serialized PRE versus future forecast residual");
        }

        private static void Bounds()
        {
            foreach (var pair in new[] {(.0052f,Brake.Decision.HorizontalHard),(.0049f,Brake.Decision.HorizontalReserve)})
            {
                var rows=Rows(V(pair.Item1,-.008f),V(0f,0f)); var t=Issue(rows[0],default);
                Check.That(t.Choice==pair.Item2 && t.DeltaA==0f && t.Gap.x==pair.Item1,"no claimed vertical remedy outside horizontal circle");
            }
            var limited=Rows(V(0,-.016f),V(0,0),rs=>{
                rs[0].Height.Knee.Raw=rs[0].Height.Knee.Issued=V(59.8f,0);
            });
            var clip=Issue(limited[0],default);
            Check.That(clip.Choice==Brake.Decision.BrakeLimited && clip.Gap.magnitude>Height.GuardGap &&
                V(59.8f,clip.KneeY).magnitude<=60.00001f,"3D residual budget bounds signed command");
            var knees=Rows(V(0,-.013f),V(0,0),rs=>rs[0].Height.FreeKnee=V(0,-.028f));
            var hard=Issue(knees[0],default);
            Check.That(hard.Choice==Brake.Decision.BrakeLimited && hard.Knee.magnitude<.03f && hard.Gap.magnitude>Height.GuardGap,"knee hard band cuts brake before overshoot is removed");
            var rows2=Rows(V(.003f,-.008f),V(.002f,-.012f),rs=>{
                rs[1].Height.Ankle.Raw=rs[1].Height.Ankle.Issued=V(59.9f,0f);
                rs[1].Height.Ankle.Selected=90f;
            });
            var prior=Issue(rows2[0],default);
            Check.That(Brake.Issue(rows2[1],prior,out _)==Brake.Status.Budget,"changed ankle raw would need extra reserve despite unchanged net target");
            var bad=rows2[0]; bad.Actuation.FootNet.x+=.01f;
            Check.That(Brake.Issue(bad,default,out _)==Brake.Status.NativeReceipt,"reject foreign XZ receipt");
            bad=rows2[0]; bad.Actuation.NextPred+=.001f;
            Check.That(Brake.Issue(bad,default,out _)==Brake.Status.SoleBand,"forecast and actual B height receipt must agree");
            bad=rows2[0]; bad.Actuation.Policy=Native.Mode.ReadOnly;
            Check.That(Brake.Issue(bad,default,out _)==Brake.Status.NativeReceipt,"no A as the physical baseline");
            bad=rows2[0]; bad.Height.Hips.RightRatio=1.2f;
            Check.That(Brake.Issue(bad,default,out _)==Brake.Status.Input,"reject over-budget right hip");
            bad=rows2[0]; bad.Height.Right.Foot.Precontact=true;
            Check.That(Brake.Issue(bad,default,out _)==Brake.Status.PeerActive,"right precontact outside cohort");
        }

        private static void Joining()
        {
            var rows=Rows(V(0,.001f),V(0,.001f));
            ref var endpoint=ref rows[2]; endpoint.Loads=Audit.Load.Full; endpoint.LiveLoaded=endpoint.GateEligible=true;
            endpoint.Nonzero=1; endpoint.Impulse=3f;
            var t=Issue(rows[0],default); var second=Issue(rows[1],t);
            Check.That(Height.Check(endpoint,false)==Height.Status.NativeLoad && Height.Check(endpoint,false,true)==Height.Status.Captured &&
                Height.Check(endpoint,true,true)==Height.Status.NativeLoad,"native H+2 endpoint permission cannot affect physical issue");
            Check.That(Brake.ReadNext(rows[1],endpoint,second,true,out var rd)==Brake.Status.Complete && rd.Strict,"H+2 upcoming load has no role in H+1 solve");
            var o=Window(rows,out _); Check.That(o.NativeJoined && o.Strict && !o.Changed,"known loaded window counted independently");
            var bad=rows[1]; bad.Unread=1;
            Check.That(Brake.ReadNext(bad,endpoint,second,true,out _)==Brake.Status.Callback,"reject unread preceding interval");
            bad=rows[1]; bad.Nonzero=1;
            Check.That(Brake.ReadNext(bad,endpoint,second,true,out _)==Brake.Status.Callback,"changed trajectory cannot borrow a normal impulse");
            bad=endpoint; bad.Loads &= ~Audit.Load.UpperPair;
            Check.That(Brake.ReadNext(rows[1],bad,second,true,out _)==Brake.Status.Input,"partial schedule is not an admitted endpoint");
            bad=endpoint; bad.Height.Lower--;
            Check.That(Brake.ReadNext(rows[1],bad,second,true,out _)==Brake.Status.Identity,"ankle parent identity must survive");
            bad=endpoint; bad.Height.Right.Foot.Body--;
            Check.That(Brake.ReadNext(rows[1],bad,second,true,out _)==Brake.Status.Identity,"right-foot continuity must survive");
            bad=endpoint; bad.Frame.Age=1f;
            Check.That(Brake.ReadNext(rows[1],bad,second,true,out _)==Brake.Status.Input,"stale sample cannot close pair");
            endpoint.Min=-.0003f; endpoint.Delta=V(.0049f,0f);
            o=Window(rows,out _); Check.That(o.Gate && o.BaseGate && !o.Strict,"native 5 mm and nonpenetrating 4.75 mm are independent");
        }

        private static void Censoring()
        {
            var rows=Rows(V(0,0),V(0,0));
            var o=Window(rows,out var log,2,1);
            Check.That(o.State==Brake.Status.Censored && o.Reads==1 && !o.Strict && log.Contains("baseStrict-trialStrict=NA") &&
                log.Contains("tailEnd-omitted=RELEASE|1"),"never pass a missing second endpoint");
            o=Window(rows,out _,3,2); Check.That(o.Reads==2 && o.Strict,"omissions after both measured targets are separate");
            rows[0].Phase=Audit.Phase.Recovery;
            o=Brake.AppendWindow(new StringBuilder(),rows[0].Origin,0,rows,3,0,"RELEASE");
            Check.That(o.State==Brake.Status.NoOrdinary && o.Commands==0 && !o.Strict,"recovery is a distinct handoff");
            rows=Rows(V(0,0),V(0,0)); rows[1].Origin++;
            o=Window(rows,out _); Check.That(o.State==Brake.Status.Clock && o.Reads==0,"no cross-window joins");
            var audit=new Audit(physicalComparison:true);
            string summary=audit.Seal();
            Check.That(summary.Contains("BRAKE_PHYSICAL_SUMMARY_V041900/windows-dropped-ordinary-pairMeasured=0|0|0|0") &&
                audit.Seal()==summary && !summary.Contains("BRAKE_SUMMARY_V041890"),"active empty ledger and idempotent STOP");
        }

        private static string RecordedWindow(Audit.Row[] rows)
        {
            var audit=new Audit(physicalComparison:true);
            var f=LeftReleaseContactContracts.Sample();
            var start=HandoffHeightContracts.Row(f,Audit.Phase.Proposal,f.Local);
            audit.Pre(start); audit.Confirm(f.Step,true);
            audit.Callback(f,f.Floor,true,"STAY",0f);
            foreach (var recorded in rows)
            {
                var r=recorded;
                var act=r.Actuation; var height=r.Height;
                r.Actuation=default; r.Height=default; r.Next=0; r.Stay=r.Nonzero=0;
                r.Impulse=0f; audit.Pre(r);
                audit.AttachPhysical(r.Frame.Step,height,act);
                audit.Callback(r.Frame,r.Frame.Floor,false,"STAY",recorded.Impulse);
            }
            var last=rows[2];
            var release=HandoffHeightContracts.Row(LeftReleaseContactContracts.Next(last.Frame),Audit.Phase.Boundary,f.Local);
            audit.Pre(release);
            return audit.Seal();
        }

        private static void Integration()
        {
            var rows=Rows(V(0,.001f),V(0,.001f));
            rows[2].Loads=Audit.Load.Full; rows[2].GateEligible=rows[2].LiveLoaded=true; rows[2].Nonzero=1; rows[2].Impulse=2f;
            string active=RecordedWindow(rows);
            var joined=Window(rows,out var replay);
            Check.That(active.Contains("formal-full-fullWithImpulse=3|1|1") && !active.Contains("BRAKE_WINDOW_V041890"),
                "production capture/confirm/attach/callback/seal records the physical result");
            Check.That(joined.NativeJoined && joined.BaseStrict && joined.Strict && !joined.Changed,
                "archived comparison preserves a joined control");
            rows[1].Delta=V(.0053f,-.004f);
            Window(rows,out replay);
            Check.That(replay.Contains("/decision=Hold") && replay.Contains("/measuredXZ=OVER_GATE") &&
                replay.Contains("/pairBase5-trial5-baseStrict-trialStrict=False|False|False|False"),"measured XZ failure does not leak into prior predictions");
            rows=Rows(V(0,-.012f),V(0,.001f)); // predictor pessimistic, actual next PRE was already centered
            rows[1].Delta=Vector3.zero;
            var outcome=Window(rows,out _);
            Check.That(outcome.BaseStrict && !outcome.Strict && outcome.Changed,"a false alarm reducing the margin is recorded as a loss");

        }

        private static float F(string[] row,int i) => float.Parse(row[i],CultureInfo.InvariantCulture);
        private static void Historical()
        {
            using var file=typeof(HandoffBrakeContracts).Assembly.GetManifestResourceStream("ARL.Contracts.LeftHandoff188");
            using var reader=new StreamReader(file);
            var all=reader.ReadToEnd().Split('\n',StringSplitOptions.RemoveEmptyEntries)
                .Where(line=>char.IsUpper(line[0])).Select(line=>line.Split('\t')).ToArray();
            Check.That(all.Length==53 && all.Count(r=>r[0]=="A")==21 && all.Count(r=>r[0]=="B")==32,"complete 188 formal denominators");
            var positives=new[] {"3384","4027","4906"};
            int real=0,strict=0,blanketLoss=0,unavailable=0;
            foreach (var group in all.GroupBy(row=>(arm:row[0],origin:row[1])))
            {
                var rows=group.OrderBy(row=>F(row,3)).ToArray();
                bool joined=false;
                foreach (var r in rows)
                {
                    Check.That(F(r,14)==F(r,3)+1 && F(r,13)==0 && (F(r,11)==255)==(F(r,12)>0),"closed receipt & actual complete schedule");
                    if (F(r,11)==255 && F(r,12)>0) { real++; joined=true; Check.That(F(r,15)>0,"signed native impulse"); }
                }
                Check.That(joined==(group.Key.arm=="B" && positives.Contains(group.Key.origin)),"historical hit windows");
                if (group.Key.arm!="B") continue;
                Check.That(rows[0][4]=="Ordinary" && rows[1][4]=="Formal" && rows[2][4]=="Formal" &&
                    F(rows[1],3)==F(rows[0],2)+1 && F(rows[2],3)==F(rows[0],2)+2,"paired PREs");
                Check.That(F(rows[0],16)==F(rows[0],17) && F(rows[1],16)==F(rows[1],17),"no additional 188 B knee lift at either ordinary command");
                bool pair=true, shifted=true;
                var low=float.NegativeInfinity; var high=float.PositiveInfinity;
                for (int i=1;i<=2;i++)
                {
                    var r=rows[i]; float x=F(r,5), y=F(r,6), z=F(r,7);
                    float horiz=x*x+z*z, radius=1000f*Height.GuardGap;
                    Check.That(F(r,8)>=0 && F(r,8)<=2 && F(r,9)>=0 && F(r,9)<=2,"measured and projected sole already clear");
                    pair &= horiz+y*y<=radius*radius;
                    shifted &= horiz+(y+4f)*(y+4f)<=radius*radius;
                    if (horiz>radius*radius) { low=float.PositiveInfinity; high=float.NegativeInfinity; }
                    else
                    {
                        float room=MathF.Sqrt(radius*radius-horiz);
                        low=MathF.Max(low,-y-room); high=MathF.Min(high,-y+room);
                    }
                    if (group.Key.origin=="5616" && i==1) Check.That(MathF.Sqrt(horiz)>5f,"XZ alone exceeds even the native 5 mm gate");
                }
                if (pair) strict++;
                if (pair && !shifted) blanketLoss++;
                Check.That(pair==joined,"the three positive controls actually passed both strict PREs");
                if (group.Key.origin=="2559")
                {
                    Check.Near(low,3.9333f,.002f,"shared geometric lower bound in mm");
                    Check.Near(high,4.5537f,.002f,"shared geometric upper bound in mm");
                }
                if (group.Key.origin=="5616") Check.That(low>high,"no vertical-only solution");
                // The original files do not preserve the two free prediction vectors.
                // Absence of the actual issue input must not turn this retrospective check into a detector score.
                var f=LeftReleaseContactContracts.Sample();
                var missing=HandoffHeightContracts.Row(f,Audit.Phase.Ordinary,f.Local-1); missing.HasLiveLoad=true;
                missing.Height=default; missing.Actuation=default;
                if (Brake.Issue(missing,default,out _)==Brake.Status.Input) unavailable++;
            }
            Check.That(real==6 && strict==3 && blanketLoss==2 && unavailable==5,"native six steps, three positives, blanket regression, historic trigger not measurable");
        }
    }
}
