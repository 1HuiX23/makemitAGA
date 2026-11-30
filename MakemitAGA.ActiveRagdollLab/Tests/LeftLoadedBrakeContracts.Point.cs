using System;
using System.Linq;
using System.Text;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Physics;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.LeftLoadedAnkleAudit;
using Brake = MakemitAGA.ActiveRagdollLab.Physics.LeftLoadedAnkleBrake;
using Rise = MakemitAGA.ActiveRagdollLab.Physics.LeftSupportAnkleRise;
using Clock = ARL.Contracts.LeftReleaseContactContracts;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;

namespace ARL.Contracts
{
    internal static partial class LeftLoadedBrakeContracts
    {
        private const string PointWindow="LEFT_LOADED_POINT_WINDOW_V042300";
        private static void PointTests()
        {
            Check.Run("230 two 229 native gates constrain the 1-3 step ankle forecast and paired pulse",PointArchive);
            Check.Run("230 same-state knee feedback and native endpoints preserve a failed gate and a changed peer",PointStream);
            Check.Run("230 live knee receipt is replaced once and the observer never issues a second pulse",PointAppliedReceipt);
            Check.Run("230 projected point travel uses elapsed solve time, both signs and validated evidence",PointMotionChecks);
        }

        private static Rise.Solve RecordedTravel(string[] p) => new Rise.Solve {
            From=int.Parse(p[2])-1, To=int.Parse(p[2]), Before=Vec(p[5]), After=Vec(p[4]),
            LowerY=F(p[9])*.001f, FootY=F(p[10])*.001f, ComY=F(p[11])*.001f, LeverY=F(p[12])*.001f,
            PostLowerVy=F(p[13]), ReadImpulse=true, GroundY=5.7f
        };

        private static Brake.Context PointCommand(Frame f,string[] p)
        {
            var c=Command(f);
            c.UpperMass=6.99999952f; c.UpperDrag=.25f;
            c.Raw=c.Issued=Vec(p[14]); c.LowerV=Vec(p[15]); c.KnownImpulse=Vec(p[16]);
            c.KneeImpulse=c.Issued*(c.Mass*f.Step.Dt); c.UpperImpulse=-Vector3.up*c.KneeImpulse.y;
            c.Knee=Vec(p[17]); c.KneeV=Vec(p[18]); c.Hip=Vec(p[19]); c.HipV=Vec(p[20]);
            return c;
        }

        private static void PointArchive()
        {
            var data=Fixture("LeftAnklePoint229").ToArray();
            int count=0;
            foreach (var p in data.Where(s=>s[0]=="P"))
            {
                int origin=int.Parse(p[2]), h=int.Parse(p[3]);
                var c=PointCommand(Clock.Sample(local:origin,dt:F(p[8])*.001f),p);
                var solved=RecordedTravel(p);
                // Origin 2639 already published a real carry. This flat-floor archive retained
                // its final normal component. Keep XZ, and replace the old lower/upper pair once.
                var shift=Vector3.up*(F(p[22])-c.Issued.y);
                c.Raw=c.Issued+=shift; c.KnownImpulse+=shift*(c.Mass*c.Frame.Step.Dt);
                c.KneeImpulse=c.Issued*(c.Mass*c.Frame.Step.Dt); c.UpperImpulse=-Vector3.up*c.KneeImpulse.y;
                Check.That(LoadedAnklePoint.Measure(solved,c.Frame.Step.Dt,out var m),"measured vertical components close");
                Check.That(LoadedAnklePoint.Forecast(m,solved.After,c,out var path) && path.FirstGate==h,"PRE-only lead at "+origin);
                var t=Brake.ChoosePoint(c,solved.After,path);
                var limit=Brake.PointBudgetLimit(c,solved.After,h);
                float expected=origin switch {2639=>30.249f,2640=>31.843f,5622=>30.933f,5623=>30.670f,_=>30.240f};
                Check.Near(path.At(h).magnitude*1000f,expected,.002f,"forecast before reading the gate");
                float cap=origin switch {2639=>1.040f,2640=>5.321f,5622=>.974f,5623=>-.311f,_=>-1.436f};
                Check.Near(t.VelocityLimit,cap,.002f,"current lower COM speed allowance");
                Check.That(t.State==(origin==2639 ? Brake.Status.Feasible : origin==2640 || origin==5622 ? Brake.Status.SpeedLimit : Brake.Status.NoUpwardSpeed),"real budget decision");
                if (origin==2639) Check.Near(t.DownA,.634f,.002f,"little room after the already-issued carry");
                Check.That(cap>0f ? limit.State==Brake.Status.Feasible && Brake.ValidPair(c,limit) :
                    limit.State==Brake.Status.NoUpwardSpeed,"limit obeys actual speed, knee/hip and original net pair");
                count++;
            }
            Check.That(count==5,"only five archived origins have the required native input");
            var normal=data.Where(x=>x[0]=="C").ToArray();
            Check.That(normal.Length==3 && normal.All(x=>F(x[5].Split('|')[2])>1.5f && F(x[4].Split('|')[1])<6f && F(x[6])>0f),
                "healthy three-solve motion also has a rising ankle lever");
            foreach (var row in normal)
            {
                float dt=F(row[3])*.001f;
                var terms=row[5].Split('|');
                var after=Vec(row[8]);
                var planar=(after-Vec(row[7]))/dt;
                planar.y=0f;
                var motion=new LoadedAnklePoint.Motion { PlanarVelocity=planar, RelativeComVy=F(terms[1])*.001f/dt,
                    RelativeLeverVy=F(terms[2])*.001f/dt };
                Check.That(!LoadedAnklePoint.NearGate(motion,after,dt),"normal positive load stays in the low-risk control group at "+row[2]);
            }
        }

        // Feed the normal PRE / native command / peer / settle / gate entry points. The first
        // bootstrap solve supplies an earlier positive reading only. It is never used for the
        // tested prediction. The published carry has an independent final-normal test above.
        private static string RecordedPointRun(int gate,bool earlyStop=false)
        {
            var data=Fixture("LeftAnklePoint229").Where(s=>s[0]!="C" && int.Parse(s[1])==gate).ToArray();
            var pre=data.Where(x=>x[0]=="P").ToDictionary(x=>int.Parse(x[2]));
            int start=pre.Keys.Min();
            float dt=F(pre[start][8])*.001f;
            var audit=new Audit(pointForecast:true);
            Frame Fm(int n)=>Clock.Sample(local:n,source:n,shared:n,dt:dt);
            var oldest=RecordedTravel(pre[start]);
            var seed=new Rise.Solve { From=start-2,To=start-1,Before=oldest.Before,After=oldest.Before,ReadImpulse=true,GroundY=5.7f };
            audit.Pre(Row(Fm(start-2))); audit.Settle(Fm(start-1),-13,Fm(start).Floor,true,seed,default);
            audit.Pre(Row(Fm(start-1))); audit.Settle(Fm(start),-13,Fm(start).Floor,true,oldest,default);
            for (int n=start;n<gate;n++)
            {
                var p=pre[n]; var f=Fm(n); var next=Fm(n+1); var c=PointCommand(f,p);
                var endpoint=data.Single(x=>x[0]=="E" && x[2]==p[2] && x[3]=="1");
                if (p[21]=="Carry|Applied")
                {
                    var dy=F(p[22])-c.Issued.y; c.Raw.y=c.Issued.y=F(p[22]);
                    c.KnownImpulse.y+=dy*c.Mass*dt;c.KneeImpulse.y+=dy*c.Mass*dt;c.UpperImpulse.y=-c.KneeImpulse.y;
                }
                if (endpoint[8].StartsWith("2|",StringComparison.Ordinal)) c.RightMask=LeftHandoffAudit.Load.Collider;
                audit.Pre(Row(f)); audit.Context(c);
                var peer=next; peer.Body=c.Right.Foot.Body; peer.Local=c.RightLocal+1; peer.Continuity=c.Right.Foot.SourceContinuity;
                var peerSolve=Solve(f,3f,3f); peerSolve.From=c.RightLocal; peerSolve.To=peer.Local;
                audit.PeerSettled(peer,true,peerSolve);
                var actual=pre.TryGetValue(n+1,out var following) ? RecordedTravel(following) :
                    new Rise.Solve { From=n, To=n+1, Before=Vec(p[4]), After=Vec(endpoint[4]) };
                actual.ReadImpulse=true;actual.GroundY=F(endpoint[7]);
                var points=new Audit.Points { Known=true, Knee=Vec(endpoint[5]), Hip=Vec(endpoint[6]) };
                audit.Settle(next,-13,f.Floor,true,actual,points);
                if (earlyStop) break;
            }
            if (!earlyStop) audit.Gate(Fm(gate),-13);
            return Finished(audit);
        }

        private static void PointStream()
        {
            foreach (var sample in new[]{(2641,2639,2,31.8246f,31.6877f),(2641,2640,1,float.NaN,30.5694f),
                (5625,5622,3,float.NaN,30.0077f)})
            {
                var (gate,origin,h,chosen,ceiling)=sample;
                var line=RollingLine(RecordedPointRun(gate),PointWindow,"/origin="+origin+"/");
                var last=Field(line,"H"+h+"-end-native-error-ankle-knee-hipMm-groundNs-support").Split('|');
                Check.That(last[0]==gate.ToString() && F(last[6])>5f && Field(line,"closure-solves")=="Gate"+h+"|"+h,"real fully loaded gate endpoint");
                Check.That(last[7]==(gate==5625 ? "False" : "True"),"a changed peer mask is distinct from a valid geometry endpoint");
                if (float.IsNaN(chosen)) Check.That(last[3]=="NA","out-of-budget target has no simulated endpoint");
                else Check.Near(F(last[3]),chosen,.002f,"ordinary knee feedback after the single pulse");
                Check.Near(F(Field(line,"limitH"+h+"-ankle-knee-hipMm").Split('|')[0]),ceiling,.002f,"actual native endpoint plus bounded one-pulse response");
                Check.That(Field(line,"limitReads-cut-firstOver")==h+"|None|"+h,"even the budget ceiling crossed the native gate");
            }
            var truncated=RecordedPointRun(5625,true);
            Check.That(!truncated.Contains("closure-solves=Gate") && truncated.Contains("closure-solves=Stop|1"),"manual stop never supplies the missing gate endpoints");
        }

        private static void PointAppliedReceipt()
        {
            var a=new Audit(physical:Brake.Mode.Apply,pointForecast:true);
            var f=Clock.Sample(dt:.0166666679f);
            foreach (var (before,after) in new[]{(18f,18f),(18f,18f),(18f,18f),(18f,18f),(18f,21.5f),(21.5f,25f)})
            {
                a.Pre(Row(f));var next=Clock.Next(f,f.Step.Dt);var solve=Solve(f,before,after);
                solve.LowerY=solve.ComY=solve.After.y-solve.Before.y;
                solve.PostLowerVy=solve.LowerY/f.Step.Dt;
                a.Settle(next,-13,f.Floor,true,solve,default);f=next;
            }
            a.Pre(Row(f));var c=Command(f);var pair=new Pair();
            Check.That(a.DecidePhysical(c,Brake.Mode.Apply,pair)==Brake.Issue.Applied,"existing physical owner accepted its original warning");
            c.OnPhysicalTrajectory=a.PhysicalTrajectory;a.Context(c);
            var end=Clock.Next(f,f.Step.Dt);RightPeer(a,end,c,0f);
            a.Settle(end,-13,f.Floor,true,Solve(f,25f,31f),new Audit.Points { Known=true, Knee=.004f*Vector3.up, Hip=.002f*Vector3.up });
            a.Gate(end,-13);
            var first=Finished(a);var b=new StringBuilder();a.Append(b);
            var input=first.Split('\n').Single(x=>x.StartsWith("LEFT_LOADED_POINT_INPUT_V042300/") && Field(x,"epoch-shared-local-source").Split('|')[2]==f.Local.ToString());
            var values=Field(input,"raw-issued-finalA").Split('|');
            Check.That(Field(input,"amended")=="True" && (Vec(values[1])-c.Issued).magnitude<.00001f &&
                (Vec(values[2])-pair.Net).magnitude<.00001f && (pair.Net-c.Issued).magnitude>.01f,"records the published command and the pristine one separately");
            Check.That(pair.LowerCalls==1 && pair.UpperCalls==1 && pair.Published==1 && b.ToString().Contains(input),"repeated readback cannot publish an impulse");
        }

        private static void PointMotionChecks()
        {
            var f=Clock.Sample(dt:.02f);var c=Command(f);
            var s=Solve(f,20,21);s.LowerY=.001f;s.ComY=-.0005f;s.LeverY=.0015f;s.PostLowerVy=-.025f;
            Check.That(LoadedAnklePoint.Measure(s,.02f,out var m),"descending COM and rising lever are independent");
            c.LowerV=Vector3.up*s.PostLowerVy; c.KnownImpulse=default; c.LowerDrag=0;
            c.Frame.Step.Dt=.01f;
            Check.That(LoadedAnklePoint.Forecast(m,s.After,c,out var p),"mixed dt usable");
            Check.Near(p.Three.y,.0225f,.000001f,"0.05 m/s for three 10 ms intervals");
            s.LeverY=.004f;Check.That(!LoadedAnklePoint.Measure(s,.02f,out _),"inconsistent decomposition cannot create a forecast");
            Check.That(!LoadedAnklePoint.Measure(s,0f,out _),"invalid physical time");
            c.Frame.Step.Dt=float.NaN;Check.That(!LoadedAnklePoint.Forecast(m,s.After,c,out _),"nonfinite PRE step");
        }
    }
}
