using System;
using System.Linq;
using UnityEngine;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.LeftLoadedAnkleAudit;
using Brake = MakemitAGA.ActiveRagdollLab.Physics.LeftLoadedAnkleBrake;
using Clock = ARL.Contracts.LeftReleaseContactContracts;

namespace ARL.Contracts
{
    internal static partial class LeftLoadedBrakeContracts
    {
        private static void Native203()
        {
            var data=Fixture("LeftLoadedFeedback203").Where(r=>r[1]=="B1").ToArray();
            var cmds=data.Where(r=>r[0]=="P").ToDictionary(r=>int.Parse(r[2].Split('|')[2]));
            var rows=data.Where(r=>r[0]=="S").ToArray();
            var ends=data.Where(r=>r[0]=="E").ToArray();
            var right=data.Where(r=>r[0]=="R").ToArray();
            int origin=cmds.Keys.Min();
            float dt=F(rows[0][3])*.001f;
            var f=Clock.Sample(local:2662,shared:5357,source:5256,dt:dt);
            var a=new Audit(rolling:true,reference:true,physical:Brake.Mode.Apply,upwardLimit:Brake.Mode.Observe);
            var pair=new Pair();
            var before=Vector3.up*(F(rows[0][4].Split('|')[0])*.001f);
            foreach (var row in rows)
            {
                Check.That(row[2].StartsWith(f.Local+"|"),"203 successive solved intervals");
                a.Pre(Row(f)); int h=f.Local-origin;
                var c=h>=0 ? RecordedCommand(f,cmds[f.Local]) : Command(f);
                var issue=a.DecidePhysical(c,Brake.Mode.Apply,pair,Brake.Mode.Observe);
                Check.That(issue==(h==0 ? Brake.Issue.Applied : h>0 ? Brake.Issue.Observed : Brake.Issue.None),"203 B1 timeline");
                if (h==0) Check.Near(-pair.Lower.y,8.473533f,.00008f,"203 real origin single pulse");
                c.OnPhysicalTrajectory=a.PhysicalTrajectory;a.Context(c);
                var next=Clock.Next(f,dt);
                var solve=Solve(f,0f,0f);solve.Before=before;solve.GroundY=F(row[6]);
                var points=new Audit.Points();
                if (h>=0)
                {
                    var xyz=ends[h][3].Split('|').Select(Vec).ToArray();
                    solve.After=xyz[0];points=new Audit.Points {Known=true,Knee=xyz[1],Hip=xyz[2]};
                    var peer=next;peer.Body=c.Right.Foot.Body;peer.Local=c.RightLocal+1;peer.Continuity=c.Right.Foot.SourceContinuity;
                    var ps=Solve(f,0f,F(right[h][3]));ps.From=c.RightLocal;ps.To=peer.Local;
                    a.PeerSettled(peer,true,ps);
                }
                else solve.After=next.Local==origin ? Vec(cmds[origin][3]) : Vector3.up*(F(row[4].Split('|')[1])*.001f);
                a.Settle(next,c.Lower,next.Floor,true,solve,points);
                if (solve.After.magnitude>=Brake.Gate) a.Gate(next,c.Lower);
                f=next;before=solve.After;
            }
            var report=Finished(a);
            Check.That(pair.Published==1 && Field(RollingLine(report,"LEFT_LOADED_BRAKE_V042030"),"end-local")=="AnkleGate|2671",
                "A physically reproduces only the 203 B origin and its gate on recorded endpoints");
            var step=RollingLine(report,"LEFT_KNEE_UPWARD_LIMIT_V042040","origin-h-local-source=2668|2|2670|5264");
            var outcome=Field(step,"end-ankle-knee-hipMm-leftGroundNs-rightMask-ankleMm").Split('|');
            Check.Near(F(outcome[1]),33.116974f,.00005f,"native gate ankle");
            Check.Near(F(outcome[4]),5.551484f,.00001f,"final signed support impulse");
            Check.That(outcome[5]=="0" && Field(step,"lower-upperNative")=="NotCalled|NotCalled" &&
                Field(RollingLine(report,"LEFT_KNEE_UPWARD_RECOVERY_V042040"),"firstFreeNormalA")=="NA","unloaded peer and censored free solve");
            Check.Near(F(outcome[6]),1.520934f,.00001f,"terminal right ankle survived the native left stop");
        }

        private static void FeedbackReplay()
        {
            var data=Fixture("LeftLoaded202").Concat(Fixture("LeftLoadedFeedback203")).ToArray();
            foreach (string run in new[]{"A01","B01","B1"})
            {
                float[] expected=run switch {
                    "A01"=>new[]{30.7678f,30.0997f,29.6650f},
                    "B01"=>new[]{29.9237f,28.3850f,28.3850f},
                    _=>new[]{33.1170f,31.1077f,29.6849f} };
                var commands=data.Where(r=>r[0]=="P" && r[1]==run).OrderBy(r=>int.Parse(r[2].Split('|')[2])).ToArray();
                var ends=data.Where(r=>r[0]=="E" && r[1]==run).ToArray();
                for (int slots=0;slots<=2;slots++)
                {
                    var joints=FeedbackEndpoint(commands,ends,run=="B1",slots);
                    Check.Near(joints.x,expected[slots],.0004f,"conditional ankle "+run+" slots="+slots);
                    if (run=="B1" && slots==2)
                    {
                        Check.Near(joints.y,9.5580f,.0003f,"conditional knee");
                        Check.Near(joints.z,2.8223f,.0003f,"conditional hip");
                    }
                }
            }
        }

        // Replay the measured upright, fully loaded intervals. Re-evaluate the normal knee spring and damper
        // on the two perturbed bodies. Other actuators, angular motion, pelvis and ground responses stay fixed.
        private static Vector3 FeedbackEndpoint(string[][] commands,string[][] ends,bool originAlreadyPhysical,int slots,bool checkReserve=false)
        {
            float lowerY=0f,upperY=0f,lowerV=0f,upperV=0f;
            var after=Vec(commands[0][3]);var before=after;
            var joints=Vector3.zero;
            for (int i=0;i<ends.Length;i++)
            {
                var p=commands[i];var f=Clock.Sample(local:int.Parse(p[2].Split('|')[2]),dt:.0166666679f);
                var c=RecordedCommand(f,p);
                float native=c.Issued.y,share=c.UpperMass/(c.UpperMass+c.Mass),dt=f.Step.Dt;
                Check.Near(native,-share*(400f*c.Knee.y+40f*c.KneeV.y),.00001f,"recorded native normal knee PD");
                c.Knee.y+=lowerY-upperY;c.KneeV.y+=lowerV-upperV;
                c.Hip.y+=upperY;c.HipV.y+=upperV;c.LowerV.y+=lowerV;
                var raw=c.Raw;raw.y=-share*(400f*c.Knee.y+40f*c.KneeV.y);
                CommandNet(ref c,raw);
                float amended=c.Issued.y;
                if (i==0 || i<=slots)
                {
                    var t=i==0 ? Brake.ChooseBuffered(c,after,F(p[4])) : Brake.ChooseUpwardLimit(c,before,after);
                    if (checkReserve && i==1)
                    {
                        var early=Brake.ChooseReserve(c,before,after,dt,t,true,out _,out _);
                        Check.That(early.State==Brake.Status.SpeedLimit,"preserve the feasible two-solve baseline in the archived risk control");
                    }
                    var owner=new Pair();
                    Check.That(Brake.Submit(Brake.Mode.Apply,Brake.Mode.Apply,c,t,owner)==Brake.Issue.Applied,"same-state command and budgets");
                    amended=owner.Net.y;
                    if (i==0 && originAlreadyPhysical) native-=F(p[9].Split('|')[1]); // 203 B1 already contains the real origin pulse.
                }
                float change=amended-native;
                lowerV=(lowerV+change*dt)*(1f-c.LowerDrag*dt);
                upperV=(upperV-change*c.Mass/c.UpperMass*dt)*(1f-c.UpperDrag*dt);
                lowerY+=lowerV*dt;upperY+=upperV*dt;
                var xyz=ends[i][3].Split('|').Select(Vec).ToArray();
                before=after;after=xyz[0]+Vector3.up*lowerY;
                joints=new Vector3(after.magnitude,(xyz[1]+Vector3.up*(lowerY-upperY)).magnitude,
                    (xyz[2]+Vector3.up*upperY).magnitude)*1000f;
            }
            return joints;
        }
    }
}
