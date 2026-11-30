using System;
using System.Linq;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Physics;
using Brake = MakemitAGA.ActiveRagdollLab.Physics.LeftLoadedAnkleBrake;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.LeftLoadedAnkleAudit;
using Clock = ARL.Contracts.LeftReleaseContactContracts;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;

namespace ARL.Contracts
{
    internal static partial class LeftLoadedBrakeContracts
    {
        private sealed class Pair : Brake.IPair
        {
            internal int Checks, LowerCalls, UpperCalls, Published;
            internal string Fault;
            internal Vector3 Lower, Upper, Net, UpperNet;
            public bool Owns(in Brake.Context c)
            {
                Checks++;
                if (Fault=="read") throw new InvalidOperationException();
                return Fault!="owner";
            }
            public void AddLower(Vector3 a) { LowerCalls++; if (Fault=="lower") throw new InvalidOperationException(); Lower=a; }
            public void AddUpper(Vector3 f) { UpperCalls++; if (Fault=="upper") throw new InvalidOperationException(); Upper=f; }
            public void Publish(in Brake.Context c,Vector3 net,Vector3 upperNet)
            {
                Published++; if (Fault=="publish") throw new InvalidOperationException(); Net=net; UpperNet=upperNet;
            }
        }

        private static void PhysicalTests()
        {
            Check.Run("203 original A01/B01 first warning, original vector budgets, real A endpoints and B command only", PhysicalReplay);
            Check.Run("203 observe/apply, clock, live arm, prior ground, peer, hip and overlapping controls", PhysicalSelection);
            Check.Run("203 one pulse per support bout, measured B outcomes, peer before left, and censored conditional branches", PhysicalOutcomes);
            Check.Run("203 lower/upper/publication faults latch and never repeat either write", PhysicalFaults);
            Check.Run("203 knee reaction amendment replaces per-solve statistics and closes along the actual tilted normal", PhysicalReaction);
        }

        private static Brake.Context RecordedCommand(Frame f,string[] p)
        {
            var c=Command(f);
            var law=p[5].Split('|'); c.Raw=Vec(law[0]); c.Issued=Vec(law[1]); c.Cap=F(law[2]);
            var joints=p[6].Split('|').Select(Vec).ToArray();
            c.Knee=joints[0];c.KneeV=joints[1];c.Hip=joints[2];c.HipV=joints[3];
            var masses=p[7].Split('|').Select(F).ToArray();
            c.Mass=masses[0];c.UpperMass=masses[1];c.LowerDrag=masses[2];c.UpperDrag=masses[3];
            var inputs=p[8].Split('|').Select(Vec).ToArray();
            c.Normal=inputs[0];c.LowerV=inputs[1];c.KnownImpulse=inputs[2];c.KneeImpulse=inputs[3];c.UpperImpulse=inputs[4];
            return c;
        }

        private static void PhysicalReplay()
        {
            var data=Fixture("LeftLoaded202").ToArray();
            foreach (var run in new[]{"A01","B01"})
            foreach (var mode in new[]{Brake.Mode.Observe,Brake.Mode.Apply})
            {
                var a=new Audit(rolling:true,reference:true,physical:mode);
                var pair=new Pair();
                var p=data.Single(x=>x[0]=="P" && x[1]==run);
                var rows=data.Where(x=>x[0]=="S" && x[1]==run).ToArray();
                var endpoints=data.Where(x=>x[0]=="E" && x[1]==run).ToArray();
                int origin=int.Parse(p[2].Split('|')[2]);
                float dt=F(rows[0][3])*.001f;
                Frame f=Clock.Sample(local:int.Parse(rows[0][2].Split('|')[0]),dt:dt);
                Vector3 before=Vector3.up*(F(rows[0][4].Split('|')[0])*.001f);
                foreach (var s in rows)
                {
                    int local=int.Parse(s[2].Split('|')[0]); Check.That(f.Local==local,"continuous native load");
                    a.Pre(Row(f));
                    var c=f.Local==origin ? RecordedCommand(f,p) : Command(f);
                    // These immutable rig parameters also identify the actuator at N+1 and N+2.
                    c.UpperMass=F(p[7].Split('|')[1]);
                    c.UpperDrag=F(p[7].Split('|')[3]);
                    var result=a.DecidePhysical(c,mode,pair);
                    c.OnPhysicalTrajectory=a.PhysicalTrajectory; a.Context(c);
                    if (local==origin)
                    {
                        Check.That(result==(mode==Brake.Mode.Observe ? Brake.Issue.Observed : Brake.Issue.Applied),"first two-step edge eligible");
                        if (mode==Brake.Mode.Apply)
                        {
                            Check.Near(-pair.Lower.y,F(p[9].Split('|')[1]),.00006f,"recorded three-solve correction");
                            Check.Near((pair.Net-(c.Issued+pair.Lower)).magnitude,0f,.000002f,"lower delta plus original");
                            Check.Near((pair.Upper+Vector3.Dot(pair.Lower,c.Normal)*c.Mass*c.Normal).magnitude,0f,.00002f,"matching normal return");
                            Check.That(pair.LowerCalls==1 && pair.UpperCalls==1 && pair.Published==1,"one real pair on test port");
                            break; // The archive contains no native response to a physical B pulse.
                        }
                    }
                    else Check.That(result==Brake.Issue.None,"no other start in this continuous support");
                    Frame next=Clock.Next(f,dt);
                    int h=next.Local-origin;
                    var after=h==0 ? Vec(p[3]) : Vector3.up*(F(s[4].Split('|')[1])*.001f);
                    var points=new Audit.Points();
                    if (h>=1)
                    {
                        var e=endpoints[h-1]; var xyz=e[3].Split('|').Select(Vec).ToArray();
                        after=xyz[0]; points=new Audit.Points {Known=true,Knee=xyz[1],Hip=xyz[2]};
                        // In 202 the right endpoint was only visited on the nonterminal solves.
                        if (e[8].Split('|')[1]=="True")
                        {
                            var peer=next;peer.Body=c.Right.Foot.Body;peer.Local=c.RightLocal+1;peer.Continuity=c.Right.Foot.SourceContinuity;
                            a.PeerSettled(peer,false,default); // 202 did not log unloaded right anchor coordinates.
                        }
                    }
                    var solve=Solve(f,0,0);solve.GroundY=F(s[6]);solve.Before=before;solve.After=after;
                    a.Settle(next,c.Lower,next.Floor,true,solve,points);
                    if (after.magnitude>=Brake.Gate) a.Gate(next,c.Lower);
                    f=next;before=after;
                }
                string report=Finished(a);
                string physical=RollingLine(report,"LEFT_LOADED_BRAKE_V042030");
                Check.That(Field(physical,"epoch-shared-local-source").Split('|')[2]==origin.ToString() &&
                    Field(physical,"upwardHistory-gap-forecast2Mm").StartsWith("5|"),"first edge after five upward solves");
                if (mode==Brake.Mode.Observe)
                {
                    Check.That(pair.LowerCalls==0 && pair.UpperCalls==0 && Field(physical,"end-local").StartsWith("AnkleGate|"),"actual A gate stays enabled");
                    var end=RollingLine(report,"LEFT_LOADED_ROLL_STEP_V042010","origin-h="+origin+"|"+endpoints.Length+"/");
                    var value=Field(end,"conditionalThreeAnkle-knee-hipMm").Split('|')[0];
                    Check.That(value!="NA","recorded conditional endpoint missing at "+run+": "+end);
                    float conditional=F(value);
                    Check.Near(conditional,run=="A01" ? 28.774998f : 28.204804f,.00016f,"unchanged contact model from original real endpoints");
                    Check.That(Field(end,"nativeEvidence")=="PeerEndpoint","no invented right terminal response in old data");
                }
                else Check.That(Field(physical,"actualSteps-groundRead-upward-signedNs")=="0|0|0|NA","old post-B outcomes are never replayed as observations");
            }
        }

        private static (Audit, Frame) PhysicalEdge(Brake.Mode mode,bool missing=false,Brake.Mode upwardLimit=Brake.Mode.Off,Brake.Mode reserve=Brake.Mode.Off)
        {
            var a=new Audit(rolling:true,reference:true,physical:mode,upwardLimit:upwardLimit,reserve:reserve);var f=Clock.Sample(dt:.0166666679f);
            for (int j=0;j<4;j++)
            {
                a.Pre(Row(f));var n=Clock.Next(f,f.Step.Dt);var s=Solve(f,18f,18f);
                if (missing && j==2) s.ReadImpulse=false;
                a.Settle(n,-13,n.Floor,true,s,default);f=n;
            }
            f=Step(a,f,18f,21.5f);f=Step(a,f,21.5f,25f);a.Pre(Row(f));return (a,f);
        }

        private static void PhysicalSelection()
        {
            foreach (string scope in new[]{"correct","missing","rightLoad","precontact","stale","otherWrite","hip","wrongArm","off","owner","read"})
            {
                var (a,f)=PhysicalEdge(Brake.Mode.Apply,scope=="missing");var c=Command(f);var pair=new Pair {Fault=scope};
                if (scope=="rightLoad") { c.RightMask=LeftHandoffAudit.Load.Full; c.Right.Loaded=c.Right.Foot.Active=c.Right.Inside=c.Right.Geometry=c.Right.Normal=true; }
                if (scope=="precontact") c.Right.Foot.Precontact=true;
                if (scope=="otherWrite") c.Concurrent=true;
                if (scope=="hip") c.Hips.Known=false;
                if (scope=="stale") c.Frame.Age=.5f;
                var live=scope=="wrongArm" ? Brake.Mode.Observe : scope=="off" ? Brake.Mode.Off : Brake.Mode.Apply;
                var result=a.DecidePhysical(c,live,pair);
                Check.That(result==(scope=="correct" ? Brake.Issue.Applied : scope is "read" or "owner" ? Brake.Issue.OwnerUnavailable : Brake.Issue.Rejected),"scope "+scope);
                Check.That(pair.LowerCalls==(scope=="correct" ? 1 : 0) && pair.UpperCalls==pair.LowerCalls,"no out-of-scope writes "+scope);
                Check.That(a.DecidePhysical(c,live,pair)==Brake.Issue.None,"no retry at consumed origin "+scope);
            }
        }

        private static void PhysicalOutcomes()
        {
            var (a,f)=PhysicalEdge(Brake.Mode.Apply);int origin=f.Local;
            var pair=new Pair();float[] gaps={25,26,24,22,25,28,31};
            for (int i=0;i<gaps.Length-1;i++)
            {
                a.Pre(Row(f));var c=Command(f);var result=a.DecidePhysical(c,Brake.Mode.Apply,pair);
                Check.That(result==(i==0 ? Brake.Issue.Applied : Brake.Issue.None),"one applied pulse across cooling and a new crossing");
                c.OnPhysicalTrajectory=a.PhysicalTrajectory;a.Context(c);var n=Clock.Next(f,f.Step.Dt);
                RightPeer(a,n,c,0);var solve=Solve(f,gaps[i],gaps[i+1]);a.Settle(n,-13,n.Floor,true,solve,
                    new Audit.Points {Known=true,Knee=Vector3.up*.004f,Hip=Vector3.up*.002f});
                if (gaps[i+1]>=30f) a.Gate(n,-13);
                f=n;
            }
            var report=Finished(a);var row=RollingLine(report,"LEFT_LOADED_BRAKE_V042030");
            Check.That(Field(row,"end-local")=="AnkleGate|"+f.Local && Field(row,"rightExpected-visited-loaded-groundRead-signedNs")=="6|6|0|0|NA","H6 gate retains verified unloaded right endpoints");
            Check.That(Field(row,"lastRightMask-visited-ankleMm-groundNs")=="0|True|0|NA","terminal unloaded endpoint is known independently of ground force");
            Check.That(Field(row,"peakActualAnkle-knee-hipMm-jointReads").EndsWith("|6") && pair.LowerCalls==1,"whole-bout actual joints");
            var end=RollingLine(report,"LEFT_LOADED_ROLL_STEP_V042010","origin-h="+origin+"|1/");
            Check.That(Field(end,"nativeEvidence")=="PhysicalBrake" && Field(end,"conditionalThreeAnkle-knee-hipMm")=="NA|NA|NA","actual pulse never added to the response again");
        }

        private static void PhysicalFaults()
        {
            foreach (var point in new[]{"lower","upper","publish"})
            {
                var (a,f)=PhysicalEdge(Brake.Mode.Apply);var pair=new Pair {Fault=point};var c=Command(f);
                var expected=point=="lower" ? Brake.Issue.LowerFault : point=="upper" ? Brake.Issue.UpperFault : Brake.Issue.PublishFault;
                Check.That(a.DecidePhysical(c,Brake.Mode.Apply,pair)==expected && Brake.Failed(expected),"distinct partial fault");
                Check.That(a.DecidePhysical(c,Brake.Mode.Apply,pair)==expected && pair.LowerCalls==1 && pair.UpperCalls==(point=="lower" ? 0 : 1) &&
                    pair.Published==(point=="publish" ? 1 : 0),"latch before retry");
            }
        }

        private static void PhysicalReaction()
        {
            var owner=new KneeSupportNormalReactionIsolation();owner.Select(true);
            var lower=new Rigidbody {mass=4};var upper=new Rigidbody {mass=7};
            var n=new Vector3(0,.8f,.6f);float dt=.016f;
            Check.That(owner.Step(true,4,4,true,true,true,upper,lower,Vector3.up,n,dt,true),"initial baseline write");
            Check.That(owner.Step(true,5,5,true,true,true,upper,lower,Vector3.up*2f,n,dt,true) && owner.CanAmend(5),"current pair owned");
            Vector3 net=-Vector3.up*3f,force=-Vector3.Dot(net,n)*lower.mass*n;
            owner.AddBrakeReaction(upper,force-owner.Report.CurrentUpperForceWorld);
            owner.PublishBrake(force,lower.mass*Vector3.Dot(net,n),dt);
            var r=owner.Report;
            Check.That(!owner.CanAmend(5) && r.Writes==2 && r.UpwardWrites==1 && r.DownwardWrites==1 && r.AdjacentSignFlips==1,"same two solves, corrected net sign");
            Check.Near((float)r.AppliedNormalImpulseSum,(9.6f-3.2f)*dt,.000003f,"actual net impulse");
            Check.Near(r.PeakAbsForce,9.6f,.000005f,"amended peak");
            Check.Near((upper.ForceSum-(force-n*3.2f)).magnitude,0f,.00002f,"sum of actual upper force calls");
        }
    }
}
