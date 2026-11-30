using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Physics;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.LeftLoadedAnkleAudit;
using Brake = MakemitAGA.ActiveRagdollLab.Physics.LeftLoadedAnkleBrake;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;
using Clock = ARL.Contracts.LeftReleaseContactContracts;

namespace ARL.Contracts
{
    internal static partial class LeftLoadedBrakeContracts
    {
        private static void UpwardLimitTests()
        {
            TravelTests();
            Check.Run("204 shared physical origin, two adjacent normal commands, duplicates and first free solve", LimitWindow);
            Check.Run("204 interrupted ownership, positive ground, peer endpoints, release and wrong arm close the window", LimitScope);
            Check.Run("204 normal-only pair, velocity and three-dimensional knee/hip budgets on tilted support", LimitBudget);
            Check.Run("204 protects partial native and evidence failures at the follow-up separately from the origin", LimitFaults);
            Check.Run("204 replays the real 203 B1 pulse, gate, timing, settled right endpoints and A comparison", Native203);
            Check.Run("204 coupled knee-feedback replay at all three recorded gates", FeedbackReplay);
        }

        private static void CommandNet(ref Brake.Context c,Vector3 raw)
        {
            var previous=c.KneeImpulse;
            c.Raw=raw; c.Issued=Vector3.ClampMagnitude(raw,c.Cap);
            c.KneeImpulse=c.Issued*(c.Mass*c.Frame.Step.Dt);
            c.KnownImpulse+=c.KneeImpulse-previous;
            c.UpperImpulse=-Vector3.Dot(c.KneeImpulse,c.Normal)*c.Normal;
        }

        private static Frame SettleLimit(Audit a,Frame f,Brake.Context c,float before,float after,
            bool peer=true,float ground=5.7f,bool joints=true)
        {
            c.OnPhysicalTrajectory=a.PhysicalTrajectory;
            a.Context(c);
            var next=Clock.Next(f,f.Step.Dt);
            if (peer) RightPeer(a,next,c,0f);
            var solve=Solve(f,before,after);
            solve.GroundY=ground;
            a.Settle(next,c.Lower,next.Floor,true,solve,new Audit.Points {Known=joints,Knee=Vector3.up*.009f,Hip=Vector3.up*.003f});
            return next;
        }

        private static (Audit,Frame,Pair) AfterOrigin(Brake.Mode mode,bool peer=true,float ground=5.7f,bool joints=true)
        {
            var (a,f)=PhysicalEdge(Brake.Mode.Apply,upwardLimit:mode);
            var pair=new Pair(); var c=Command(f);
            Check.That(a.DecidePhysical(c,Brake.Mode.Apply,pair,mode)==Brake.Issue.Applied,"common origin submitted");
            f=SettleLimit(a,f,c,25f,27f,peer,ground,joints);
            a.Pre(Row(f));
            return (a,f,pair);
        }

        private static void LimitWindow()
        {
            foreach (var mode in new[]{Brake.Mode.Observe,Brake.Mode.Apply})
            {
                var (a,f,pair)=AfterOrigin(mode);
                for (int h=1;h<=3;h++)
                {
                    a.Pre(Row(f));
                    var c=Command(f);var issue=a.DecidePhysical(c,Brake.Mode.Apply,pair,mode);
                    var expected=mode==Brake.Mode.Observe ? Brake.Issue.Observed : Brake.Issue.Applied;
                    Check.That(issue==(h<=2 ? expected : Brake.Issue.None),"only two adjacent choices");
                    Check.That(a.DecidePhysical(c,Brake.Mode.Apply,pair,mode)==Brake.Issue.None,"duplicate mandate is consumed");
                    f=SettleLimit(a,f,c,27f+(h-1)*.4f,27f+h*.4f);
                }
                var report=Finished(a);
                Check.That(report.Split("LEFT_KNEE_UPWARD_LIMIT_V042040/").Length==3,"two per-command receipts");
                var recovery=RollingLine(report,"LEFT_KNEE_UPWARD_RECOVERY_V042040");
                Check.That(Field(recovery,"firstFreeEnd-ankle-knee-hipMm-leftGroundNs-rightMask-ankleMm").StartsWith(f.Local+"|"),
                    "one real endpoint after returning to the normal command");
                var actualFree=RollingLine(report,"LEFT_LOADED_TRAVEL_COVERAGE_V042190");
                Check.That(Field(actualFree,"origin-lastApplied-firstOrdinaryEnd").EndsWith("|"+(mode==Brake.Mode.Apply ? f.Local : f.Local-2)),
                    "first ordinary is tied to the last actual write even when later limits only observed");
                int writes=mode==Brake.Mode.Apply ? 3 : 1;
                Check.That(pair.LowerCalls==writes && pair.UpperCalls==writes && pair.Published==writes,"A and B write counts");
            }
        }

        private static void LimitScope()
        {
            foreach (string why in new[]{"peerReceipt","ground","joints","right","rightId","upper","stale","otherWrite","lostHip","missingCommand","arm","release"})
            {
                var (a,f,p)=AfterOrigin(Brake.Mode.Apply,why!="peerReceipt",why=="ground" ? 0f : 5.7f,why!="joints");
                var c=Command(f);
                switch (why)
                {
                    case "right": c.Right.Foot.Precontact=true; break;
                    case "rightId": c.Right.Foot.Body--; break;
                    case "upper": c.Upper--; break;
                    case "stale": c.Frame.Age=.2f; break;
                    case "otherWrite": c.Concurrent=true; break;
                    case "lostHip": c.Hips.Known=false; break;
                    case "missingCommand": c.Commands=false; break;
                    case "release": var row=Row(f);row.Formal=false;a.Pre(row);break;
                }
                var live=why=="arm" ? Brake.Mode.Observe : Brake.Mode.Apply;
                var result=a.DecidePhysical(c,Brake.Mode.Apply,p,live);
                Check.That(result==(why=="release" ? Brake.Issue.None : Brake.Issue.Rejected),"scope "+why);
                var next=SettleLimit(a,f,c,27f,28f);
                a.Pre(Row(next));
                Check.That(a.DecidePhysical(Command(next),Brake.Mode.Apply,p,Brake.Mode.Apply)!=Brake.Issue.Applied &&
                    p.Published==1,"no restart after "+why);
            }
            // A valid downward command simply uses its slot. A fresh positive command can still qualify in slot two.
            var (audit,frame,pair)=AfterOrigin(Brake.Mode.Apply);
            var down=Command(frame);CommandNet(ref down,-Vector3.up);
            Check.That(audit.DecidePhysical(down,Brake.Mode.Apply,pair,Brake.Mode.Apply)==Brake.Issue.Rejected,"no downward suppression");
            frame=SettleLimit(audit,frame,down,27f,28f);
            audit.Pre(Row(frame));
            Check.That(audit.DecidePhysical(Command(frame),Brake.Mode.Apply,pair,Brake.Mode.Apply)==Brake.Issue.Applied,"second slot evaluated afresh");
        }

        private static void LimitBudget()
        {
            var c=Command(Clock.Sample());c.Normal=new Vector3(0,12f/13f,5f/13f);
            CommandNet(ref c,new Vector3(3,6,1));
            Vector3 before=c.Normal*.025f, after=c.Normal*.026f;
            var t=Brake.ChooseUpwardLimit(c,before,after);
            var p=new Pair();
            Check.That(t.State==Brake.Status.Feasible && Brake.Submit(Brake.Mode.Apply,Brake.Mode.Apply,c,t,p)==Brake.Issue.Applied,"tilted normal");
            Check.Near(Vector3.Dot(p.Net,c.Normal),0f,.00001f,"positive normal part removed");
            Check.Near((p.Lower+c.Normal*Vector3.Dot(c.Issued,c.Normal)).magnitude,0f,.00001f,"tangent preserved");
            Check.Near((p.Lower*c.Mass+p.Upper).magnitude,0f,.00002f,"reciprocal amendment");
            Check.That(Brake.ChooseUpwardLimit(c,after,before).State==Brake.Status.AnkleNotSeparating,"closing ankle");
            var v=c;v.LowerV=-Vector3.up;
            Check.That(Brake.ChooseUpwardLimit(v,before,after).State==Brake.Status.SpeedLimit,"speed budget");
            v=c;v.Knee=-c.Normal*.029f;v.KneeV=-c.Normal*.1f;
            Check.That(Brake.ChooseUpwardLimit(v,before,after).State==Brake.Status.KneeLimit,"projected three-axis knee guard");
            v=c;v.Hip=c.Normal*.029f;v.HipV=c.Normal*.1f;
            Check.That(Brake.ChooseUpwardLimit(v,before,after).State==Brake.Status.HipLimit,"projected three-axis hip guard");
            v=c;v.KnownImpulse.y=float.NaN;
            Check.That(Brake.ChooseUpwardLimit(v,before,after).State==Brake.Status.Command,"finite owner receipt");
            v=c;v.Normal=new Vector3(0,.8f,.6f);
            Check.That(Brake.ChooseUpwardLimit(v,before,after).State==Brake.Status.Command,"normal outside ground-identity limits");
        }

        private static void LimitFaults()
        {
            foreach (var problem in new[]{"lower","upper","publish","evidence","owner"})
            {
                var (a,f,p)=AfterOrigin(Brake.Mode.Apply);
                p.Fault=problem;var c=Command(f);
                var result=a.DecidePhysical(c,Brake.Mode.Apply,p,Brake.Mode.Apply);
                if (problem=="evidence") { Check.That(result==Brake.Issue.Applied,"write returned"); result=a.FailPhysicalEvidence(); }
                var expected=problem switch { "lower"=>Brake.Issue.LowerFault,"upper"=>Brake.Issue.UpperFault,
                    "publish"=>Brake.Issue.PublishFault,"evidence"=>Brake.Issue.EvidenceFault,_=>Brake.Issue.OwnerUnavailable };
                Check.That(result==expected && a.DecidePhysical(c,Brake.Mode.Apply,p,Brake.Mode.Apply)==
                    (problem=="owner" ? Brake.Issue.None : expected),"latched without a repeated write");
                var report=Finished(a);
                Check.That(Field(RollingLine(report,"LEFT_LOADED_BRAKE_V042030"),"choice-issue")=="Feasible|Applied" &&
                    Field(RollingLine(report,"LEFT_KNEE_UPWARD_LIMIT_V042040"),"choice-issue")=="Feasible|"+expected,"separate origin and follow-up receipts");
            }
        }
    }
}
