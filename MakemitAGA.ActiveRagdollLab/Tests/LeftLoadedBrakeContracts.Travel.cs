using System;
using System.Linq;
using UnityEngine;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.LeftLoadedAnkleAudit;
using Brake = MakemitAGA.ActiveRagdollLab.Physics.LeftLoadedAnkleBrake;
using Rise = MakemitAGA.ActiveRagdollLab.Physics.LeftSupportAnkleRise;
using Clock = ARL.Contracts.LeftReleaseContactContracts;

namespace ARL.Contracts
{
    internal static partial class LeftLoadedBrakeContracts
    {
        private const string TravelTag="LEFT_LOADED_TRAVEL_V042190/";
        private static void TravelTests()
        {
            Check.Run("219 archived 218 B1 and B2 close their relative COM and lever through the first ordinary gate", TravelArchive);
            Check.Run("219 physical brake, two limits, carry and first ordinary settle use actual native writes and both rigid bodies", TravelPhysical);
            Check.Run("219 only a matched walking control with three positive real impulses enters the healthy comparison", TravelReference);
        }
        private static void TravelArchive()
        {
            foreach (var run in Fixture("LeftBrakeTravel218").Skip(1).GroupBy(r=>r[0]))
            {
                var rows=run.ToArray();int origin=int.Parse(rows[0][1]);
                if (run.Key=="B")
                {
                    Check.That(rows.Length==3 && rows.All(r=>r[2]=="MotionControl" && F(r[17])>0 && F(r[15])<0 && F(r[16])>0),
                        "steady positive-impulse control: COM descends while lever raises the ankle");
                    foreach (var r in rows)
                        Check.Near(F(r[11])-F(r[10]),F(r[15])+F(r[16]),.0001f,"normal loaded signed displacement closes");
                    Check.Near(F(rows[0][8]),13.4251f,.0001f,"start of matched walking control");
                    Check.Near(F(rows[2][9]),9.23994f,.0001f,"third actual endpoint closes the gap");
                    continue;
                }
                Check.That(rows.Length==5 && rows[3][2]=="Carry" && rows[4][2]=="FirstOrdinary","four actual amendments, then first free solve");
                for(int h=0;h<rows.Length;h++)
                {
                    var r=rows[h];
                    Check.That(int.Parse(r[3])==origin+h && int.Parse(r[4])==origin+h+1 && F(r[17])>0,"joined loaded interval");
                    Check.Near(F(r[11])-F(r[10]),F(r[15])+F(r[16]),.0001f,"relative COM plus lever equals ankle Y difference");
                    Check.Near(F(r[13])-F(r[14]),F(r[15])+F(r[16]),.0001f,"two measured world points close");
                    if(h==4)
                    {
                        Check.That(F(r[8])<30f && F(r[9])>30f && Math.Abs(F(r[14]))<.0001f,"frozen foot point and native gate");
                        Check.That(F(r[15])>6*F(rows[3][15]) && F(r[16])>F(rows[3][16]),"COM accelerates on return while lever continues to rise");
                        Check.Near(F(r[15]),run.Key=="B1"?1.00848f:1.42633f,.00002f,"measured relative translation in mm");
                        Check.Near(F(r[16]),run.Key=="B1"?1.45218f:1.21289f,.00002f,"measured relative lever motion in mm");
                    }
                }
            }
        }
        private static void TravelPhysical()
        {
            var reference=Fixture("LeftLoaded204").Where(r=>r[0]=="P").ToArray();
            foreach(string end in new[]{"gate","release","censored","concurrent"})
            {
                var (a,f)=PhysicalEdge(Brake.Mode.Apply,upwardLimit:Brake.Mode.Apply,reserve:Brake.Mode.Apply);
                var owner=new Pair();int origin=f.Local;
                float[] gaps={25f,26.3f,27.5f,28.6f,29.4f,end=="gate" ? 31.9f : 28.8f};
                for(int h=0;h<5;h++)
                {
                    if(h==4 && end=="censored") break;
                    a.Pre(Row(f));var c=h<4 ? RecordedCommand(f,reference[h]) : Command(f);
                    c.Concurrent=h==4 && end=="concurrent";
                    var issue=a.DecidePhysical(c,Brake.Mode.Apply,owner,Brake.Mode.Apply,Brake.Mode.Apply);
                    Check.That(issue==(h<4?Brake.Issue.Applied:Brake.Issue.None),"exactly four live pairs");
                    c.OnPhysicalTrajectory=a.PhysicalTrajectory;a.Context(c);
                    var next=Clock.Next(f,f.Step.Dt);var s=Solve(f,gaps[h],gaps[h+1]);float dy=s.After.y-s.Before.y;
                    s.ComY=dy*.4f;s.LeverY=dy*.6f;s.LowerY=dy+.0001f;s.FootY=.0001f;
                    s.Travel=new Rise.VerticalTravel {Sampled=true,LowerCom=s.ComY+.0002f,LowerLever=s.LeverY-.0001f,FootCom=.0002f,FootLever=-.0001f};
                    if(h==2) s.Travel.LowerCom+=.0002f; // Refuse a body decomposition inconsistent with the observed world anchor.
                    RightPeer(a,next,c,0f);
                    a.Settle(next,c.Lower,next.Floor,true,s,new Audit.Points {Known=true,Knee=Vector3.up*.009f,Hip=Vector3.up*.003f});
                    f=next;
                }
                if(end=="gate") a.Gate(f,-13);else {var released=Row(f);released.Formal=false;a.Pre(released);}
                string text=Finished(a);
                var rows=SeqRows(text,TravelTag);bool ordinary=end is "gate" or "release";
                Check.That(owner.Published==4 && rows.Length==(ordinary?5:4),"all printed endpoints trace actual writes and order");
                var roles=rows.Select(s=>Field(s,"origin-role-pre-end").Split('|')[1]);
                Check.That(roles.Take(4).SequenceEqual(new[]{"Brake","Limit1","Limit2","Carry"}),"actual command identity");
                Check.That(Field(rows[2],"lowerCom-lowerLever-shoeCom-shoeLeverMm")=="NA|NA|NA|NA" &&
                    Field(rows[2],"gapYChange-relativeCom-relativeLeverMm").Split('|').All(x=>x!="NA"),"individual missing body proof does not erase the relative measurement");
                if(ordinary)
                {
                    Check.That(Field(rows[4],"origin-role-pre-end")==origin+"|FirstOrdinary|"+(origin+4)+"|"+(origin+5) &&
                        Field(rows[4],"closure")==(end=="gate"?"AnkleGate":"Release"),"actual first ordinary endpoint by closure");
                    var xyz=Field(rows[4],"lowerCom-lowerLever-shoeCom-shoeLeverMm").Split('|').Select(F).ToArray();
                    Check.Near(xyz[2],.2f,.00001f,"shoe COM really moved");Check.Near(xyz[3],-.1f,.00001f,"shoe lever moved against that translation");
                    Check.Near(xyz[0]+xyz[1],gaps[5]-gaps[4]+.1f,.00002f,"actual lower point includes both terms");
                }
                else Check.That(Field(RollingLine(text,"LEFT_LOADED_TRAVEL_COVERAGE_V042190"),
                    "origin-lastApplied-firstOrdinaryEnd").EndsWith("|NA"),"an absent or contested following command cannot qualify");
            }
        }
        private static void TravelReference()
        {
            var clean=SeqRows(ReferenceStream("positiveTravel"),TravelTag);
            Check.That(clean.Length==3 && clean.All(r=>Field(r,"origin-role-pre-end").Contains("|MotionControl|") &&
                Field(r,"closure")=="Clear3"),"three independent positive solved controls");
            foreach(string s in new[]{"steady","noPeer","idle","lateZero","positiveTravelMissingJoints","positiveTravelHipGate"})
                Check.That(SeqRows(ReferenceStream(s),TravelTag).Length==0,"signed ground, mode and peer must match "+s);
        }
    }
}
