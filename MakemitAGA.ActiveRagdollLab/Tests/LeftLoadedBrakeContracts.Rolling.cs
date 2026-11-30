using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Physics;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.LeftLoadedAnkleAudit;
using Brake = MakemitAGA.ActiveRagdollLab.Physics.LeftLoadedAnkleBrake;
using Clock = ARL.Contracts.LeftReleaseContactContracts;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;
using Mask = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffAudit.Load;

namespace ARL.Contracts
{
    internal static partial class LeftLoadedBrakeContracts
    {
        private static void RollingTests()
        {
            Check.Run("201 four real 200 logs: rolling PREs, two distinct gates and native negative controls", RollingHistory);
            Check.Run("201 real 200 A1/A2 original commands, three-horizon bounds and measurable conditional ankle endpoints", RecordedPulses);
            Check.Run("201 rolling overlaps model only one pulse each, correct actual dt, late signed peer and a unique gate", RollingEndpoints);
            Check.Run("201 missing receipt, changed owner, source age, peer loss, load loss and early stop remain distinguishable", RollingBoundaries);
            Check.Run("201 three-horizon actuator constraints, H3 joint limits and non-reversing drag", BufferedBounds);
            Check.Run("201 full census beyond detail capacity and allocation-free warning, quiet and four-window paths", RollingCapacity);
        }

        private static string Finished(Audit a)
        { a.Seal();var b=new StringBuilder();a.Append(b);return b.ToString(); }

        private static string RollingLine(string report,string tag,string marker="") =>
            report.Split('\n').Single(l=>l.StartsWith(tag+"/") && l.Contains(marker));
        private static string Field(string line,string name) => line.Split('/').Single(x=>x.StartsWith(name+"="))[(name.Length+1)..];

        private static void RollingHistory()
        {
            var fixture=Fixture("LeftLoaded200").ToArray();
            foreach (var name in new[]{"A1","A2","A","B"})
            {
                var record=fixture.Single(p=>p[0]=="C" && p[1]==name);
                int[] nums=record[2].Split('|').Select(int.Parse).ToArray();
                Check.That(nums[0]==(name=="A1" ? 2815 : name=="A2" ? 2488 : name=="A" ? 5572 : 4961),"native complete-run comparison count");
                int previous=0; Audit a=new Audit(rolling:true);var reports=new List<string>();
                foreach (var p in fixture.Where(p=>p[0]=="S" && p[1]==name))
                {
                    int[] pair=p[3].Split('|').Select(int.Parse).ToArray();float dt=F(p[4])*.001f;
                    // The archived prefix and tail can have unprinted solves between them.
                    // Only radial rates are needed here. Each uninterrupted segment gets its own identity.
                    if (previous!=0 && pair[0]!=previous) {reports.Add(Finished(a));a=new Audit(rolling:true);}
                    var f=Clock.Sample(local:pair[0],shared:pair[0],source:pair[0],dt:dt);
                    var n=Clock.Sample(local:pair[1],shared:pair[1],source:pair[1],dt:dt);
                    var gaps=p[5].Split('|');var s=Solve(f,F(gaps[0]),F(gaps[1]));s.GroundY=F(p[7]);
                    a.Pre(Row(f));a.Settle(n,-13,n.Floor,true,s,default);
                    if (F(gaps[1])>=30f) {a.Gate(n,-13);a.Gate(n,-13);}
                    previous=pair[1];
                }
                reports.Add(Finished(a));
                var rows=string.Join("\n",reports).Split('\n').Where(l=>l.StartsWith("LEFT_LOADED_ROLL_V042010/")).ToArray();
                var expected=name=="A1" ? new[]{3278,3279,3280} : name=="A2" ? new[]{2568,2569} : Array.Empty<int>();
                float[] forecasts=name=="A1" ? new[]{30.35517f,32.615f,34.959f} : new[]{32.42727f,35.942f};
                Check.That(rows.Length==nums[1] && rows.Length==expected.Length,"printed failure segments recover the native positive counts; completed controls have no positive");
                for (int i=0;i<rows.Length;i++)
                {
                    int h=rows.Length-i;
                    Check.That(Field(rows[i],"epoch-shared-local-source-root-lower-foot-floor").Split('|')[2]==expected[i].ToString()
                        && Field(rows[i],"closure-solves")=="Gate"+h+"|"+h,"rolling warning precedes native gate at exact horizon");
                    Check.Near(F(Field(rows[i],"gap-forecast2Mm").Split('|')[1]),forecasts[i],.002f,"logged radial rates forecast from closed solves");
                    Check.That(Field(rows[i],"two-three")=="Missing|Missing","unknown commands in a radial-only replay remain unknown");
                }
                var summaries=reports.Select(r=>RollingLine(r,"LEFT_LOADED_SUMMARY_V041960")).ToArray();
                int edges=summaries.Sum(l=>int.Parse(Field(l,"pairs-positiveBoundaries-warnings").Split('|')[2]));
                int unwarned=summaries.Sum(l=>int.Parse(Field(l,"nativeGates-unwarned").Split('|')[1]));
                Check.That(edges==nums[2] && unwarned==int.Parse(record[3].Split('|')[1]),"preserve the original edge-trigger and its H3 coverage gap");
                string mask=name=="A1" ? "0|0|0|0|0|0|0|1" : name=="A2" ? "0|0|0|1|0|0|0|0" : "0|0|0|0|0|0|0|0";
                Check.That(Field(RollingLine(reports[^1],"LEFT_LOADED_ROLL_SUMMARY_V042010"),"uniqueGateLeadMasks0to7")==mask,"one gate per independent failed run");
            }
        }

        private static void RecordedPulses()
        {
            var all=Fixture("LeftLoaded200").ToArray();
            foreach (var p in all.Where(p=>p[0]=="W"))
            {
                bool first=p[1]=="A1";
                var ids=p[2].Split('|').Select(int.Parse).ToArray();
                var e=all.First(x=>x[0]=="E" && x[1]==p[1]);var owners=e[6].Split('|');var peer=e[4].Split('|');var hips=e[7].Split('|');
                var ss=all.Where(x=>x[0]=="S" && x[1]==p[1] && int.Parse(x[3].Split('|')[0])>=ids[2]).ToArray();
                float dt=F(ss[0][4])*.001f;var f=Clock.Sample(local:ids[2],shared:ids[1],source:ids[3],body:ids[6],dt:dt);
                f.Step.Epoch=f.Source.Epoch=ids[0]; f.Root=ids[4];f.Floor=ids[7];f.Age=F(hips[0])*.001f;
                var c=Command(f);c.Lower=ids[5];c.Upper=int.Parse(owners[0]);c.Hips.Left=c.Upper;
                c.Hips.Parent=int.Parse(owners[1]);c.Hips.Right=int.Parse(owners[2]);
                c.Hips.LeftN=F(hips[2]);c.Hips.RightN=F(hips[3]);c.Hips.LeftRatio=F(hips[4]);c.Hips.RightRatio=F(hips[5]);
                c.Concurrent=bool.Parse(hips[1]);c.RightLocal=c.Right.Foot.Local=int.Parse(peer[0]);c.Right.Foot.Body=int.Parse(peer[1]);
                c.RightMask=(Mask)int.Parse(peer[2]);c.Right.Foot.Active=bool.Parse(peer[3]);c.Right.Loaded=bool.Parse(peer[4]);
                // Hip gate bits and both nonzero history solves were certified by the original feasible decision.
                // Unprinted hip separation magnitudes are not used to estimate any joint displacement.
                var law=p[5].Split('|');c.Raw=Vec(law[0]);c.Issued=Vec(law[1]);c.Cap=F(law[2]);
                var knee=p[6].Split('|');c.Knee=Vec(knee[0]);c.KneeV=Vec(knee[1]);
                var hip=p[7].Split('|');c.Hip=Vec(hip[0]);c.HipV=Vec(hip[1]);
                var mass=p[8].Split('|').Select(F).ToArray();c.Mass=mass[0];c.UpperMass=mass[1];c.LowerDrag=mass[2];c.UpperDrag=mass[3];
                var input=p[9].Split('|').Select(Vec).ToArray();c.Normal=input[0];c.LowerV=input[1];c.KnownImpulse=input[2];
                c.KneeImpulse=input[3];c.UpperImpulse=input[4];c.FootIssued=input[5];
                var old=Brake.Choose(c,Vec(p[4]),F(p[3]));var three=Brake.ChooseBuffered(c,Vec(p[4]),F(p[3]));
                Check.That(old.State==Brake.Status.Feasible && three.State==Brake.Status.Feasible,"original pre-state actuator sphere and upper reaction");
                Check.Near(old.DownA,F(p[10].Split('|')[2]),.00004f,"recover original published pulse");
                Check.Near(three.DownA,first ? 5.29907f : 8.35233f,.00005f,"three-solve pulse");
                Check.Near(three.VelocityLimit,F(p[10].Split('|')[1]),.00004f,"recorded positive speed budget");
                Check.That(three.DownA<three.VelocityLimit && three.Net.magnitude<=c.Cap && three.Knee3<c.KneeLimit && three.Hip3<c.HipLimit,"three forecast joint bounds");
                for (int j=0;j<ss.Length;j++)
                {
                    var yz=ss[j][6].Split('|');float y=F(yz[1]),xz=F(yz[2]);
                    float perA=1000f*Brake.Displacement(c.LowerDrag,dt,j>=1 ? F(ss[1][4])*.001f : 0f,j==2 ? F(ss[2][4])*.001f : 0f);
                    float Gap(float a) => MathF.Sqrt((y-a*perA)*(y-a*perA)+xz*xz);
                    float[] native=first ? new[]{27.09693f,29.71763f,32.18641f} : new[]{29.05875f,32.50436f};
                    float[] strong=first ? new[]{25.63360f,26.80082f,27.83041f} : new[]{26.76247f,27.91535f};
                    Check.Near(Gap(0f),native[j],.00003f,"native 3D ankle endpoint");
                    Check.Near(Gap(three.DownA),strong[j],.00005f,"single pulse transposed onto native endpoint");
                    var readback=all.SingleOrDefault(x=>x[0]=="E" && x[1]==p[1] && x[2]==ids[2]+"|"+(j+1));
                    if (readback!=null) Check.Near(Gap(old.DownA),F(readback[8].Split('|')[0]),.00004f,"published native-conditional comparison");
                    else Check.That(first && j==2 && Gap(old.DownA)>31.5f,"A1 H3 has ankle evidence only");
                }
                Check.That(ss.Length==(first ? 3 : 2) && all.Where(x=>x[0]=="E" && x[1]==p[1]).Last()[5].StartsWith(first ? "True|" : "False|"),"terminal peer and horizon censoring preserved");
            }
        }

        private static void RightPeer(Audit a,Frame next,in Brake.Context c,float signed)
        {
            var peer=next;peer.Body=c.Right.Foot.Body;peer.Local=c.RightLocal+1;peer.Continuity=c.Right.Foot.SourceContinuity;
            var s=Solve(peer,0,0);s.From=c.RightLocal;s.To=peer.Local;s.GroundY=signed;
            a.PeerSettled(peer,true,s);a.PeerSettled(peer,true,s);
        }

        private static string SyntheticRoll(bool gate,bool peerOnLast,string change="",bool peerBeforeLeft=false)
        {
            var a=new Audit(rolling:true);var f=Warning(a);float[] before={25f,27.3f,28.9f};
            float[] after={27.3f,28.9f,gate ? 31f : 28.4f}, dts={.012f,.023f,.016f};
            for (int j=0;j<3;j++)
            {
                a.Pre(Row(f));var c=Command(f);
                c.Right.Foot.Active=c.Right.Loaded=c.Right.Geometry=c.Right.Inside=c.Right.Normal=true;
                c.Right.Foot.Was=j!=0;c.RightMask=Mask.Full;
                if (j==1)
                {
                    if (change=="missing") c.Commands=false;
                    if (change=="owner") c.Upper=c.Hips.Left=-140;
                    if (change=="age") c.Frame.Age=.15f;
                    if (change=="concurrent") c.Concurrent=true;
                    if (change=="release") {var r=Row(f);r.Formal=false;r.Full=false;a.Pre(r);break;}
                    if (change=="stop") break;
                }
                a.Context(c);var duplicate=c;duplicate.Commands=false;a.Context(duplicate);
                var n=Clock.Next(f,dts[j]);var s=Solve(f,before[j],after[j]);
                if (j==1 && change=="impulse") s.ReadImpulse=false;
                var points=new Audit.Points { Known=!(j==1 && change=="joints"), Knee=Vector3.up*.005f,Hip=Vector3.up*.002f };
                bool send=j<2 || peerOnLast;
                if (send && peerBeforeLeft) RightPeer(a,n,c,-1.25f);
                a.Settle(n,-13,n.Floor,true,s,points);
                if (j==2) {if (gate) {a.Gate(n,-13);a.Gate(n,-13);} else a.Pre(Row(n));}
                if (send && !peerBeforeLeft) RightPeer(a,n,c,-1.25f);
                f=n;
            }
            return Finished(a);
        }

        private static void RollingEndpoints()
        {
            foreach (bool early in new[]{false,true})
            {
                var text=SyntheticRoll(true,true,peerBeforeLeft:early);
                var line=RollingLine(text,"LEFT_LOADED_ROLL_V042010","|102|102|");
                float down=F(Field(line,"two-threeDownA").Split('|')[1]);
                var h3=RollingLine(text,"LEFT_LOADED_ROLL_STEP_V042010","origin-h=102|3/");
                var gap=Field(h3,"conditionalThreeAnkle-knee-hipMm").Split('|').Select(F).ToArray();
                const float a=.0166666675f,b=.012f,c=.023f;
                float Drift(float drag)
                {
                    float v=a*MathF.Max(0f,1f-drag*a), y=v*a;
                    v*=MathF.Max(0f,1f-drag*b);y+=v*b;
                    v*=MathF.Max(0f,1f-drag*c);return y+v*c;
                }
                float lower=1000f*down*Drift(.25f),upper=1000f*down*(4f/7f)*Drift(.35f);
                Check.Near(gap[0],31f-lower,.00004f,"H3 uses actual dt twice with no reissued acceleration");
                Check.Near(gap[1],MathF.Abs(5f-lower-upper),.00004f,"paired knee normal reaction");
                Check.Near(gap[2],2f+upper,.00004f,"hip moves with upper");
                Check.That(Field(h3,"nativeEvidence")=="Matched" && Field(h3,"rightMask-visited-groundY_Ns")=="255|True|-1.25","signed same-step peer including after gate");
                var summary=RollingLine(text,"LEFT_LOADED_ROLL_SUMMARY_V042010");
                Check.That(Field(summary,"uniqueGateLeadMasks0to7")=="0|0|0|0|0|0|0|1" && Field(summary,"threeSolved-within-withNativeEvidence")=="1|1|1","overlapping commands are independent and one gate is counted");
            }
            var clear=SyntheticRoll(false,true);
            Check.That(RollingLine(clear,"LEFT_LOADED_ROLL_V042010","|102|102|").Contains("closure-solves=Clear3|3"),"third control solve confirmed after PRE");
            Check.That(Field(RollingLine(clear,"LEFT_LOADED_ROLL_STEP_V042010","origin-h=102|3/"),"nativeEvidence")=="Matched","peer can arrive after normal H3 PRE");
        }

        private static void RollingBoundaries()
        {
            foreach (var pair in new[]{("missing","Missing"),("owner","Missing"),("age","StanceOrAge"),("concurrent","Concurrent"),("impulse","LeftImpulse"),("joints","Matched")})
            {
                var text=SyntheticRoll(true,false,pair.Item1);
                var h2=RollingLine(text,"LEFT_LOADED_ROLL_STEP_V042010","origin-h=102|2/");
                Check.That(Field(h2,"nativeEvidence")==pair.Item2 && (Field(h2,"conditionalThreeAnkle-knee-hipMm").StartsWith("NA")== (pair.Item1 is "missing" or "owner")),"native evidence and conditional geometry separate for "+pair.Item1);
                if (pair.Item1=="joints") Check.That(Field(h2,"conditionalThreeAnkle-knee-hipMm").EndsWith("|NA|NA") &&
                    Field(h2,"threeGateMarginMm")!="NA","measured ankle and conditional margin survive unread joint geometry");
                var h3=RollingLine(text,"LEFT_LOADED_ROLL_STEP_V042010","origin-h=102|3/");
                Check.That(Field(h3,"nativeEvidence")=="PeerEndpoint" && Field(h3,"rightMask-visited-groundY_Ns")=="255|False|NA","left gate before right endpoint");
                if (pair.Item1 is "missing" or "owner") Check.That(Field(h3,"conditionalThreeAnkle-knee-hipMm")=="NA|NA|NA","do not cross missing actuator history");
                Check.That(Field(RollingLine(text,"LEFT_LOADED_ROLL_SUMMARY_V042010"),"threeSolved-within-withNativeEvidence").EndsWith("|0"),"incomplete evidence cannot qualify the whole window");
            }
            foreach (string kind in new[]{"stop","release"})
            {
                var text=SyntheticRoll(false,false,kind);
                var primary=RollingLine(text,"LEFT_LOADED_ROLL_V042010","|102|102|");
                // Duplicate scheduling of a different PRE is a missing-solve break before release processing.
                Check.That(Field(primary,"closure-solves")== (kind=="stop" ? "Stop|1" : "MissingSolve|1"),"terminal interval "+kind);
                Check.That(!text.Contains("LEFT_LOADED_ROLL_STEP_V042010/origin-h=102|2/"),"no unobserved horizon emitted");
            }
            foreach (string reason in new[]{"clock","floor","release","load","fault","restart","capture"})
            {
                var a=new Audit(rolling:true);var f=Warning(a);
                var r=Row(f);if (reason=="release") r.Formal=false;if (reason=="load") r.Full=false;
                a.Pre(r,reason=="restart");
                if (reason=="fault") a.Fault();
                if (reason is "clock" or "floor" or "capture")
                {
                    var n=Clock.Next(f);if (reason=="clock") n.Continuity++;if (reason=="floor") n.Floor++;
                    a.Settle(n,-13,n.Floor,reason!="capture",Solve(f,25,26),default);
                }
                string label=reason switch {"clock" or "floor"=>"Clock","release"=>"Release","load"=>"LoadLost","fault"=>"Fault","restart"=>"Restart",_=>"MissingSolve"};
                Check.That(Field(RollingLine(Finished(a),"LEFT_LOADED_ROLL_V042010"),"closure-solves")==label+"|0","no interval borrowed across "+reason);
            }
        }

        private static void BufferedBounds()
        {
            var c=Command(Clock.Sample(dt:1f/60f));var ankle=Vector3.up*.025f;
            var t=Brake.ChooseBuffered(c,ankle,.19f);
            Check.That(t.State==Brake.Status.Feasible && t.Ankle3<=.02900001f && t.Net.x==c.Issued.x && t.Net.z==c.Issued.z,"buffer target and tangent conservation");
            c.KneeV=Vector3.right*.66f;
            Check.That(Brake.Choose(c,ankle,.19f).State==Brake.Status.Feasible && Brake.ChooseBuffered(c,ankle,.19f).State==Brake.Status.KneeLimit,"third predicted knee crosses limit");
            c.KneeV=default;c.HipV=Vector3.right*.66f;
            Check.That(Brake.ChooseBuffered(c,ankle,.19f).State==Brake.Status.HipLimit,"third predicted hip crosses limit");
            c.HipV=default;c.LowerV=-Vector3.up;
            Check.That(Brake.ChooseBuffered(c,ankle,.19f).State==Brake.Status.NoUpwardSpeed,"no reversal");
            Check.Near(Brake.Displacement(50f,.01f,.03f,.007f),.00005f,.00000001f,"zero velocity survives later intervals after large drag");
        }

        private static void RollingCapacity()
        {
            var a=new Audit(rolling:true);var f=Clock.Sample(dt:.02f);
            for (int n=0;n<32;n++) f=Step(a,f,3,3,.02f);
            long before=GC.GetAllocatedBytesForCurrentThread();
            for (int n=0;n<3000;n++) f=Step(a,f,3,3,.02f);
            Check.That(GC.GetAllocatedBytesForCurrentThread()==before,"no allocations on the quiet stream");
            static void Group(Audit audit,int local)
            {
                var at=Warning(audit,local);var next=Step(audit,at,25,27.8f);
                var last=Step(audit,next,27.8f,29.7f);
                var end=Step(audit,last,29.7f,32f);audit.Gate(end,-13);
            }
            var consecutive=new Audit(rolling:true);
            var next=Warning(consecutive);
            float beforeMm=25f;
            foreach (float afterMm in new[]{27.4f,28.8f,29.25f,29.6f,29.82f})
            {
                consecutive.Pre(Row(next));consecutive.Context(Command(next));
                var end=Clock.Next(next,1f/60f);
                consecutive.Settle(end,-13,end.Floor,true,Solve(next,beforeMm,afterMm),default);
                next=end;beforeMm=afterMm;
            }
            consecutive.Pre(Row(next));var four=Finished(consecutive);
            var totals=RollingLine(four,"LEFT_LOADED_ROLL_SUMMARY_V042010");
            Check.That(Field(totals,"active-overflow")=="0|0" && Field(totals,"pairs-origins")=="6|6" &&
                Field(totals,"closures").Contains("Clear3=3"),"a new candidate starts on an older H3 before the right endpoint is retired");
            var warm=new Audit(rolling:true);for(int i=0;i<50;i++) Group(warm,1000+10*i);
            a=new Audit(rolling:true);before=GC.GetAllocatedBytesForCurrentThread();
            for (int i=0;i<50;i++) Group(a,1000+10*i);
            long bytes=GC.GetAllocatedBytesForCurrentThread()-before;
            var text=Finished(a);var summary=RollingLine(text,"LEFT_LOADED_ROLL_SUMMARY_V042010");
            Check.That(bytes==0 && Field(summary,"uniqueGateLeadMasks0to7").EndsWith("|50") && Field(summary,"pairs-origins").EndsWith("|150") &&
                Field(summary,"active-overflow")=="0|0" && Field(summary,"detailOmitted")=="118","no allocation or lost total beyond printable capacity");
            Check.That(text.Split('\n').Count(l=>l.StartsWith("LEFT_LOADED_ROLL_V042010/"))==Audit.DetailCapacity &&
                new[]{1492,1493,1494}.All(n=>RollingLine(text,"LEFT_LOADED_ROLL_V042010","|"+n+"|"+n+"|").Contains("/closure-solves=Gate")),
                "all three near-gate origins survive detail overflow");
        }
    }
}
