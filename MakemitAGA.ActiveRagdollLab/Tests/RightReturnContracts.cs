using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using MakemitAGA.ActiveRagdollLab.Physics;
using MakemitAGA.ActiveRagdollLab.Runtime;
using UnityEngine;
using Budget = MakemitAGA.ActiveRagdollLab.Physics.RightReturnBudget;
using Near = MakemitAGA.ActiveRagdollLab.Physics.RightNearGroundCandidate;
using Height = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffHeight;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;
using Sample = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Sample;

namespace ARL.Contracts
{
    internal static partial class RightReturnContracts
    {
        internal static void Run()
        {
            Check.Run("210 actual 209 B five-window geometry screen and untouched native positive controls",History);
            Check.Run("210 closed-loop two-link displacement, drag and native spherical command budgets",Budgets);
            Check.Run("210 one preparation and two adjacent PREs on one causal trajectory",Corridor);
            Check.Run("210 partial receipts, peer changes, competing writes and current-step callback ownership",Cuts);
            Check.Run("210 target-to-ordinary join delivers the stop-time replay exactly once per native window",Integration);
            Check.Run("210 latest continuous high approach and a missing, stale or unordered entry",Rise);
            Check.Run("210 observer cost peak belongs to the measured solve and run generation",Timing);
            Check.Run("213 archived right return seed decisions and measured conditional geometry",ArchivedProjection);
            Check.Run("213 strict free and velocity-projected thresholds and a later eligible PRE",ProjectionBounds);
            Check.Run("213 contact receipts at an adjacent PRE and an ordinary release",ReturnReceipts);
            Check.Run("213 shared and diverging projections in the native stop report",ProjectedReport);
            Check.Run("214 seed decisions on eight recorded low right entries and three native load controls",ArchivedRecheckSeeds);
            Check.Run("214 conditional budget replay of 2749, 5102 and 5947 over the missing knee and ankle inputs",ArchivedRecheckBudgets);
            Check.Run("214 veto expires at its immediate successor and respects clocks, contacts and forecast boundaries",RecheckBoundaries);
            Check.Run("214 independent all-steady and left-linked summaries with one replay of each native window",ReturnCohorts);
            Check.Run("214 stop report compares all three policies on the eight unlinked archived windows",ArchivedStop214);
            Check.Run("215 ordinary PD versus additional shoe command on recorded 2886, 5242 and 5929",ArchivedHandoff215);
            Check.Run("215 physical owner publication, rebase and two conditional endpoints in the compact report",HandoffReport215);
            Check.Run("215 broken receipts, changed geometry, competing commands and nonzero closure cut the handoff",HandoffCuts215);
        }

        private static float F(string s) => s=="NA" ? float.NaN : float.Parse(s,CultureInfo.InvariantCulture);
        private static int I(string s) => int.Parse(s,CultureInfo.InvariantCulture);
        private static void History()
        {
            using var reader=new StreamReader(typeof(RightReturnContracts).Assembly.GetManifestResourceStream("ARL.Contracts.RightReturn209"));
            var data=reader.ReadToEnd().Split('\n',StringSplitOptions.RemoveEmptyEntries).Where(l=>l[0]!='#').Select(l=>l.Split('\t')).ToArray();
            var seeds=new List<int>();
            int zeroPairs=0; float maxResidual=0f;
            foreach (var w in data.Where(v=>v[0]=="W"))
            {
                int entry=I(w[1]), seed=0;
                float first=float.NaN;
                bool rise=false;
                Audit.Step previous=default;
                foreach (var p in data.Where(v=>v[0]=="P" && v[1]==w[1]))
                {
                    var f=LeftReleaseContactContracts.Sample(I(p[2]),I(p[3]),I(p[4]),dt:F(p[5])*.001f);
                    f.Age=F(p[6])*.001f;
                    float y=F(p[9])*.001f, xz=F(p[10])*.001f;
                    f.Gap=MathF.Sqrt(y*y+xz*xz);
                    var row=RightNearGroundContracts.Row(f);
                    row.Min=F(p[7])*.001f; row.Pred=F(p[8])*.001f; row.Base=p[11]; row.Gate=p[12]; row.Ready=I(p[13]); row.Next=I(p[17]);
                    if (float.IsNaN(first)) first=row.Min;
                    else
                    {
                        if (Budget.LowEntry(first) && seed==0 && Budget.Returning(rise,previous.Min,row) &&
                            Budget.SlowReturn(row.Min,F(p[15])*.001f)) seed=f.Local;
                        if (f.Local==3503)
                        {
                            Check.That(RightLandingPhaseAudit.PairBound(previous,row,out float dy),"historical common offset");
                            Check.Near(dy*1000f,-1.507614f,.00001f,"optimistic two-PRE bound");
                        }
                        rise|=row.Min>first && row.Min>previous.Min;
                    }
                    if (p[16]=="Zero" && float.IsFinite(F(p[18])))
                    { zeroPairs++; maxResidual=MathF.Max(maxResidual,MathF.Abs(F(p[18]))); }
                    // These records lack the real XYZ/hip budgets. Do not synthesize a successful trial from them.
                    previous=row;
                }
                seeds.Add(seed);
                if (entry==4800 || entry==5694)
                {
                    Check.That(seed==0 && I(w[3])==(entry==4800?4:6),"native loaded steps untouched by geometric screen");
                    Check.Near(F(w[4]),entry==4800?23.5633521f:35.3709097f,.00001f,"signed native impulse");
                }
                if (entry==4047) Check.That(!Budget.LowEntry(first) && first>.021f,"high entry is not a return seed");
            }
            Check.That(zeroPairs==31 && maxResidual<.000060f,"all adjacent zero-impulse native free predictions checked in mm");
            Check.That(seeds.SequenceEqual(new[]{2768,3500,0,0,0}),"two screening opportunities and both clean historical controls");
            var x=data.Single(p=>p[0]=="X" && p[2]=="4024");
            Check.That(F(x[11])<-13 && F(x[12])>7 && F(x[13])>7 && F(x[10])>5,
                "actual 4024 source fell as both physical ankle points rose above their prior positions");
        }

        private static readonly float[] Min={.0007f,.006f,.0056f,.0042f,.0032f,.003f};
        private static readonly float[] Free={.006f,.0056f,.0042f,.0032f,.003f,.003f};
        private static Audit.Step Row(int n)
        {
            var r=RightNearGroundContracts.Row(LeftReleaseContactContracts.Sample(local:60+n,shared:80+n,source:90+n));
            r.Min=r.Pred=Min[n]; r.Next=r.Frame.Local+1; r.Stay=1;
            if (n==0) { r.Base="AWAIT_FRESH_FORMAL_CALLBACK"; r.Gate="NO_AUTHORIZED_CONTACT"; }
            return r;
        }
        private static Height.Input Input(in Audit.Step row,int n) => RightNearGroundContracts.Input(row,Free[n],Free[n]);
        private static Budget.Lane Prefix(int count)
        {
            var lane=new Budget.Lane();
            for (int n=0;n<count;n++) { var r=Row(n); lane.Visit(r,true,Input(r,n)); }
            return lane;
        }

        private static void Budgets()
        {
            var r=Row(2); var i=Input(r,2);
            var t=Budget.Plan(r,i,default,true);
            Check.That(t.Issued && t.End.Altered && t.Min>.002f,"first solve may prepare above band");
            Check.Near(t.End.FootY,-Budget.StepLimit,2e-8f,"preparation limited to 0.90 mm");
            Check.That(!Budget.Plan(r,i,default,false).Issued,"subsequent solve cannot spend another preparation");
            i.Ankle.Raw=i.Ankle.Issued=new Vector3(36,0,48);
            Check.That(!Budget.Plan(r,i,default,true).Issued,"native XZ exhausts vertical room");
            i=Input(r,2); i.KneeGap=Vector3.up*.03f;
            Check.That(Budget.Plan(r,i,default,true).State==Near.Status.HardGap,"real 30 mm knee boundary");
            i=Input(r,2); i.Hips.RightRatio=1.01f;
            Check.That(Budget.Plan(r,i,default,true).State==Near.Status.HipBudget,"both hip budgets required");

            r=Row(3); i=Input(r,3); i.Ankle.Drag=.6f; i.Knee.Drag=.4f;
            i.FreeDelta=new Vector3(.002f,-.00385f,0f);
            var u=Budget.Plan(r,i,t.End,false);
            Check.That(u.Issued && u.End.LowerY<0f && u.Gap<=Height.GuardGap+1e-7f,"matched shin accompanies descending shoe");
            float dt=r.Frame.Step.Dt;
            void Validate(Height.Law law,float old,float velocity,float feedback,float end,float net)
            {
                float coast=old+velocity*dt*(1-law.Drag*dt), response=dt*dt*(1-law.Drag*dt);
                var cmd=law.Issued; cmd.y=net;
                Check.Near(end,coast+(net-law.Issued.y)*response,1e-8f,"actual semi-implicit displacement");
                Check.That(Math.Abs(end-(coast+response*feedback))<=Budget.StepLimit+1e-7f && Math.Abs(end-coast)<=Budget.StepLimit+1e-7f && cmd.magnitude<=law.Cap+.00001f,
                    "incremental budget applies after passive PD, full XYZ cap holds");
            }
            Validate(i.Knee,t.End.LowerY,t.End.LowerV,-i.Knee.Kp*t.End.LowerY-i.Knee.Kd*t.End.LowerV,u.End.LowerY,u.KneeY);
            Validate(i.Ankle,t.End.FootY,t.End.FootV,i.Ankle.Kp*(t.End.LowerY-t.End.FootY)+i.Ankle.Kd*(t.End.LowerV-t.End.FootV),u.End.FootY,u.FootY);
            i.Ankle.Raw=new Vector3(70,20,0); i.Ankle.Issued=Vector3.ClampMagnitude(i.Ankle.Raw,i.Ankle.Selected);
            Check.That(!Budget.Plan(r,i,t.End,false).Issued,"clipped PD rotating the native lateral vector is unresolved");
        }

        private static void Corridor()
        {
            var a=Prefix(3);
            Check.That(a.Seed==62 && a.Commands==1 && a.Reason==Budget.End.Open,"seed from native free forecast at current PRE");
            var b=Prefix(4);
            Check.That(b.First==0 && b.Read.State==Near.Status.GeometryOutside && b.Commands==2,"preparation has no ready credit");
            var c=Prefix(5);
            Check.That(c.First==64 && c.Second==0 && c.Commands==3 && c.Read.State==Near.Status.VerifiedGeometry,"first measured conditional sample");
            var d=Prefix(6);
            Check.That(d.Reason==Budget.End.Pair && d.First==64 && d.Second==65 && d.Altered,"two strictly adjacent reads");
            var changed=Row(5); changed.Frame.Step.Dt=.04f;
            var next=Input(changed,5);
            float v=c.Trial.End.FootV;
            c.Visit(changed,true,next);
            Check.Near(c.Read.Projected,changed.Pred+c.Trial.End.FootY+v*.04f,1e-7f,"readback uses endpoint dt");
        }

        private static void Cuts()
        {
            var a=new Budget.Lane();
            var entry=Row(0); a.Visit(entry,false,default); var crest=Row(1); a.Visit(crest,false,default);
            var r=Row(2); a.Visit(r,true,Input(r,2));
            Check.That(a.Seed==62 && a.Commands==1,"native rise can precede the first needed force budget");
            a=Prefix(2);
            r.Nonzero=1; r.Impulse=25; r.ShoeWriteAttempt=true;
            a.Visit(r,true,Input(r,2));
            Check.That(a.Commands==1 && a.Seed==62,"current solve outcome cannot choose the seed");
            var next=Row(3); a.Visit(next,true,Input(next,3));
            Check.That(a.Reason==Budget.End.NativeIntervention && a.First==0,"completed physical write censors altered solve");
            foreach (var kind in new[]{"nonzero","unread","rejected","exit","noCallback","clock","age","floor","peer","receipt","budget","truncate"})
            {
                a=Prefix(2); r=Row(2);
                if (kind=="nonzero") r.Nonzero=1;
                if (kind=="unread") r.Unread=1;
                if (kind=="rejected") r.Rejected=1;
                if (kind=="exit") r.Exit=1;
                if (kind=="noCallback") r.Stay=0;
                var input=Input(r,2);
                if (kind=="budget") input.Ankle.Cap=0;
                a.Visit(r,kind!="receipt",input);
                next=Row(3);
                if (kind=="clock") next.Frame.Local++;
                if (kind=="age") next.Frame.Age=.101f;
                if (kind=="floor") next.Frame.Floor--;
                var endpoint=Input(next,3);
                if (kind=="peer") endpoint.Right.Foot.Body--;
                if (kind=="truncate") a.Close(false); else a.Visit(next,true,endpoint);
                Check.That(a.Reason!=Budget.End.Open && a.Reason!=Budget.End.Pair && a.Second==0,"unavailable evidence "+kind);
            }
        }

        private static void Integration()
        {
            foreach (bool laterNativeLoad in new[]{false,true}) CheckWindow(laterNativeLoad);
        }

        private static void CheckWindow(bool laterNativeLoad)
        {
            var audit=new Audit(withNearGround:true,landingPhase:true);
            var left=Row(0).Frame; left.Body=-41;
            audit.LandingPhase.Begin(50,left); audit.NoteLeftRelease(50,left);
            audit.NoteRightOpportunity(Row(0).Frame,false);
            for (int n=0;n<Min.Length;n++)
            {
                var r=Row(n);
                r.Stay=0; r.Next=0; // Production Pre sees no callback for its own upcoming solve.
                audit.Pre(r,n==0 ? Audit.Start.Ordinary : Audit.Start.None);
                if (n==0)
                {
                    var live=new StringBuilder(); audit.Append(live);
                    Check.That(live.ToString().Contains("RIGHT_APPROACH_RISE_V042100/left-entry=50|60/formalEntrySoleMm=NA"),
                        "pending initial PRE has no closed height receipt");
                }
                audit.AttachNearGround(r.Frame.Step,r.Frame.Local,Input(r,n),default);
                audit.Callback(r.Frame,r.Frame.Floor,false,"STAY",0f);
            }
            var end=RightNearGroundContracts.Row(LeftReleaseContactContracts.Next(Row(5).Frame));
            if (laterNativeLoad)
            {
                var loaded=RightNearGroundContracts.Full(end);
                audit.Pre(loaded); audit.Callback(loaded.Frame,loaded.Frame.Floor,false,"STAY",5f);
                end=RightNearGroundContracts.Row(LeftReleaseContactContracts.Next(loaded.Frame));
            }
            end.Formal=false; end.Authorized=0; end.Life="RELEASE_ON_STRONG_STANCE_EXIT"; audit.Pre(end); audit.Seal();
            var b=new StringBuilder(); audit.Append(b); string result=b.ToString(); b.Clear(); audit.Append(b);
            Check.That(result==b.ToString() && result.Contains("RIGHT_RETURN_WINDOW_V042100/left-entry=50|60/outcome=Pair/seed-last-solves-first-second=62|65|3|64|65"),"deterministic sealed replay");
            if (laterNativeLoad)
                Check.That(result.Contains("/seeded-altered-pairs-cleanZeroPairs=1|1|1|0/nativePositive-altered-unresolved=1|1|0") &&
                    result.Contains("/nativeJoinedSteps-Ns=1|5"),"candidate modifying a native success is an explicit regression risk");
            else
                Check.That(result.Contains("/seeded-altered-pairs-cleanZeroPairs=1|1|1|1/nativePositive-altered-unresolved=0|0|0") &&
                    result.Contains("/nativeJoinedSteps-Ns=0|NA"),"conditional pair never fabricates solver load");
        }

        private static void Rise()
        {
            foreach (string kind in new[]{"continuous","gap","stale","earlyEntry","reset","missingHip"})
            {
                var audit=new RightLandingPhaseAudit();
                var left=Row(0).Frame; left.Body=-41; audit.Begin(55,left);
                float[] biases={.006f,.001f,.002f,.008f,.009f,.01f};
                var entry=Row(5).Frame;
                if (kind=="gap") { entry.Local++; entry.Step.Sequence++; }
                for (int n=0;n<6;n++)
                {
                    var f=n==5?entry:Row(n).Frame;
                    if (n==5 && kind=="earlyEntry") break;
                    if (n==4 && kind=="stale") f.Age=.2f;
                    float raw=n<3 ? .2f : .197f;
                    float bias=kind=="reset" && n==5 ? .001f : biases[n];
                    var p=new Sample { Step=f.Step,Source=f.Source,Fixed=f.Local,SupportId=f.Floor,GeometryValid=true,FloorHalf=new Vector3(1,1,1),
                        BoxReferencesValid=true,AnkleHeightsValid=true,KneeHeightsValid=true,ParentValid=kind!="missingHip",
                        RawHipY=.7f,ReferenceHipY=.7f,ActualHipY=.71f,
                        KneeHeights=new Vector3(.45f,.46f,.47f),AnkleHeights=new Vector3(raw,raw+bias,raw+bias) };
                    audit.Observe(f,p,0,false,RightFootPrecontact.End.None,default);
                }
                left=entry;left.Body=-41; audit.Release(55,left); audit.Opportunity(entry,false);
                var b=new StringBuilder();audit.AppendRise(b,55,entry,.021f); string msg=b.ToString();
                if (kind=="continuous" || kind=="missingHip")
                {
                    Check.That(msg.Contains("/coverage=MeasuredCrossing/start-through-release=63|65|65") &&
                        msg.Contains("/beforeOnsetDyMm=61|62|") && msg.Contains("/firstOppositeDyMm=62|63|"),"last continuous crossing and preceding source motion");
                    if (kind=="missingHip") Check.That(msg.Contains("/onsetDyMm=62|63|NA|NA|NA|"),"no fake zeros for absent proximal heights");
                }
                else Check.That(msg.Contains("/coverage="+(kind=="reset"?"BelowBiasMark":kind=="earlyEntry"?"MissingEntryPose":"LeftCensored")),"censored or cleared interval "+kind);
            }
        }

        private static void Timing()
        {
            var cost=new LandingObservationTiming(); cost.Begin(PelvisDynamicReceiverIsolation.DynamicHipArmB);
            var f=Row(0).Frame;
            using (cost.MeasureRight(LandingObservationTiming.Stage.RightFormalLoad,f.Step,f.Local)) { }
            var pending=cost.MeasureRight(LandingObservationTiming.Stage.RightNearGround,f.Step,777);
            cost.Seal(); cost.Begin(PelvisDynamicReceiverIsolation.DynamicHipArmA); pending.Dispose();
            Check.That(cost.Summary().Contains("stage=RightNearGround/maxMs=NA/epoch-shared-local-source=NA"),"previous generation discarded");
            using (cost.MeasureRight(LandingObservationTiming.Stage.RightFormalLoad,f.Step,f.Local)) { }
            f.Step.SourceSequence=0;
            using (cost.MeasureRight(LandingObservationTiming.Stage.RightNearGround,f.Step,70)) { }
            cost.Seal(); string[] lines=cost.Summary().Split('\n');
            Check.That(lines.Single(l=>l.StartsWith("LANDING_COST_PEAK_V042100/stage=RightFormalLoad")).EndsWith("/epoch-shared-local-source=4|80|60|90") &&
                lines.Single(l=>l.StartsWith("LANDING_COST_PEAK_V042100/stage=RightNearGround")).EndsWith("/epoch-shared-local-source=4|80|70|NA"),"stage maxima carry their own clocks");
        }
    }
}
