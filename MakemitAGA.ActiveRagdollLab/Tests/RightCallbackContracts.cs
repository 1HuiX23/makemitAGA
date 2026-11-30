using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using MakemitAGA.ActiveRagdollLab.Physics;
using UnityEngine;
using Frame=MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;
using Sample=MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Sample;
using Audit=MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit;

namespace ARL.Contracts
{
    internal static class RightCallbackContracts
    {
        internal static void Run()
        {
            Check.Run("209 replays all five 208 B target windows through native callback ownership and clearance readback",History);
            Check.Run("209 approach joins only the adjacent issued command in either foot order",Approach);
            Check.Run("209 issued vertical spring, damping, feedforward, cap and net override reconcile across step lengths",Terms);
            Check.Run("209 separated native callbacks, physical writes, broken endpoints and bounded coverage",Boundaries);
        }

        private static float F(string v) => v=="NA" ? float.NaN : float.Parse(v,CultureInfo.InvariantCulture);
        private static float M(string v) => F(v)/1000f;
        private static int I(string v) => int.Parse(v,CultureInfo.InvariantCulture);
        private static string Field(string row,string key) => row.Split('/').Single(x=>x.StartsWith(key+"=",StringComparison.Ordinal)).Substring(key.Length+1);
        private static string Render(Audit audit) { var b=new StringBuilder(); audit.Append(b); return b.ToString(); }
        private static string Line(string text,string prefix) => text.Split('\n').Single(x=>x.StartsWith(prefix,StringComparison.Ordinal));
        private static Frame Left(Frame f) { f.Body=-41; return f; }
        private static Frame Make(int local,int shared,int source,float dt=.016666667f) =>
            LeftReleaseContactContracts.Sample(local,shared,source,-12,dt);
        private static Sample Pose(Frame f) => new Sample {Step=f.Step,Source=f.Source,Fixed=f.Local,SupportId=f.Floor,
            GeometryValid=true,BoxReferencesValid=true,FloorHalf=new Vector3(1,1,1),ParentValid=true,KneeHeightsValid=true,AnkleHeightsValid=true,
            Strong=true,Gait=FootLandingOpportunityAudit.Phase.Stance,FivePoint=true,FullFootprint=true,Identity=true,Min=.001f};
        private static void See(RightLandingPhaseAudit phase,Frame f,Sample p) =>
            phase.Observe(f,p,0,false,RightFootPrecontact.End.None,Vector3.zero);

        private static void History()
        {
            using var stream=typeof(RightCallbackContracts).Assembly.GetManifestResourceStream("ARL.Contracts.RightCallback208");
            using var reader=new StreamReader(stream);
            var sets=new List<List<string[]>>();
            while(reader.ReadLine() is string line)
            {
                if (line.StartsWith("#")) continue;
                var d=line.Split('\t'); if (d[0]=="W") sets.Add(new List<string[]>());
                sets[^1].Add(d);
            }
            int positive=0,zero=0,rows=0;
            foreach (var set in sets)
            {
                var w=set[0]; var p=set[1]; int left=I(w[1]),release=I(w[2]),entry=I(w[3]),joined=I(w[4]);
                var audit=new Audit(withNearGround:true,landingPhase:true);
                var first=Make(entry,I(p[2]),I(p[3]),M(p[4])); first.Age=M(p[5]);
                // The source fixture contains only the entry pose and formal PREs. Unarchived approach commands stay missing.
                var at=Left(Make(release,first.Step.Sequence-(entry-release),first.Source.Sequence-1));
                audit.LandingPhase.Begin(left,at); audit.NoteLeftRelease(left,at);
                var pose=Pose(first);
                pose.RawMin=M(p[6]); pose.ControlMin=M(p[7]); pose.Min=M(p[8]);
                pose.ReferenceHipY=M(p[9]); pose.ActualHipY=M(p[10]);
                pose.KneeHeights=new Vector3(0,M(p[11]),M(p[12])); pose.AnkleHeights=new Vector3(0,M(p[13]),M(p[14]));
                See(audit.LandingPhase,first,pose);
                audit.NoteRightOpportunity(first,false);
                foreach(var d in set.Skip(2))
                {
                    var f=Make(I(d[1]),I(d[2]),I(d[3]),M(d[4])); f.Age=M(d[5]); f.Gap=M(d[12]);
                    var s=RightNearGroundContracts.Row(f);
                    s.Min=M(d[10]); s.Pred=M(d[11]); s.GapY=M(d[13]); s.GapXZ=M(d[14]);
                    if(d[0]=="R") { s.Formal=false;s.Authorized=0;s.Life="RELEASE_ON_STRONG_STANCE_EXIT";audit.Pre(s); continue; }
                    s.Base=d[6];s.Gate=d[7];s.Ready=I(d[8]);s.Loads=(LeftHandoffAudit.Load)I(d[9]);
                    s.Eligible=s.Loads==LeftHandoffAudit.Load.Full;
                    audit.Pre(s,f.Local==entry ? Audit.Start.Ordinary : Audit.Start.None);
                    if(float.IsFinite(F(d[18])))
                    {
                        var input=RightNearGroundContracts.Input(s,M(d[18])); input.Foot=f.Body;
                        var parts=new RightNearGroundCandidate.Parts {FootKnown=true,FootCoast=M(d[19]),FootTether=M(d[20]),SoleRotation=M(d[21])};
                        audit.AttachNearGround(f.Step,f.Local,input,parts);
                    }
                    audit.Callback(f,f.Floor,false,I(d[15])==1 ? "ENTER" : "STAY",F(d[17]));
                }
                audit.Seal(); string output=Render(audit);
                string summary=Line(output,"RIGHT_CALLBACK_WINDOW_");
                var milestones=Field(summary,"firstCallback-ready-eligible-full-joined").Split('|');
                Check.That(I(milestones[0])==entry && I(milestones[4])==joined && !summary.Contains("prefixTruncated=True"),"real complete window");
                var stats=Field(summary,"joinedSteps-signedNs").Split('|');
                Check.That(I(stats[0])==I(w[5]),"real joined load count");
                if(joined>0){ positive++;Check.Near(F(stats[1]),F(w[6]),.00003f,"signed joined total"); }
                else { zero++;Check.That(stats[1]=="NA" && Field(summary,"outcome")=="READABLE_ZERO_ONLY","closed zero-only"); }
                var approach=Line(output,"RIGHT_CALLBACK_APPROACH_");
                var heights=Field(approach,"entry").Split('|');
                Check.That(Field(approach,"before")=="NA" && heights.Length==12,"uncaptured older pose stays missing");
                for (int j=3;j<12;j++) Check.Near(F(heights[j]),F(p[j+3]),.0001f,"recorded hip knee shoe pose");
                foreach(var d in set.Skip(2).Where(d=>d[0]=="F" && (joined==0 || I(d[1])<=joined)))
                {
                    rows++; string step=Line(output,"RIGHT_CALLBACK_STEP_V042090/entry-local-shared-source="+entry+"|"+d[1]+"|");
                    string[] next=Field(step,"next-min-pred-gapMm").Split('|'); Check.That(I(next[0])==I(d[1])+1,"next is adjacent");
                    var receipt=Field(step,"receipt-enter-stay-exit-unread-rejected-nonzero-Ns").Split('|');
                    Check.Near(F(receipt[7]),F(d[17]),.00001f,"callback signed Ns");
                    if (float.IsFinite(F(d[18])))
                    {
                        var motions=Field(step,"shoeCoast-tether-cornerMm").Split('|');
                        for(int j=0;j<3;j++) Check.Near(F(motions[j]),F(d[19+j]),.0001f,"old measured contributions");
                        var residual=Field(step,"free-nextMinusFreeMm").Split('|');
                        Check.Near(F(residual[1]),F(d[22]),.00005f,"real native next minus free forecast");
                        Check.That(Field(step,"spring-damper-parent-cap-otherMm")=="NA","old aggregate cannot manufacture causes");
                    }
                }
            }
            Check.That(positive==3 && zero==2 && rows==31,"all five controls with each prefix through first join or release");
        }

        private static void Approach()
        {
            foreach(bool poseFirst in new[]{false,true})
            foreach(bool breakIdentity in new[]{false,true})
            {
                var a=new RightLandingPhaseAudit(); var prior=Make(91,201,180); var entry=Make(92,202,181);
                var left=Left(prior); a.Begin(80,left); a.Release(80,left); See(a,prior,Pose(prior));
                a.RecordIssued(prior.Step,prior.Source,prior.Local,new Vector3(5,-2,1),Vector3.zero);
                if(breakIdentity) entry.Continuity++;
                if(poseFirst) See(a,entry,Pose(entry));
                a.Opportunity(entry,false);
                var b=new StringBuilder();a.AppendApproach(b,80,entry);string row=b.ToString();
                Check.That(Field(row,"beforeShoe-knee-commonAy")==(breakIdentity ? "NA" : "5|-2|1"),"same adjacent right foot");
                if(!breakIdentity) Check.That(Field(row,"entry").StartsWith("92|")==poseFirst && Field(row,"before").StartsWith("91|"),"entry order");
                var foreign=entry;foreign.Floor++;
                b.Clear();a.AppendApproach(b,80,foreign);Check.That(Field(b.ToString(),"before")=="NA","no cross-floor pairing");
            }
        }

        private static void Terms()
        {
            var cmd=new RightAnkleLandingSequence.Tether {IssuedLocal=43, Raw=new Vector3(25,22,4),
                VerticalTerms=new Vector3(2,25,-5), BaselineAppliedY=17};
            foreach (float dt in new[]{.008f,.01667f,.033f,.08f})
            {
                float scale=dt*dt*MathF.Max(0,1-dt*.2f);
                var v=RightCallbackAnkle.Read(cmd,43,19,scale);
                Check.That(v.Known,"matched writer");Check.Near(v.Limit,-5*scale,1e-7f,"sphere cap difference");
                Check.Near(v.Other,2*scale,1e-7f,"published net difference");
                Check.Near(v.Spring+v.Damper+v.Transport+v.Limit+v.Other,19*scale,1e-7f,"actual issued travel");
            }
            Check.That(!RightCallbackAnkle.Read(cmd,42,19,1).Known && !RightCallbackAnkle.Read(cmd,43,float.NaN,1).Known,"missing and nonfinite");
            cmd.Raw.y=21;Check.That(!RightCallbackAnkle.Read(cmd,43,19,1).Known,"inconsistent native law");
        }

        private static void Boundaries()
        {
            foreach(string mode in new[]{"preview","unread","exit","missing","write","broken","cap"})
            {
                var a=new Audit(withNearGround:true,landingPhase:true);var f=Make(91,201,180);
                a.NoteLeftRelease(70,Left(f));a.NoteRightOpportunity(f,false);
                int total=mode=="cap" ? Audit.DetailLimit+5 : 1;
                for(int j=0;j<total;j++)
                {
                    var at=Make(91+j,201+j,180+j);var r=RightNearGroundContracts.Row(at);
                    a.Pre(r,j==0 ? Audit.Start.Ordinary : Audit.Start.None);
                    var input=RightNearGroundContracts.Input(r,.005f);input.Foot=at.Body;
                    a.AttachNearGround(at.Step,at.Local,input,new RightNearGroundCandidate.Parts {FootKnown=true});
                    if(mode=="write") a.NoteFirstReady(at.Step,at.Local,RightFirstReadyRescue.Result.Applied);
                    if(mode!="missing") a.Callback(at,at.Floor,mode=="preview",mode=="exit" ? "EXIT":"STAY",mode=="unread" ? float.NaN:0f);
                }
                var end=Make(91+total,201+total,180+total); if(mode=="broken") end.Body++;
                var boundary=RightNearGroundContracts.Row(end);boundary.Formal=false;boundary.Authorized=0;a.Pre(boundary);a.Seal();
                var result=Render(a);
                var row=Line(result,"RIGHT_CALLBACK_STEP_V042090/entry-local-shared-source=91|91|");
                string read=Field(row,"receipt-enter-stay-exit-unread-rejected-nonzero-Ns").Split('|')[0];
                Check.That(read==(mode=="broken"?"Unclosed":mode=="missing"?"NoMatchingReading":
                    mode is "preview" or "exit" or "unread" ? "Ambiguous":"Zero"),"receipt class "+mode);
                Check.That((Field(row,"next-min-pred-gapMm")=="NA")==(mode=="broken"),"broken identity");
                Check.That(row.Contains("/shoeCoast-tether-cornerMm=")==(mode!="write"),"never assign the native endpoint to a pre-write model");
                if(mode=="cap") Check.That(Line(result,"RIGHT_CALLBACK_WINDOW_").Contains("prefixTruncated=True"),"bounded output labelled");
            }
        }
    }
}
