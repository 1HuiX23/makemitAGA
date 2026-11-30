using System;
using System.Linq;
using System.Text;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Model;
using MakemitAGA.ActiveRagdollLab.Physics;
using Trace = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace;
using Height = MakemitAGA.ActiveRagdollLab.Physics.RightLandingChainHeight;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;

namespace ARL.Contracts
{
    internal static partial class FootTransitionContracts
    {
        internal static void RunRightChainHeight()
        {
            Check.Run("227 full box and independent signed ankle and shoe contributions at equal depth",ChainEqualDepth);
            Check.Run("227 selected and settled hip and knee substitutions, source binding and physical socket gaps",ChainSubstitutions);
            Check.Run("227 missing poses, source and body cuts, independent native mismatch and partial evidence",ChainGuards);
            Check.Run("227 archive of 41 measured PREs, two deep strong edges and one ordinary loaded recovery from depth",ChainArchive);
            Check.Run("227 a late formal takeover survives a full event archive and a change of motion",ChainLateFormal);
            Check.Run("227 paired callbacks retain the pre-formal edge and the takeover PRE, with one real load receipt",ChainHandoff);
        }

        private static float ChainCorner(Vector3 ankle,Quaternion r,in Trace.SelectedPose p)
        {
            float low=float.PositiveInfinity;
            foreach(int x in new[]{-1,1}) foreach(int y in new[]{-1,1}) foreach(int z in new[]{-1,1})
            {
                var offset=p.Center+Vector3.Scale(p.Half,new Vector3(x,y,z));
                low=MathF.Min(low,(ankle+r*offset).y);
            }
            return low;
        }

        private static void ChainNative(ref Trace.Tick t,Quaternion shoeR)
        {
            var p=t.RightPose;
            t.EntryReferenceValid=true;t.RightReference=Trace.Reference.Entry;
            t.SourceMin=ChainCorner(t.Target,p.Source,p)-p.PlaneTop;
            t.ControlMin=ChainCorner(t.Lower,p.Control,p)-p.PlaneTop;
            t.BoxMin=t.RightEntryMin=ChainCorner(t.Foot,shoeR,p)-p.PlaneTop;
        }

        private static (Trace.Tick t,Height.Leg leg,Quaternion shin,Quaternion shoe,Vector3 thigh,Vector3 calf) ChainCase(int n=19)
        {
            var t=Receipt(n,n+400,n+271);
            t.RightFloorCenter=new Vector3(2,.19f,-3);t.RightFloorHalf=new Vector3(2.5f,.091f,3);
            var rawUpper=Quaternion.AngleAxis(14,new Vector3(.3f,1,.7f));
            var rawLower=rawUpper*Quaternion.AngleAxis(11,Vector3.right);
            var upper=Quaternion.AngleAxis(-8,new Vector3(.2f,.4f,1));
            var shin=upper*Quaternion.AngleAxis(22,Vector3.right);
            var shoe=Quaternion.AngleAxis(-6,new Vector3(1,.1f,.2f));
            var thigh=new Vector3(.064f,-.43f,.039f);var calf=new Vector3(-.024f,-.41f,.051f);
            var hip=new Vector3(.4f,1.19f,-.5f);
            var rawKnee=hip+rawUpper*thigh+Vector3.up*.0013f;
            t.Target=rawKnee+rawLower*calf-Vector3.up*.0007f;
            var reference=hip+Vector3.up*.006f;var parent=reference-Vector3.up*.01f;
            var upperHip=parent+Vector3.up*.002f;var upperKnee=upperHip+upper*thigh;
            var lowerKnee=upperKnee-Vector3.up*.003f;
            t.Lower=lowerKnee+shin*calf;t.Foot=t.Lower+Vector3.up*.004f;
            t.DescentShoe=new RightReleaseDescent.ShoeReading(26,0,.48f,true);
            t.RightPose=new Trace.SelectedPose { Source=Quaternion.AngleAxis(7,Vector3.forward),
                Control=Quaternion.AngleAxis(9,Vector3.right),Center=new Vector3(.012f,-.076f,.051f),
                Half=new Vector3(.047f,.028f,.118f),PlaneTop=t.RightFloorCenter.y+t.RightFloorHalf.y };
            ChainNative(ref t,shoe);
            var leg=new Height.Leg { Step=t.Step,Source=t.Source.Clock,Fixed=t.Local,Committed=true,UpperId=27,
                LowerId=26,ParentId=28,Sockets=new Vector3(hip.y,reference.y,parent.y),RawKneeY=rawKnee.y,
                RawUpperR=rawUpper,RawLowerR=rawLower,UpperR=upper,HipTargetR=Quaternion.AngleAxis(24,Vector3.forward),
                KneeGoal=Quaternion.AngleAxis(-17,Vector3.right),MeasuredHipDelta=upperHip-parent,
                MeasuredAnchors=LegMeasuredAnchors.Capture(true,t.Step,t.Local,t.Step,t.Local,upperHip,upperKnee,lowerKnee) };
            return (t,leg,shin,shoe,thigh,calf);
        }

        private static void ChainEqualDepth()
        {
            var (t,_,shin,_,_,_)=ChainCase();
            float desired=-.0233705f;
            var p=t.RightPose;p.Source=p.Control=Quaternion.identity;
            float lever=ChainCorner(Vector3.zero,p.Source,p);
            t.Target=Vector3.up*(p.PlaneTop-.00384059f-lever);
            foreach(bool rotate in new[]{false,true})
            {
                float lo=0,hi=25;
                if(rotate)
                {
                    for(int i=0;i<30;i++)
                    {
                        float mid=(hi+lo)*.5f;
                        if(ChainCorner(Vector3.zero,Quaternion.AngleAxis(mid,Vector3.right),p)-lever>desired) lo=mid;else hi=mid;
                    }
                }
                p.Control=Quaternion.AngleAxis(rotate?(lo+hi)*.5f:0,Vector3.right);
                t.RightPose=p;t.Lower=t.Target+Vector3.up*(rotate?0f:desired);t.Foot=t.Lower;
                ChainNative(ref t,p.Control);
                var h=Height.Capture(t,p.Control,shin,default);
                Check.That(h.Sole==Height.SoleState.Closed && h.Chain==Height.ChainState.MissingLeg,"sole closes independently");
                Check.Near(h.Minimum.y-h.Minimum.x,desired,.000001f,"identical debt");
                Check.Near(h.Ankle.y-h.Ankle.x,rotate?0:desired,.000001f,"signed height cause");
                Check.Near(h.Lever.y-h.Lever.x,rotate?desired:0,.000001f,"signed shoe cause");
            }
        }

        private static void ChainSubstitutions()
        {
            var (t,leg,shin,shoe,u,v)=ChainCase();
            foreach(bool selectedPlane in new[]{false,true})
            {
                if(selectedPlane) { t.RightReference=Trace.Reference.SelectedPlane;t.EntryReferenceValid=false;t.SourceMin=t.ControlMin=t.RightEntryMin=float.NaN; }
                var h=Height.Capture(t,shoe,shin,leg);
                Check.That(h.Sole==Height.SoleState.Closed && h.Chain==Height.ChainState.Closed &&
                    h.Reference==t.RightReference && h.Upper==leg.UpperId && h.Parent==leg.ParentId,"same PRE, provenance and identities");
                foreach(var (value,expected) in new[]{(h.BindThigh,-.0013f),(h.BindShin,.0007f),(h.PelvisReference,.006f),
                    (h.PelvisResponse,-.010f),(h.HipGap,.002f),(h.KneeGap,-.003f),(h.SocketError,0f),(h.ChainError,0f)})
                    Check.Near(value,expected,.000001f,"independent joint/rig displacement");
                float Endpoint(Quaternion upper,Quaternion relative) => (upper*(u+relative*v)).y;
                var rawKnee=Quaternion.Inverse(leg.RawUpperR)*leg.RawLowerR;
                var measuredKnee=Quaternion.Inverse(leg.UpperR)*shin;
                float raw=Endpoint(leg.RawUpperR,rawKnee),hip=Endpoint(leg.HipTargetR,rawKnee);
                float knee=Endpoint(leg.HipTargetR,leg.KneeGoal),tracked=Endpoint(leg.UpperR,leg.KneeGoal);
                Check.Near(h.HipSelection,hip-raw,.000001f,"hip moves both segments");
                Check.Near(h.KneeSelection,knee-hip,.000001f,"selected relative knee");
                Check.Near(h.HipTracking,tracked-knee,.000001f,"physical hip carrying selected knee");
                Check.Near(h.KneeTracking,Endpoint(leg.UpperR,measuredKnee)-tracked,.000001f,"physical relative knee");
                float carried=ChainCorner(Vector3.zero,shin*(Quaternion.Inverse(leg.RawLowerR)*t.RightPose.Source),t.RightPose);
                Check.Near(h.CarriedShoe,carried-h.Lever.x,.000001f,"source shoe follows measured shin");
                Check.Near(h.SelectedShoe,h.Lever.y-carried,.000001f,"relative ankle selection");
                Check.Near(h.Minimum.z-h.Minimum.y,(t.Foot.y-t.Lower.y)+(h.Lever.z-h.Lever.y),.000001f,"physical minus goal independently closes");
            }
        }

        private static void ChainGuards()
        {
            foreach(string bad in new[]{"clock","root","actualR","plane","heldFoot","unverified","missing","rawNative","goalNative",
                "wrongBox","step","sourceTime","local","lower","upper","parent","notCommitted","noAnchors","shin","target","sourceHip","socket"})
            {
                var (t,leg,shin,shoe,_,_)=ChainCase();
                var sole=Height.SoleState.Closed;var chain=Height.ChainState.Unobserved;
                switch(bad)
                {
                    case "clock": t.Step.SourceSequence++;sole=Height.SoleState.MissingIdentity;break;
                    case "root": t.Source.Root=0;sole=Height.SoleState.MissingIdentity;break;
                    case "actualR": shoe=default;sole=Height.SoleState.MissingPose;break;
                    case "plane": t.RightPose.PlaneTop+=.001f;sole=Height.SoleState.Mismatch;break;
                    case "heldFoot": t.RightPose.Source=default;sole=Height.SoleState.MeasuredOnly;break;
                    case "unverified": t.EntryReferenceValid=false;sole=Height.SoleState.MeasuredOnly;break;
                    case "missing": t.RightReference=Trace.Reference.Unavailable;sole=Height.SoleState.MeasuredOnly;break;
                    case "rawNative": t.SourceMin+=.001f;sole=Height.SoleState.Mismatch;break;
                    case "goalNative": t.ControlMin-=.001f;sole=Height.SoleState.Mismatch;break;
                    case "wrongBox": t.BoxMin+=.001f;sole=Height.SoleState.Mismatch;break;
                    case "step": leg.Step.Sequence++;chain=Height.ChainState.MissingLeg;break;
                    case "sourceTime": leg.Source.Time+=.01f;chain=Height.ChainState.MissingLeg;break;
                    case "local": leg.Fixed++;chain=Height.ChainState.MissingLeg;break;
                    case "lower": leg.LowerId++;chain=Height.ChainState.WrongBody;break;
                    case "upper": leg.UpperId=t.Body;chain=Height.ChainState.WrongBody;break;
                    case "parent": leg.ParentId=leg.LowerId;chain=Height.ChainState.WrongBody;break;
                    case "notCommitted": leg.Committed=false;chain=Height.ChainState.MissingLeg;break;
                    case "noAnchors": leg.MeasuredAnchors=default;chain=Height.ChainState.MissingLeg;break;
                    case "shin": shin=default;chain=Height.ChainState.InvalidGeometry;break;
                    case "target": leg.KneeGoal=default;chain=Height.ChainState.InvalidGeometry;break;
                    case "sourceHip": leg.Sockets.x=float.NaN;chain=Height.ChainState.InvalidGeometry;break;
                    case "socket": leg.Sockets.z+=.005f;chain=Height.ChainState.Mismatch;break;
                }
                var h=Height.Capture(t,shoe,shin,leg);
                Check.That(h.Sole==sole && h.Chain==chain,"fail closed at the corresponding level "+bad);
                var b=new StringBuilder();h.Append(b);
                Check.That(b.ToString().Contains("/hipGap-kneeGap")==h.HasTerms && b.ToString().Contains("/goalMinusRaw-")==h.HasSplit,"absent values never emitted as zero "+bad);
            }
        }

        private static void ChainArchive()
        {
            var rows=Data("RightChainHeight227");
            Check.That(rows.Length==41,"two missed approaches and a recovered trajectory");
            foreach(var r in rows)
            {
                int n=int.Parse(r[1]);
                var t=Receipt(n,int.Parse(r[2]),int.Parse(r[3]));
                var ids=r[4].Split('|').Select(int.Parse).ToArray();
                t.Step.Epoch=t.Source.Clock.Epoch=ids[0];t.Source.Root=ids[1];t.Body=ids[2];t.Floor=ids[4];
                t.DescentShoe=new RightReleaseDescent.ShoeReading(ids[3],0,0,r[6].StartsWith("True|"));
                t.Foot=BudgetV(r[7]);var shoe=BudgetQ(r[8]);t.Lower=BudgetV(r[9]);var shin=BudgetQ(r[10]);
                t.RightFloorCenter=BudgetV(r[13]);t.RightFloorHalf=BudgetV(r[14]);
                t.RightPose=new Trace.SelectedPose { Center=BudgetV(r[11]),Half=BudgetV(r[12]),PlaneTop=t.RightFloorCenter.y+t.RightFloorHalf.y };
                t.BoxMin=Num(r[15])*.001f;t.RightReference=Trace.Reference.Unavailable;
                if(r[16]!="NA") { var native=Values(r[16]);t.EntryReferenceValid=true;t.RightReference=Trace.Reference.Entry;
                    t.SourceMin=native[0]*.001f;t.ControlMin=native[1]*.001f;t.RightEntryMin=native[2]*.001f; }
                var h=Height.Capture(t,shoe,shin,default);
                Check.That(h.HasActual && h.Sole==Height.SoleState.MeasuredOnly && !h.HasSplit && !h.HasTerms,"held source pose absent in archive "+n);
                Check.Near(h.MeasuredError*1000,0,.001f,"measured eight-corner projection from archive "+n);
                if(n==4055 || n==4113)
                {
                    Check.That(r[5]=="Approach|True","first strong edge");
                    Check.Near(1000*(t.ControlMin-t.SourceMin),n==4055?-23.3705f:-23.42775f,.001f,"native debt");
                    float bodyMinusGoal=(t.RightEntryMin-t.ControlMin)*1000;
                    Check.Near(bodyMinusGoal,n==4055?3.1714f:-.38259f,.001f,"actual minus goal");
                    Check.Near(bodyMinusGoal-1000*(t.Foot.y-t.Lower.y),n==4055?5.7866f:2.53725f,.001f,"identified physical ankle/pose response");
                }
                if(n==2743 || n==2751 || n==2754)
                    Check.Near(h.Measured*1000,n==2743?-6.12162f:n==2751?.26843f:1.28595f,.001f,"native recovery from depth");
                if(n==2754)Check.That(r[6].StartsWith("False|") && r[17]=="2|2754|Ordinary" && r[18]=="CLOSED_LOADED_IMPULSE|4|23.6283622","sealed physical receipt");
            }
        }

        private static void ChainLateFormal()
        {
            foreach(bool overflow in new[]{false,true})
            {
                var h=new RightFreeHeightHistory();
                for(int n=1;n<=340;n++)
                {
                    var (t,leg,shin,shoe,_,_)=ChainCase(n);
                    t.Was=false;t.Active=t.Ordinary=n==340;
                    t.Motion=overflow?"STEADY":"TURN";t.Miss=overflow && n%6==2;
                    t.ChainHeight=Height.Capture(t,shoe,shin,leg);
                    h.Read(t,null,!t.Active);
                }
                h.Finish();var log=HeightText(h,1);
                var events=Records(log,"RIGHT_CHAIN_HEIGHT_EVENT_V042270");
                var end=events.Single(r=>Val(r,"origin-local-event")=="1|340|Formal");
                var window=Records(log,"RIGHT_CHAIN_HEIGHT_WINDOW_V042270").Single();
                Check.That(Val(window,"separateFormalPRE")=="340" && Val(end,"detail")=="Here" &&
                    Val(end,"sole-chain-reference")=="Closed|Closed|Entry","bounded extra terminal witness "+overflow);
                Check.That(events.Length==(overflow?33:1) && FreeHeightRows(log,"EVENT").Length==(overflow?32:0),
                    "existing free event contract and independent formal endpoint "+overflow);
            }
        }

        private static void ChainHandoff()
        {
            var trace=new Trace();var ledger=new RightFormalLoadAudit();
            for(int n=1;n<=28;n++)
            {
                var (t,leg,shin,shoe,_,_)=ChainCase(n);
                // A single fixed support. The settled body passes below it, then rises before contact.
                t.RightPose.PlaneTop=ChainCorner(t.Foot,shoe,t.RightPose)-.0013f;
                t.RightFloorCenter.y=t.RightPose.PlaneTop-t.RightFloorHalf.y;
                float dy=n>=9 && n<=17 ? -.007f : 0f;
                var shift=Vector3.up*dy;
                t.Foot+=shift;t.Lower+=shift;t.Target+=shift;
                leg.Sockets+=new Vector3(dy,dy,dy);leg.RawKneeY+=dy;
                var a=leg.MeasuredAnchors;
                leg.MeasuredAnchors=LegMeasuredAnchors.Capture(true,t.Step,t.Local,t.Step,t.Local,
                    a.UpperHip+shift,a.UpperKnee+shift,a.LowerKnee+shift);
                ChainNative(ref t,shoe);
                t.Active=n==1 || (n>=24 && n<=27);t.Was=n==2 || (n>=25 && n<=28);
                t.Ordinary=n==1 || n==24;
                if(n==2 || n==28)t.ReleaseReason=StrongExit;
                t.Phase=n<21?Phase.Swing:n<24?Phase.Approach:Phase.Stance;
                t.Gait=GaitReceipt(n>=21);
                t.ChainHeight=Height.Capture(t,shoe,shin,leg);
                var state=Ledger(t);ledger.Pre(state,t.Ordinary?RightFormalLoadAudit.Start.Ordinary:RightFormalLoadAudit.Start.None);
                if(t.Active)ledger.Callback(state.Frame,t.Floor,false,"STAY",n==1?1f:5.90625f);
                SendPair(trace,t);
            }
            trace.Seal();ledger.Seal();string log=trace.Summary(ledger);
            string[] Rows(string kind)=>Records(log,"RIGHT_CHAIN_HEIGHT_"+kind+"_V042270");
            var sample=Rows("STEP").Single(r=>Val(r,"origin-local")=="2|21");
            Check.That(Val(sample,"steady-strong-strongEdge")=="True|True|True" && Val(sample,"sole-chain-reference")=="Closed|Closed|Entry","first strong edge retained before formal");
            var end=Rows("EVENT").Single(r=>Val(r,"origin-local-event")=="2|24|Formal");
            Check.That(Val(end,"free-strong")=="False|True" && Val(end,"detail")=="Here" &&
                Val(end,"sole-chain-reference")=="Closed|Closed|Entry" && Rows("STEP").All(r=>Val(r,"origin-local")!="2|24"),"formal PRE recorded once and never issued as free");
            Check.That(Val(Rows("WINDOW").First(),"pre-measured-soleClosed-chainClosed-mismatch")=="23|23|23|23|0","includes formal endpoint in coverage");
            Check.That(Records(log,PostCtl).Any(r=>Val(r,"nextActualOutcome-steps-Ns")=="CLOSED_LOADED_IMPULSE|4|23.625"),"only the physical ledger supplies the observed load");
        }
    }
}
