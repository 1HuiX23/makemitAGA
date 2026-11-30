using System;
using MakemitAGA.ActiveRagdollLab.Physics;
using Row216 = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit.Step;
using Input216 = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffHeight.Input;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit;
using Near = MakemitAGA.ActiveRagdollLab.Physics.RightNearGroundCandidate;
using Rescue = MakemitAGA.ActiveRagdollLab.Physics.RightFirstReadyRescue;
using Pre = MakemitAGA.ActiveRagdollLab.Physics.RightFootPrecontact;

namespace ARL.Contracts
{
    internal static partial class RightBeforeFirstContracts
    {
        // Replay the 216 arm mapping explicitly. Both current arms use the old B setting.
        private static Rescue.Mode Post216Mode(string arm) => arm==ArmA ? Rescue.Mode.Observe : Rescue.Mode.Apply;
        private static Rescue.Result Issue216(Audit audit,in Row216 row,in Input216 input,string arm,Shoe shoe,
            Rescue.SeedReceipt? seed=null) => audit.CompleteShoe(row.Frame.Step,row.Frame.Local,input,
                RightBeforeFirstAudit.ForArm(arm),Rescue.ForArm(arm),shoe,seed,null,Post216Mode(arm));

        private static Audit PostAudit(string arm) => new Audit(firstReady:Rescue.ForArm(arm),beforeFirst:true,
            earlyPolicy:RightBeforeFirstAudit.ForArm(arm),postBand:Post216Mode(arm));

        private static void BeforePostSample(Audit audit,Shoe shoe,string arm,int origin,string variant,bool current=false)
        {
            for (int j=0;j<3;j++)
            {
                var r=RowAt(origin+j);
                r.LinkedPrecontact=origin-6;
                var stamp=r.Frame;
                if (variant=="foreign") stamp.Floor++;
                bool expiry=variant=="expiry";
                var proof=new Pre.EntryProof(stamp,r.LinkedPrecontact,expiry ? Pre.End.ExtensionLimit : Pre.End.Handoff,
                    expiry ? origin-1 : origin,6,variant=="unverified" ? 5 : 6,6);
                if (variant=="unlinked") r.LinkedPrecontact=0;
                if (variant=="unknown" && j==0) r.GeometryReadFault=true;
                audit.Pre(r,j==0 ? Audit.Start.Ordinary : Audit.Start.None,j==0 ? proof : default);
                var i=Input(r);
                shoe.Ready=r.Ready;
                if (current) audit.CompleteShoe(r.Frame.Step,r.Frame.Local,i,arm,shoe,null,null);
                else Issue216(audit,r,i,arm,shoe);
                if (variant=="missing" && j==0) continue;
                Hit(audit,r,j==0 && variant=="priorHit" ? .01f : 0f);
            }
        }

        private static Rescue.Result FirstPostSample(Audit a,Shoe shoe,string arm,int local,float drop,string variant,
            bool exact=false)
        {
            var r=RightNearGroundContracts.Ready(RowAt(local));
            if (variant=="turn") r.Motion="TURN";
            a.Pre(r); shoe.Ready=1;
            var i=Input(r,.00195f+drop,.00195f+2f*drop);
            Rescue.SeedReceipt? receipt=null;
            if (exact || variant=="inconsistent")
            {
                var trial=Near.Plan(r,i,default,false);
                trial.End.FootY=-drop;
                if (variant=="inconsistent") trial.FootY-=.01f;
                receipt=new Rescue.SeedReceipt(r.Frame,trial);
            }
            return Issue216(a,r,i,variant=="wrongArm" ? ArmA : arm,shoe,receipt);
        }

        private static void PostBandGuards()
        {
            foreach (var arm in new[]{ArmA,ArmB})
            foreach (var variant in new[]{"valid","foreign","unlinked","unverified","expiry","unknown","missing","priorHit","turn","inconsistent","noOwner"})
            {
                var a=PostAudit(arm); var shoe=new Shoe{WrongOwner=variant=="noOwner"};
                BeforePostSample(a,shoe,arm,40,variant);
                var action=FirstPostSample(a,shoe,arm,43,.00070f,variant);
                var expected=variant=="noOwner" ? Rescue.Result.OwnerUnavailable : variant!="valid" ? Rescue.Result.None :
                    arm==ArmA ? Rescue.Result.Observed : Rescue.Result.Applied;
                Check.That(action==expected && shoe.PostWrites==(action==Rescue.Result.Applied ? 1 : 0),
                    "no expanded authority without proof of the direct transfer, clean formal history, exact forecast and owner "+arm+"/"+variant);
                var w=a.FirstReady.AppliedShoe(RowAt(43).Frame);
                Check.That((w.By==RightReturnHandoff.Owner.FirstReadyAdjacent)==(action==Rescue.Result.Applied),"published distinct write receipt");
                if (action==Rescue.Result.Applied)
                    Check.That(w.Original.x==shoe.Net.x && w.Original.z==shoe.Net.z && w.NetY==shoe.Net.y &&
                        w.NetY<w.Original.y && shoe.Published==1,"only a reduced vertical acceleration");
            }
            foreach (float drop in new[]{.0005f,MathF.BitIncrement(.0005f),.0009f,MathF.BitIncrement(.0009f)})
            foreach (var arm in new[]{ArmA,ArmB})
            {
                var a=PostAudit(arm); var shoe=new Shoe();
                BeforePostSample(a,shoe,arm,40,"valid");
                var action=FirstPostSample(a,shoe,arm,43,drop,"valid",true);
                var expected=drop<=.0005f ? Rescue.Result.Applied : drop>.0009f ? Rescue.Result.None :
                    arm==ArmA ? Rescue.Result.Observed : Rescue.Result.Applied;
                Check.That(action==expected,"exact open/closed post-first boundary for "+arm+" at "+drop);
            }
            foreach (var variant in new[]{"wrongArm","writeFault","publishFault"})
            {
                var a=PostAudit(ArmB); var shoe=new Shoe{WriteFault=variant=="writeFault",PublishFault=variant=="publishFault"};
                BeforePostSample(a,shoe,ArmB,40,variant);
                var action=FirstPostSample(a,shoe,ArmB,43,.00070f,variant);
                var expected=variant=="wrongArm" ? Rescue.Result.None :
                    variant=="writeFault" ? Rescue.Result.WriteFault : Rescue.Result.PublishFault;
                Check.That(action==expected && a.FirstReady.AppliedShoe(RowAt(43).Frame).By==RightReturnHandoff.Owner.None,"only published writes have a receipt");
                if (!Rescue.Safe(action))
                {
                    var retry=FirstPostSample(a,shoe,ArmB,43,.00070f,variant);
                    Check.That(action==retry && shoe.PostWrites==1 && shoe.Published==0,"terminal issue cannot retry a physical pulse");
                    Has(Report(a),"qualified-withheld-written-ownerMiss-fault=1|0|0|0|1");
                }
            }
        }

        private static void PostBandCapacity()
        {
            static void RunOne(Audit audit,Shoe shoe,string arm,int n)
            {
                BeforePostSample(audit,shoe,arm,n,"valid");
                FirstPostSample(audit,shoe,arm,n+3,.00070f,"valid");
                Hit(audit,RowAt(n+3));
                var second=RightNearGroundContracts.Full(RowAt(n+4)); audit.Pre(second); Hit(audit,second,5f);
                Release(audit,n+5);
            }
            foreach (var arm in new[]{ArmA,ArmB})
            {
                var warm=PostAudit(arm); var shoe=new Shoe();
                for (int j=0;j<80;j++) RunOne(warm,shoe,arm,40+8*j);
                var a=PostAudit(arm); shoe=new Shoe();
                long initial=GC.GetAllocatedBytesForCurrentThread();
                for (int j=0;j<80;j++) RunOne(a,shoe,arm,40+8*j);
                long allocated=GC.GetAllocatedBytesForCurrentThread()-initial;
                Check.That(allocated==0 && shoe.Published==(arm==ArmB ? 80 : 0),
                    "no managed allocations or missed decisions past retained-window capacity, bytes="+allocated);
                var report=Report(a);
                Has(report,arm==ArmB ? "qualified-withheld-written-ownerMiss-fault=80|0|80|0|0" :
                    "qualified-withheld-written-ownerMiss-fault=80|80|0|0|0");
                Has(report,"/secondJoined=80/windowJoined-noJoin-unknown-laterWrite=80|0|0|0");
            }
        }

        private static void PostBandOutcomes()
        {
            foreach (var arm in new[]{ArmA,ArmB})
            foreach (var end in new[]{"load","zero","open","unreadFirst","laterCommon"})
            {
                var a=PostAudit(arm); var shoe=new Shoe();
                BeforePostSample(a,shoe,arm,40,"valid");
                var r=RightNearGroundContracts.Ready(RowAt(43));
                var action=FirstPostSample(a,shoe,arm,43,.00070f,"valid");
                bool b=arm==ArmB;
                Check.That(action==(b ? Rescue.Result.Applied : Rescue.Result.Observed),"physical arm switch");
                Check.That(FirstPostSample(a,shoe,arm,43,.00070f,"valid")==Rescue.Result.None,"duplicate PRE never reissues");
                Hit(a,r,end=="unreadFirst" ? float.NaN : 0f);
                if (end=="laterCommon")
                {
                    for (int n=44;n<=46;n++)
                    {
                        r=RowAt(n);a.Pre(r);shoe.Ready=0;
                        Issue216(a,r,Input(r),arm,shoe);Hit(a,r);
                    }
                    action=FirstPostSample(a,shoe,arm,47,.0003f,"valid");
                    Check.That(b ? action==Rescue.Result.None : action==Rescue.Result.Applied,
                        "A can still issue a common correction later; B has already used its write");
                    Hit(a,RowAt(47));Release(a,48);
                }
                else
                {
                    r=RightNearGroundContracts.Full(RowAt(44)); a.Pre(r);
                    if (end!="open")
                    {
                        Hit(a,r,end is "load" or "unreadFirst" ? 5.72f : 0f);Release(a,45);
                    }
                }
                var report=Report(a);
                Has(report,b ? "postScope-action=Qualified|Applied" : "postScope-action=Qualified|Observed");
                Has(report,b ? "qualified-withheld-written-ownerMiss-fault=1|0|1|0|0" : "qualified-withheld-written-ownerMiss-fault=1|1|0|0|0");
                Has(report,end=="load" ? "/secondJoined=1/" : "/secondJoined=0/");
                var row=Event(report,"RIGHT_SHOE_H2_FORECAST_");
                Has(row,b ? "Captured|Hold|PostFirst" : "Captured|Hold|Native");
                if (end=="unreadFirst") Has(row,"/comparison=FirstCallbackUnknown/");
                if (end is "load" or "unreadFirst") Check.Near(F(Get(row,"H2JoinedSignedNs")),5.72f,.00001f,"closed commensurate H2 load");
                else Has(row,"/H2JoinedSignedNs=NA");
                if (end=="laterCommon" && !b) Has(report,"/windowJoined-noJoin-unknown-laterWrite=0|0|0|1");
                if (end=="open") Has(report,"/windowJoined-noJoin-unknown-laterWrite=0|0|1|0");
                if (end=="zero") Has(report,"/windowJoined-noJoin-unknown-laterWrite=0|1|0|0");
            }
        }
    }
}
