using System;
using System.Collections.Generic;
using System.Linq;
using MakemitAGA.ActiveRagdollLab.Runtime;

namespace ARL.Contracts
{
    internal static class StopTimingContracts
    {
        internal static void Run()
        {
            Check.Run("208 stop phase units, text subset, file calls and enqueue delay are independently measured", Times);
            Check.Run("208 deferred FIFO survives another stop, unavailable/throwing logger and report path failures", Failures);
        }

        private static string Value(string line,string key) =>
            line.Split('/').Single(x=>x.StartsWith(key+"=",StringComparison.Ordinal))[(key.Length+1)..];

        private static void Times()
        {
            foreach (bool deferred in new[]{false,true})
            {
                long now=100;int receipts=0;string line=null;
                var timer=new PelvisStopTiming(5,deferred,90,s=>{receipts++;line=s;},()=>now,1000);
                timer.FirstWarning(3,true);
                now=102;timer.CaptureStarts();now=103;long start=timer.Stamp();now=107;timer.AddCaptureText(start);
                now=114;timer.RestoreStarts();now=120;timer.BundleStarts();now=123;timer.BundleReady(8675);
                var pending=new DeferredStopOutput();
                void Log(string _) => now+=10;
                if (deferred) pending.Enqueue("test",timer);
                else DeferredStopOutput.Write("test",timer,Log);
                Check.That(line==null,"one dependent operation still outstanding");
                timer.ReportsStart();now+=2;start=timer.Stamp();now+=8;timer.FileCall(start,true);now+=5;timer.ReportsEnd(true);
                if (deferred) {Check.That(line==null,"waiting for actual logger");now+=4;pending.Flush(Log);}
                timer.ReportsEnd(true);timer.OutputFailed();
                Check.That(receipts==1 && Value(line,"firstNoticeToStopMs")=="10" && Value(line,"firstWarningCallMs")=="3" && Value(line,"stopSetupMs")=="2" &&
                    Value(line,"quiesceCaptureMs")=="12" && Value(line,"captureTextSubsetMs")=="4" && Value(line,"restoreMs")=="6" &&
                    Value(line,"bundleBuildMs")=="3","capture subset and restore do not double count");
                Check.That(Value(line,"bundleChars")=="8675" && Value(line,"fileWriteMs")=="8" && Value(line,"reportsOtherMs")=="7" &&
                    Value(line,"loggerCallMs")=="10" && Value(line,"fileCalls-failed-pathFailed")=="1|0|0" &&
                    Value(line,"deferredWaitMs")==(deferred ? "19" : "NA") &&
                    Value(line,"stopToBothReturnsMs")==(deferred ? "52" : "48"),"file I/O, synchronous logger return and queue overlap");
            }
        }

        private static void Failures()
        {
            long now=0;var receipts=new List<string>();var order=new List<string>();var queue=new DeferredStopOutput();
            PelvisStopTiming Make(int id)
            {
                var t=new PelvisStopTiming(id,true,null,receipts.Add,()=>++now,1000);
                t.CaptureStarts();t.RestoreStarts();t.BundleStarts();t.BundleReady(4);
                return t;
            }
            var first=Make(8);var second=Make(9);queue.Enqueue("8",first);queue.Enqueue("ankle");queue.Enqueue("9",second);
            first.ReportsStart();first.PathFailed();first.FileCall(first.Stamp(),false);first.ReportsEnd(false);
            second.ReportsStart();second.ReportsEnd(true);
            queue.Flush(s=>{order.Add(s);if (s=="8") throw new InvalidOperationException();});
            queue.Flush(null);
            Check.That(string.Join(",",order)=="8,ankle,9" && !queue.Pending && receipts.Count==2,"all pending outputs attempted once");
            Check.That(Value(receipts[0],"logger")=="Threw" && Value(receipts[0],"reportsReturned")=="False" &&
                Value(receipts[0],"fileCalls-failed-pathFailed")=="1|1|1" && Value(receipts[1],"run")=="9","file and output failures remain separate");
            var missing=Make(10);missing.ReportsStart();missing.ReportsEnd(true);DeferredStopOutput.Write("none",missing,null);
            Check.That(Value(receipts[2],"logger")=="Unavailable" && Value(receipts[2],"loggerCallMs")=="NA" &&
                Value(receipts[2],"firstNoticeToStopMs")=="NA" && Value(receipts[2],"firstWarningCallMs")=="NA","no logger or native cause has no measured duration");
        }
    }
}
