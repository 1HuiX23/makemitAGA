using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;

namespace MakemitAGA.ActiveRagdollLab.Runtime
{
    // One receipt per stop. The render callback may deliver its large message after a
    // different run starts. Keep all timestamps on this receipt, never on the active run.
    internal sealed class PelvisStopTiming
    {
        private readonly Func<long> _clock;
        private readonly Action<string> _publish;
        private readonly long _frequency, _start;
        private readonly long? _firstNotice;
        private readonly int _run;
        private readonly bool _automatic;
        private long _capture, _restore, _bundle, _ready, _reports, _filesEnd, _fileTicks, _captureText;
        private long? _snapshotReady, _outputStart, _queued, _logStart, _logEnd, _noticeLoggerTicks;
        private bool _noticeLoggerReturned;
        private int _chars, _fileCalls, _fileErrors, _pathErrors;
        private bool _filesDone, _reportsReturned, _sent;
        private string _loggerResult;

        internal PelvisStopTiming(int run,bool automatic,long? notice,Action<string> publish,
            Func<long> clock=null,long frequency=0)
        {
            _run=run; _automatic=automatic; _firstNotice=notice; _publish=publish;
            _clock=clock??Stopwatch.GetTimestamp; _frequency=frequency>0 ? frequency : Stopwatch.Frequency;
            _start=Stamp();
        }

        internal void FirstWarning(long? ticks,bool returned)
        { _noticeLoggerTicks=ticks; _noticeLoggerReturned=returned; }
        internal long Stamp() => _clock();
        internal void CaptureStarts() => _capture=Stamp();
        internal void AddCaptureText(long from) => _captureText+=Stamp()-from;
        internal void RestoreStarts() => _restore=Stamp();
        internal void BundleStarts() => _bundle=Stamp();
        internal void SnapshotReady() => _snapshotReady=Stamp();
        internal void OutputStarts() => _outputStart=Stamp();
        internal void BundleReady(int chars) { _ready=Stamp(); _chars=chars; }
        internal void ReportsStart() => _reports=Stamp();
        internal void FileCall(long from,bool returned)
        {
            _fileTicks+=Stamp()-from; _fileCalls++;
            if (!returned) _fileErrors++;
        }
        internal void PathFailed() => _pathErrors++;
        internal void ReportsEnd(bool returned)
        {
            _filesEnd=Stamp(); _filesDone=true; _reportsReturned=returned; Publish();
        }
        internal void Queued() => _queued=Stamp();
        internal void LogStarts() => _logStart=Stamp();
        internal void LogEnds(string result) { _logEnd=Stamp(); _loggerResult=result; Publish(); }
        internal void OutputFailed()
        {
            if (!_logEnd.HasValue) LogEnds("SubmitFault");
        }
        private string Ms(long? value) => value.HasValue ?
            (1000d*value.Value/_frequency).ToString("0.###",CultureInfo.InvariantCulture) : "NA";

        private void Publish()
        {
            if (!_filesDone || !_logEnd.HasValue || _sent) return;
            _sent=true;
            try
            {
                _publish("[ARL][STOP_COST_V042080]/run="+_run+"/automatic="+_automatic+
                    "/firstNoticeToStopMs="+Ms(_start-_firstNotice)+"/firstWarningCallMs="+Ms(_noticeLoggerTicks)+
                    "/firstWarning="+(_noticeLoggerTicks.HasValue ? (_noticeLoggerReturned ? "Returned" : "Threw") : "Unobserved")+
                    "/stopSetupMs="+Ms(_capture-_start)+
                    "/quiesceCaptureMs="+Ms(_restore-_capture)+"/captureTextSubsetMs="+Ms(_captureText)+
                    "/restoreMs="+Ms(_bundle-_restore)+"/bundleBuildMs="+Ms(_snapshotReady.HasValue && _outputStart.HasValue ?
                        _snapshotReady.Value-_bundle+_ready-_outputStart.Value : _ready-_bundle)+
                    "/outputBuildSubsetMs="+Ms(_ready-_outputStart)+
                    "/reportsOtherMs="+Ms(_filesEnd-_reports-_fileTicks)+"/fileWriteMs="+Ms(_fileTicks)+
                    "/fileCalls-failed-pathFailed="+_fileCalls+"|"+_fileErrors+"|"+_pathErrors+
                    "/reportsReturned="+_reportsReturned+"/bundleChars="+_chars+
                    "/deferredWaitMs="+Ms(_logStart-_queued)+"/loggerCallMs="+Ms(_logEnd-_logStart)+
                    "/logger="+_loggerResult+"/stopToBothReturnsMs="+Ms(Math.Max(_logEnd.Value,_filesEnd)-_start)+
                    "/clock=STOPWATCH/scope=MAIN_THREAD_CALL_RETURNS");
            }
            catch { } // Diagnostic output never changes completed cleanup.
        }
    }

    internal sealed class DeferredStopOutput
    {
        private readonly Queue<(string Text,PelvisStopTiming Timing)> _pending=new();
        internal bool Pending => _pending.Count!=0;
        internal void Enqueue(string text,PelvisStopTiming timing=null)
        {
            _pending.Enqueue((text,timing)); timing?.Queued();
        }
        internal static void Write(string text,PelvisStopTiming timing,Action<string> log)
        {
            if (log==null) { timing?.LogEnds("Unavailable"); return; }
            timing?.LogStarts();
            try { log(text); }
            catch { timing?.LogEnds("Threw"); throw; }
            timing?.LogEnds("Returned");
        }
        internal void Flush(Action<string> log)
        {
            while (_pending.Count!=0)
            {
                var output=_pending.Dequeue();
                try { Write(output.Text,output.Timing,log); }
                catch { } // Continue to the next completed run if this listener failed.
            }
        }
    }
}
