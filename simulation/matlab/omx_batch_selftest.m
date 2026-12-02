function omx_batch_selftest
% Checks actual execution, file outputs and statistical aggregation in MATLAB.
% Temporary artifacts are intentionally removed after this small test.
omx_selftest;
parent=tempname;
mkdir(parent);
guard=onCleanup(@() rmdir(parent,'s')); %#ok<NASGU>
o=struct('speeds',[8 20],'noises',0,'delays',.23,'horizons',.817, ...
    'dropouts',0,'modes',{{'steady'}},'seeds',[1 2], ...
    'armTimes',2,'makePlots',false,'checkpointEvery',1);
r=omx_run_batch('quick',parent,o);
t=r.trialResults;
assert(r.plan.trials==4 && height(t)==16,'Unexpected trial count.');
assert(all(strcmp(t.Status,'completed')),'Unexpected incomplete trial.');
predictive=~strcmp(t.Method,'M0 Last observation');
assert(max(t.CenterError_mm(predictive))<1e-5,'Noiseless prediction is not exact.');
assert(all(abs((t.TargetTime_s-t.ArmTime_s)-.817)<1e-10),'Wrong forecast horizon.');
assert(all(t.ObservationAge_s>=.23-1e-10),'Observation latency was ignored.');
assert(all(r.conditionSummary.Attempted==2),'Wrong per-condition sample count.');
for k=1:4
    use=strcmp(t.Method,r.overallSummary.Method{k});
    expected=sqrt(mean(t.CenterError_mm(use).^2));
    assert(abs(expected-r.overallSummary.RMSE_mm(k))<1e-10,'Wrong aggregate RMSE.');
end
required={'trial_results.csv','condition_summary.csv','overall_summary.csv', ...
    'settings.mat','checkpoint.mat','results.mat','RUN_INFO.txt'};
for k=1:numel(required)
    assert(exist(fullfile(r.outputDir,required{k}),'file')==2,'Missing output file.');
end
% A fixed, too-long delay gives no observations at the requested arm time.
% Such opportunities must be recorded, not silently dropped or retried.
o.speeds=8;o.seeds=1;o.delays=2;o.armTimes=1.5;
r=omx_run_batch('quick',parent,o);
assert(all(strcmp(r.trialResults.Status,'not_ready')),'Missing-data trials were hidden.');
assert(all(r.overallSummary.Completed==0),'Failed trials counted as completed.');
assert(all(isnan(r.overallSummary.RMSE_mm)),'Empty results should have NaN metrics.');
fprintf('PASS: automated trials, outputs, RMSE, timing and incomplete-trial accounting\n');
fprintf('All batch self-tests passed.\n');
end
