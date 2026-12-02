function omx_comparison_selftest
% Small independent test for factor crossing and paired output integrity.
parent=tempname;mkdir(parent);
guard=onCleanup(@() rmdir(parent,'s')); %#ok<NASGU>
base=omx_predict_core('defaults');base.noiseMM=0;base.delay=.23;
o=struct('baseConfig',base,'speeds',[8 20],'horizons',[.4 .8], ...
    'modes',{{'steady'}},'seeds',[1 2],'includeExtras',false,'makePlots',false);
r=omx_run_comparison('pilot',parent,o);
assert(r.plan.cases==4 && r.plan.trials==8,'Speed x horizon crossing failed.');
assert(height(r.trialResults)==32 && height(r.speedTimeSummary)==16,'Unexpected output rows.');
assert(height(r.pairedDifferences)==8 && all(r.pairedDifferences.PairValid),'Paired rows missing.');
use=~strcmp(r.trialResults.Method,'M0 Last observation');
assert(max(r.trialResults.CenterError_mm(use))<1e-5,'Noiseless constant-speed accuracy failed.');
assert(numel(unique(r.trialResults.GlobalTrialID))==8,'Global trial IDs collided.');
assert(all(strcmp(r.speedTimeSummary.Mode,'steady')),'Motion modes were pooled.');
assert(exist(fullfile(r.outputDir,'speed_time_summary.csv'),'file')==2,'Missing main summary.');
% Incorrect assumed noise must change only the estimator, not the observations.
ca=omx_predict_core('defaults');cb=ca;
ca.assumedNoiseMM=.3;cb.assumedNoiseMM=4.8;
sa=omx_predict_core('init',ca);sb=omx_predict_core('init',cb);
while sa.t<2-1e-12
    sa=omx_predict_core('step',sa);sb=omx_predict_core('step',sb);
end
assert(isequal(sa.obs,sb.obs),'Assumed noise changed the synthetic observations.');
sa=omx_predict_core('arm',sa);sb=omx_predict_core('arm',sb);
assert(isequal(sa.forecast.theta(1:3),sb.forecast.theta(1:3)), ...
    'Assumed KF noise changed another method.');
assert(abs(sa.forecast.theta(4)-sb.forecast.theta(4))>1e-10, ...
    'Assumed-noise stress test did not affect KF.');
fprintf('PASS: speed x horizon crossing, independent sessions, paired differences and output files\n');
fprintf('All comparison self-tests passed.\n');
end
