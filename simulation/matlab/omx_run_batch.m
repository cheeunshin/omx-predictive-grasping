function report = omx_run_batch(preset, outputParent, overrides)
% OMX_RUN_BATCH Run deterministic, independent turntable prediction trials.
%   report = omx_run_batch('quick')
%   report = omx_run_batch('full')
%   report = omx_run_batch('quick', outputFolder, overridesStruct)
% Base MATLAB only; no timer, UI or hardware connection. Times are simulated.
if nargin<1 || isempty(preset), preset='quick'; end
if nargin<2 || isempty(outputParent)
    outputParent=fullfile(pwd,'omx_batch_results');
end
if nargin<3, overrides=struct; end
opts=omx_batch_config(preset);
if ~isstruct(overrides) || ~isscalar(overrides)
    error('OMX:Options','Overrides must be a scalar struct.');
end
keys=fieldnames(overrides);
for k=1:numel(keys)
    if ~isfield(opts,keys{k}) || strcmp(keys{k},'preset')
        error('OMX:Options','Unknown or protected option: %s',keys{k});
    end
    opts.(keys{k})=overrides.(keys{k});
end
validateOptions(opts);
if ~exist(outputParent,'dir')
    [ok,msg]=mkdir(outputParent);
    if ~ok, error('OMX:OutputFolder','%s',msg); end
end
[~,suffix]=fileparts(tempname(outputParent));
suffix=suffix(max(1,numel(suffix)-5):end);
outDir=fullfile(outputParent,[opts.preset '_' datestr(now,'yyyymmdd_HHMMSS') '_' suffix]);
[ok,msg]=mkdir(outDir);
if ~ok, error('OMX:OutputFolder','%s',msg); end
if opts.saveObservationLogs, mkdir(fullfile(outDir,'observations')); end
methodNames={'M0 Last observation','M1 Linear regression','M2 Alpha-beta','M3 Kalman'};
colors=[.48 .50 .54; .10 .40 .85; .05 .60 .40; .87 .20 .22];
[a,b,c,d,e,f]=ndgrid(1:numel(opts.speeds),1:numel(opts.noises), ...
    1:numel(opts.delays),1:numel(opts.horizons), ...
    1:numel(opts.dropouts),1:numel(opts.modes));
gridIndex=[a(:) b(:) c(:) d(:) e(:) f(:)];
nConditions=size(gridIndex,1);
nTrials=nConditions*numel(opts.seeds);
plan=struct('conditions',nConditions,'trials',nTrials,'methodEvaluations',4*nTrials);
schema={'TrialID','ConditionID','Repeat','Seed','Method','Mode', ...
    'Speed_mm_s','Noise_mm','Delay_s','Horizon_s','DropoutFraction', ...
    'RequestedArmTime_s','ArmTime_s','TargetTime_s','ObservationAge_s', ...
    'EffectiveHorizon_s','PredX_mm','PredY_mm','ActualX_mm','ActualY_mm', ...
    'CenterError_mm','OrbitAngleError_deg','Status','ErrorID','Message'};
rows=cell(4*nTrials,numel(schema));
nRows=0;
completedTrials=0;
save(fullfile(outDir,'settings.mat'),'opts','plan','schema','gridIndex');
started=tic;
if opts.verbose
fprintf('\nOMX automated experiment: %s\n',opts.preset);
fprintf('%d conditions x %d seeds = %d trials (%d forecasts)\n', ...
    nConditions,numel(opts.seeds),nTrials,4*nTrials);
fprintf('Output: %s\nCtrl+C stops the run; a checkpoint is saved every %d trials.\n', ...
    outDir,opts.checkpointEvery);
end

for conditionID=1:nConditions
    idx=gridIndex(conditionID,:);
    for repeat=1:numel(opts.seeds)
        trialID=completedTrials+1;
        cfg=opts.baseConfig;
        cfg.speed=opts.speeds(idx(1)); cfg.noiseMM=opts.noises(idx(2));
        cfg.delay=opts.delays(idx(3)); cfg.horizon=opts.horizons(idx(4));
        cfg.dropout=opts.dropouts(idx(5)); cfg.mode=opts.modes{idx(6)};
        cfg.seed=opts.seeds(repeat);
        requestedTime=opts.armTimes(mod(repeat-1,numel(opts.armTimes))+1);
        status='completed'; errorID=''; message=''; state=[];
        try
            % Fresh state and independent stream for EVERY trial. Four methods
            % share that trial's exact same delivered observations.
            state=omx_predict_core('init',cfg);
            state=advanceTo(state,requestedTime);
            state=omx_predict_core('arm',state);
            locked=state.forecast;
            while ~state.frozen
                state=omx_predict_core('step',state);
            end
            if ~isequaln(locked,state.forecast)
                error('OMX:ForecastChanged','Locked forecast changed during execution.');
            end
            numbers=[state.forecast.xy(:);state.result.errorMM(:)];
            if ~all(isfinite(numbers))
                error('OMX:NonFinite','Non-finite predicted position or error.');
            end
        catch exception
            errorID=exception.identifier;
            message=exception.message;
            if any(strcmp(errorID,{'OMX:Warmup','OMX:Stale'}))
                status='not_ready';
            else
                status='error';
            end
        end
        for method=1:4
            nRows=nRows+1;
            numeric=NaN(1,10);
            if strcmp(status,'completed')
                pred=state.forecast; actual=state.result.actual;
                numeric=[pred.armTime,pred.targetTime,pred.armTime-pred.lastCapture, ...
                    pred.effectiveHorizon,pred.xy(method,:),actual.xy, ...
                    state.result.errorMM(method),state.result.angleErrorDeg(method)];
            end
            rows(nRows,:)=[{trialID,conditionID,repeat,cfg.seed,methodNames{method},cfg.mode, ...
                cfg.speed,cfg.noiseMM,cfg.delay,cfg.horizon,cfg.dropout,requestedTime}, ...
                num2cell(numeric),{status,errorID,message}];
        end
        completedTrials=completedTrials+1;
        if opts.saveObservationLogs && ~isempty(state)
            observations=state.obs; %#ok<NASGU>
            save(fullfile(outDir,'observations',sprintf('trial_%05d.mat',trialID)), ...
                'observations','cfg','requestedTime','status');
        end
        if mod(completedTrials,opts.checkpointEvery)==0 || completedTrials==nTrials || strcmp(status,'error')
            completedRows=rows(1:nRows,:);
            writeCheckpoint(outDir,completedRows,schema,opts,plan,completedTrials,gridIndex);
            if opts.verbose
                fprintf('%4d / %4d trials | %.1f elapsed seconds | last: %s\n', ...
                    completedTrials,nTrials,toc(started),status);
            end
        end
        if strcmp(status,'error')
            % Do not silently run thousands of broken trials.
            error('OMX:BatchStopped', ...
                'Trial %d failed (%s): %s\nCheckpoint: %s', ...
                trialID,errorID,message,fullfile(outDir,'checkpoint.mat'));
        end
    end
end

trialResults=cell2table(rows(1:nRows,:),'VariableNames',schema);
% Preserve text as cell columns even when every trial has the same status.
for col=[5 6 23 24 25]
    trialResults.(schema{col})=rows(1:nRows,col);
end
conditionSummary=makeSummary(trialResults,nConditions,methodNames);
overallSummary=makeOverall(trialResults,methodNames);
writetable(trialResults,fullfile(outDir,'trial_results.csv'));
writetable(conditionSummary,fullfile(outDir,'condition_summary.csv'));
writetable(overallSummary,fullfile(outDir,'overall_summary.csv'));
save(fullfile(outDir,'results.mat'),'trialResults','conditionSummary', ...
    'overallSummary','opts','plan');
plotMessage='not requested';
if opts.makePlots
    try
        plotResults(trialResults,overallSummary,methodNames,colors,outDir);
        plotMessage='saved summary.png and summary.fig';
    catch exception
        plotMessage=['Plot failed; numeric results are intact: ' exception.message];
        warning('OMX:BatchPlot','%s',plotMessage);
    end
end
writeRunNotes(outDir,opts,plan,toc(started),plotMessage);
report=struct('outputDir',outDir,'plan',plan,'trialResults',trialResults, ...
    'conditionSummary',conditionSummary,'overallSummary',overallSummary);
if opts.verbose
    fprintf('\nFinished. Results: %s\n',outDir);
    disp(overallSummary);
end
end

function s=advanceTo(s,deadline)
nominal=s.cfg.dt;
while s.t<deadline-1e-12
    s.cfg.dt=min(nominal,deadline-s.t);
    s=omx_predict_core('step',s);
end
s.cfg.dt=nominal;
end

function validateOptions(o)
fields={'speeds','noises','delays','horizons','dropouts','seeds','armTimes'};
for k=1:numel(fields)
    validateattributes(o.(fields{k}),{'numeric'},{'vector','real','finite','nonempty'});
end
if numel(unique(o.seeds))~=numel(o.seeds)
    error('OMX:Seeds','Use distinct seeds across repeats.');
end
if any(o.armTimes<o.baseConfig.warmup)
    error('OMX:ArmTime','Arm times must be at least baseConfig.warmup.');
end
if any(o.armTimes<=0) || any(o.seeds<0 | o.seeds>2^32-1 | o.seeds~=floor(o.seeds))
    error('OMX:Options','Invalid arm time or random seed.');
end
if ~iscell(o.modes) || isempty(o.modes) || ~all(ismember(o.modes,{'steady','varying'}))
    error('OMX:Options','Modes must be a cell array of steady/varying names.');
end
validateattributes(o.checkpointEvery,{'numeric'},{'scalar','integer','positive'});
validateattributes(o.makePlots,{'logical'},{'scalar'});
validateattributes(o.verbose,{'logical'},{'scalar'});
validateattributes(o.saveObservationLogs,{'logical'},{'scalar'});
% Validate all physical parameter combinations before starting file output.
for v=o.speeds(:).'
 for n=o.noises(:).'
  for d=o.delays(:).'
   for h=o.horizons(:).'
    for p=o.dropouts(:).'
     c=o.baseConfig;c.speed=v;c.noiseMM=n;c.delay=d;c.horizon=h;c.dropout=p;
     omx_predict_core('init',c);
    end
   end
  end
 end
end
end

function summary=makeSummary(t,nConditions,names)
rows=cell(4*nConditions,16); row=0;
for condition=1:nConditions
    for method=1:4
        row=row+1;
        use=t.ConditionID==condition & strcmp(t.Method,names{method});
        block=t(use,:);
        valid=strcmp(block.Status,'completed');
        errors=block.CenterError_mm(valid);
        [average,rmse,med,p95,worst]=metrics(errors);
        rows(row,:)={condition,names{method},block.Mode{1},block.Speed_mm_s(1), ...
            block.Noise_mm(1),block.Delay_s(1),block.Horizon_s(1), ...
            block.DropoutFraction(1),height(block),sum(valid),sum(~valid), ...
            average,rmse,med,p95,worst};
    end
end
summary=cell2table(rows,'VariableNames',{'ConditionID','Method','Mode', ...
    'Speed_mm_s','Noise_mm','Delay_s','Horizon_s','DropoutFraction', ...
    'Attempted','Completed','NotCompleted','Mean_mm','RMSE_mm', ...
    'Median_mm','P95_mm','Max_mm'});
summary.Method=rows(:,2);summary.Mode=rows(:,3);
end

function summary=makeOverall(t,names)
rows=cell(4,9);
for method=1:4
    use=strcmp(t.Method,names{method});
    valid=use & strcmp(t.Status,'completed');
    [average,rmse,med,p95,worst]=metrics(t.CenterError_mm(valid));
    rows(method,:)={names{method},sum(use),sum(valid),sum(use & ~valid), ...
        average,rmse,med,p95,worst};
end
summary=cell2table(rows,'VariableNames',{'Method','Attempted','Completed', ...
    'NotCompleted','Mean_mm','RMSE_mm','Median_mm','P95_mm','Max_mm'});
summary.Method=rows(:,1);
end

function writeCheckpoint(folder,completedRows,schema,opts,plan,completedTrials,gridIndex)
nextPath=fullfile(folder,'checkpoint_next.mat');
save(nextPath,'completedRows','schema','opts','plan','completedTrials','gridIndex');
[ok,msg]=movefile(nextPath,fullfile(folder,'checkpoint.mat'),'f');
if ~ok, error('OMX:Checkpoint','Could not update checkpoint: %s',msg); end
end

function [average,rmse,med,p95,worst]=metrics(x)
if isempty(x)
    average=NaN;rmse=NaN;med=NaN;p95=NaN;worst=NaN;
    return
end
x=sort(x(:));
average=mean(x);rmse=sqrt(mean(x.^2));med=median(x);worst=max(x);
% Linear interpolation percentile, no Statistics and Machine Learning Toolbox.
position=1+0.95*(numel(x)-1);
lo=floor(position);hi=ceil(position);
p95=x(lo)+(position-lo)*(x(hi)-x(lo));
end

function plotResults(t,summary,names,colors,outDir)
fig=figure('Visible','off','Color','white','Position',[100 100 1200 800]);
guard=onCleanup(@() close(fig)); %#ok<NASGU>
ax=subplot(2,2,1,'Parent',fig);
b=bar(ax,summary.RMSE_mm,'FaceColor','flat');b.CData=colors;
set(ax,'XTick',1:4,'XTickLabel',{'M0','M1','M2','M3'});
ylabel(ax,'Position RMSE (mm)');title(ax,'All completed trials pooled');grid(ax,'on');
fields={'Speed_mm_s','Delay_s','Noise_mm'};
titles={'Error vs speed (other factors pooled)', ...
    'Error vs delay (other factors pooled)','Error vs noise (other factors pooled)'};
xlabels={'Nominal speed (mm/s)','Observation delay (s)','Noise equivalent (mm)'};
for panel=1:3
    ax=subplot(2,2,panel+1,'Parent',fig);hold(ax,'on');
    values=unique(t.(fields{panel}));
    for method=1:4
        y=NaN(size(values));
        for k=1:numel(values)
            use=t.(fields{panel})==values(k) & strcmp(t.Method,names{method}) ...
                & strcmp(t.Status,'completed');
            if any(use), y(k)=sqrt(mean(t.CenterError_mm(use).^2)); end
        end
        plot(ax,values,y,'-o','Color',colors(method,:),'LineWidth',1.5);
    end
    xlabel(ax,xlabels{panel});ylabel(ax,'Position RMSE (mm)');
    title(ax,titles{panel});grid(ax,'on');
    legend(ax,names,'Location','best','Interpreter','none','FontSize',8);
end
savefig(fig,fullfile(outDir,'summary.fig'));
print(fig,fullfile(outDir,'summary.png'),'-dpng','-r150');
end

function writeRunNotes(folder,o,plan,elapsed,plotMessage)
fid=fopen(fullfile(folder,'RUN_INFO.txt'),'w','n','UTF-8');
if fid<0, warning('OMX:Notes','Could not write RUN_INFO.txt.'); return; end
guard=onCleanup(@() fclose(fid)); %#ok<NASGU>
fprintf(fid,'OMX automated prediction experiment\n');
fprintf(fid,'Preset: %s\nConditions: %d\nTrials: %d\nMethod evaluations: %d\n', ...
    o.preset,plan.conditions,plan.trials,plan.methodEvaluations);
fprintf(fid,'Wall-clock runtime: %.3f seconds\nPlots: %s\n',elapsed,plotMessage);
fprintf(fid,['Each trial resets environment and estimator states. The four methods\n' ...
    'use identical delivered observations within each trial. Different conditions\n' ...
    'reuse seed numbers intentionally (common random numbers). Arm times cycle\n' ...
    'through the preselected list; they are not selected from performance.\n' ...
    'The results measure synthetic future-position error, NOT physical grasp success.\n' ...
    'R uses the known configured synthetic measurement noise; this is an assumption.\n' ...
    'Parameters are fixed, not optimized on the evaluation data.\n' ...
    'Global/pooled plots do not establish a universal best method. Inspect per-condition CSV.\n']);
end
