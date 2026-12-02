function report=omx_run_comparison(preset,outputParent,overrides)
% OMX_RUN_COMPARISON Structured speed/time/method comparisons, base MATLAB.
% report = omx_run_comparison('pilot')
% report = omx_run_comparison('standard')
% Full preset grids and fixed reference conditions: omx_comparison_config.m
if nargin<1 || isempty(preset), preset='pilot'; end
if nargin<2 || isempty(outputParent)
    outputParent=fullfile(pwd,'omx_comparison_results');
end
if nargin<3, overrides=struct; end
o=omx_comparison_config(preset);
if ~isstruct(overrides) || ~isscalar(overrides)
    error('OMX:ComparisonOptions','Overrides must be a scalar struct.');
end
fields=fieldnames(overrides);
for k=1:numel(fields)
    if ~isfield(o,fields{k}) || strcmp(fields{k},'preset')
        error('OMX:ComparisonOptions','Unknown or protected option: %s',fields{k});
    end
    o.(fields{k})=overrides.(fields{k});
end
validatePlanOptions(o);
cases=buildCases(o);
% Validate all case configurations once before creating any experiment files.
for k=1:numel(cases), omx_predict_core('init',cases(k).cfg); end
if ~exist(outputParent,'dir')
    [ok,msg]=mkdir(outputParent);
    if ~ok, error('OMX:OutputFolder','%s',msg); end
end
[~,suffix]=fileparts(tempname(outputParent));
suffix=suffix(max(1,numel(suffix)-5):end);
outDir=fullfile(outputParent,[o.preset '_' datestr(now,'yyyymmdd_HHMMSS') '_' suffix]);
[ok,msg]=mkdir(outDir);
if ~ok, error('OMX:OutputFolder','%s',msg); end
plan=struct('cases',numel(cases),'repeatsPerCase',numel(o.seeds), ...
    'trials',numel(cases)*numel(o.seeds),'methodEvaluations',4*numel(cases)*numel(o.seeds));
manifest=caseManifest(cases);
save(fullfile(outDir,'comparison_plan.mat'),'o','cases','plan');
writetable(manifest,fullfile(outDir,'case_manifest.csv'));
fprintf('\nOMX structured comparison: %d cases x %d sessions = %d trials\n', ...
    plan.cases,plan.repeatsPerCase,plan.trials);
fprintf('Main question: speed x prediction horizon, separately by motion.\n');
fprintf('Output: %s\n',outDir);
allTrials=table();allSummary=table();
elapsedClock=tic;
for caseID=1:numel(cases)
    c=cases(caseID);
    caseOptions=struct('baseConfig',c.cfg,'speeds',c.cfg.speed, ...
        'noises',c.cfg.noiseMM,'delays',c.cfg.delay, ...
        'horizons',c.cfg.horizon,'dropouts',c.cfg.dropout, ...
        'modes',{{c.cfg.mode}},'seeds',o.seeds,'armTimes',c.armTime, ...
        'makePlots',false,'verbose',false,'checkpointEvery',10,'saveObservationLogs',false);
    fprintf('\nCase %d/%d: %s | %s | %s\n',caseID,numel(cases),c.family,c.cfg.mode,c.label);
    r=omx_run_batch('quick',fullfile(outDir,'cases'),caseOptions);
    t=r.trialResults;
    t.GlobalTrialID=(caseID-1)*numel(o.seeds)+t.TrialID;
    t.ConditionID(:)=caseID;
    t.Family=repmat({c.family},height(t),1);
    t.Level=repmat(c.level,height(t),1);
    t.LevelLabel=repmat({c.label},height(t),1);
    t.FrameRate_Hz=repmat(1/c.cfg.captureDt,height(t),1);
    t.ObservationDuration_s=repmat(c.armTime,height(t),1);
    t.AssumedNoise_mm=repmat(effectiveNoise(c.cfg),height(t),1);
    q=r.conditionSummary;
    q.ConditionID(:)=caseID;
    q.Family=repmat({c.family},height(q),1);
    q.Level=repmat(c.level,height(q),1);
    q.LevelLabel=repmat({c.label},height(q),1);
    q.FrameRate_Hz=repmat(1/c.cfg.captureDt,height(q),1);
    q.ObservationDuration_s=repmat(c.armTime,height(q),1);
    q.AssumedNoise_mm=repmat(effectiveNoise(c.cfg),height(q),1);
    if isempty(allTrials), allTrials=t; else, allTrials=[allTrials;t]; end %#ok<AGROW>
    if isempty(allSummary), allSummary=q; else, allSummary=[allSummary;q]; end %#ok<AGROW>
    manifest.OutputFolder{caseID}=r.outputDir;
    completedCases=caseID; %#ok<NASGU>
    nextFile=fullfile(outDir,'partial_next.mat');
    save(nextFile,'allTrials','allSummary','o','cases','plan','completedCases','manifest');
    [ok,msg]=movefile(nextFile,fullfile(outDir,'partial_results.mat'),'f');
    if ~ok, error('OMX:Checkpoint','%s',msg); end
end
speedTime=allSummary(strcmp(allSummary.Family,'SpeedTime'),:);
sensitivity=allSummary(~strcmp(allSummary.Family,'SpeedTime'),:);
paired=pairedDifferences(allTrials);
writetable(allTrials,fullfile(outDir,'all_trial_results.csv'));
writetable(allSummary,fullfile(outDir,'all_condition_summary.csv'));
writetable(speedTime,fullfile(outDir,'speed_time_summary.csv'));
if ~isempty(sensitivity)
    writetable(sensitivity,fullfile(outDir,'sensitivity_summary.csv'));
end
writetable(paired,fullfile(outDir,'paired_M3_minus_M1.csv'));
writetable(manifest,fullfile(outDir,'case_manifest.csv'));
save(fullfile(outDir,'comparison_results.mat'),'allTrials','allSummary', ...
    'speedTime','sensitivity','paired','manifest','o','cases','plan');
plotErrors={};
if o.makePlots
    plotErrors=makeComparisonFigures(allSummary,o,outDir);
end
writeNotes(outDir,o,plan,toc(elapsedClock),plotErrors);
report=struct('outputDir',outDir,'plan',plan,'trialResults',allTrials, ...
    'summary',allSummary,'speedTimeSummary',speedTime,'sensitivitySummary',sensitivity, ...
    'pairedDifferences',paired,'manifest',manifest,'plotErrors',{plotErrors});
fprintf('\nCOMPARISON FINISHED: %s\n',outDir);
fprintf('%d trials / %d method rows. Elapsed %.1f seconds.\n', ...
    plan.trials,height(allTrials),toc(elapsedClock));
if ~isempty(plotErrors), warning('OMX:ComparisonPlots','Some plots failed. See COMPARISON_INFO.txt.'); end
end

function validatePlanOptions(o)
numericFields={'speeds','horizons','seeds','noiseLevels','delayLevels', ...
    'dropoutLevels','frameRates','observationDurations','assumedNoiseLevels'};
for k=1:numel(numericFields)
    v=o.(numericFields{k});
    validateattributes(v,{'numeric'},{'vector','real','finite','nonempty'});
    if numel(unique(v))~=numel(v)
        error('OMX:DuplicateLevel','Duplicate values in %s.',numericFields{k});
    end
end
validateattributes(o.armTime,{'numeric'},{'scalar','finite','positive'});
validateattributes(o.referenceSpeed,{'numeric'},{'scalar','finite','positive'});
validateattributes(o.referenceHorizon,{'numeric'},{'scalar','finite','positive'});
validateattributes(o.includeExtras,{'logical'},{'scalar'});
validateattributes(o.makePlots,{'logical'},{'scalar'});
if any(o.frameRates<=0) || any(o.observationDurations<=0)
    error('OMX:ComparisonOptions','Frame rates and observation durations must be positive.');
end
if ~iscell(o.modes) || isempty(o.modes) || ~all(ismember(o.modes,{'steady','varying'}))
    error('OMX:ComparisonOptions','Modes must contain steady and/or varying.');
end
if numel(unique(o.modes))~=numel(o.modes)
    error('OMX:ComparisonOptions','Duplicate motion modes.');
end
if numel(unique(o.seeds))~=numel(o.seeds) || any(o.seeds<0 | o.seeds>2^32-1 | mod(o.seeds,1)~=0)
    error('OMX:ComparisonOptions','Seeds must be distinct nonnegative integers.');
end
end

function cases=buildCases(o)
cases=struct('family',{},'level',{},'label',{},'cfg',{},'armTime',{});
for m=1:numel(o.modes)
    for speed=o.speeds(:).'
        for horizon=o.horizons(:).'
            c=o.baseConfig;c.mode=o.modes{m};c.speed=speed;c.horizon=horizon;
            append('SpeedTime',NaN,sprintf('v=%g T=%g',speed,horizon),c,o.armTime);
        end
    end
end
if o.includeExtras
    for m=1:numel(o.modes)
        reference=o.baseConfig;reference.mode=o.modes{m};
        reference.speed=o.referenceSpeed;reference.horizon=o.referenceHorizon;
        for value=o.noiseLevels(:).'
            c=reference;c.noiseMM=value;
            append('Noise',value,sprintf('%g mm',value),c,o.armTime);
        end
        for value=o.delayLevels(:).'
            c=reference;c.delay=value;
            append('Delay',value,sprintf('%g s',value),c,o.armTime);
        end
        for value=o.dropoutLevels(:).'
            c=reference;c.dropout=value;
            append('Dropout',value,sprintf('%g percent',100*value),c,o.armTime);
        end
        for value=o.frameRates(:).'
            c=reference;c.captureDt=1/value;
            append('FrameRate',value,sprintf('%g Hz',value),c,o.armTime);
        end
        for value=o.observationDurations(:).'
            c=reference;
            append('ObservationDuration',value,sprintf('%g s',value),c,value);
        end
        for value=o.assumedNoiseLevels(:).'
            c=reference;c.assumedNoiseMM=value;
            append('AssumedNoise',value,sprintf('assumed %g mm',value),c,o.armTime);
        end
    end
end
    function append(family,level,label,cfg,armTime)
        % A shorter duration is a deliberate experiment, not a UI warmup wait.
        cfg.warmup=min(cfg.warmup,armTime);
        cases(end+1)=struct('family',family,'level',level,'label',label, ...
            'cfg',cfg,'armTime',armTime);
    end
end

function t=caseManifest(cases)
rows=cell(numel(cases),13);
for k=1:numel(cases)
    c=cases(k);
    rows(k,:)={k,c.family,c.label,c.cfg.mode,c.cfg.speed,c.cfg.horizon, ...
        c.cfg.noiseMM,c.cfg.delay,c.cfg.dropout,1/c.cfg.captureDt,c.armTime,effectiveNoise(c.cfg),''};
end
t=cell2table(rows,'VariableNames',{'CaseID','Family','LevelLabel','Mode','Speed_mm_s', ...
    'Horizon_s','Noise_mm','Delay_s','DropoutFraction','FrameRate_Hz', ...
    'ObservationDuration_s','AssumedNoise_mm','OutputFolder'});
for k=[2 3 4 13], t.(t.Properties.VariableNames{k})=rows(:,k); end
end

function t=pairedDifferences(raw)
rows=cell(0,11);
ids=unique(raw.GlobalTrialID);
for id=ids(:).'
    trial=raw(raw.GlobalTrialID==id,:);
    a=trial(strcmp(trial.Method,'M1 Linear regression'),:);
    b=trial(strcmp(trial.Method,'M3 Kalman'),:);
    if isempty(a) || isempty(b), continue; end
    valid=strcmp(a.Status{1},'completed') && strcmp(b.Status{1},'completed');
    delta=NaN;
    if valid, delta=b.CenterError_mm(1)-a.CenterError_mm(1); end
    rows(end+1,:)={id,a.ConditionID(1),a.Seed(1),a.Family{1},a.Mode{1}, ...
        a.Speed_mm_s(1),a.Horizon_s(1),a.CenterError_mm(1), ...
        b.CenterError_mm(1),delta,valid}; %#ok<AGROW>
end
t=cell2table(rows,'VariableNames',{'GlobalTrialID','CaseID','Seed','Family','Mode', ...
    'Speed_mm_s','Horizon_s','M1_Error_mm','M3_Error_mm','M3_minus_M1_mm','PairValid'});
if ~isempty(rows),t.Family=rows(:,4);t.Mode=rows(:,5);end
end

function errors=makeComparisonFigures(summary,o,folder)
names={'M0 Last observation','M1 Linear regression','M2 Alpha-beta','M3 Kalman'};
colors=[.48 .50 .54; .10 .40 .85; .05 .60 .40; .87 .20 .22];
errors={};
main=summary(strcmp(summary.Family,'SpeedTime'),:);
for m=1:numel(o.modes)
    mode=o.modes{m};
    block=main(strcmp(main.Mode,mode),:);
    try
        groupedLines(block,o.horizons,o.speeds,'speed',names,colors, ...
            fullfile(folder,['speed_by_horizon_' mode]));
        groupedLines(block,o.speeds,o.horizons,'time',names,colors, ...
            fullfile(folder,['horizon_by_speed_' mode]));
        heatmaps(block,o,names,fullfile(folder,['speed_time_map_' mode]));
    catch err
        errors{end+1}=[mode ': ' err.message]; %#ok<AGROW>
    end
end
for method=1:4
    try
        perMethod(main,o,names{method},method,fullfile(folder,sprintf('method_M%d',method-1)));
    catch err
        errors{end+1}=[names{method} ': ' err.message]; %#ok<AGROW>
    end
end
families={'Noise','Delay','Dropout','FrameRate','ObservationDuration','AssumedNoise'};
for k=1:numel(families)
    block=summary(strcmp(summary.Family,families{k}),:);
    if isempty(block),continue;end
    try
        sensitivityFigure(block,o,names,colors, ...
            fullfile(folder,['sensitivity_' families{k}]));
    catch err
        errors{end+1}=[families{k} ': ' err.message]; %#ok<AGROW>
    end
end
end

function groupedLines(t,facets,xvalues,kind,names,colors,path)
fig=figure('Visible','off','Color','white','Position',[50 50 1300 760]);
guard=onCleanup(@() close(fig)); %#ok<NASGU>
n=numel(facets);cols=min(3,n);rows=ceil(n/cols);
for p=1:n
    ax=subplot(rows,cols,p,'Parent',fig);hold(ax,'on');
    if strcmp(kind,'speed')
        subset=t(t.Horizon_s==facets(p),:);xfield='Speed_mm_s';
        text=sprintf('%s | horizon = %g s',subset.Mode{1},facets(p));
        xname='Nominal speed (mm/s)';
    else
        subset=t(t.Speed_mm_s==facets(p),:);xfield='Horizon_s';
        text=sprintf('%s | speed = %g mm/s',subset.Mode{1},facets(p));
        xname='Prediction horizon (s)';
    end
    for method=1:4
        y=valuesAt(subset,names{method},xfield,xvalues,'RMSE_mm');
        plot(ax,xvalues,y,'-o','Color',colors(method,:),'LineWidth',1.5);
    end
    xlabel(ax,xname);ylabel(ax,'Position RMSE (mm)');title(ax,text,'Interpreter','none');
    validErrors=subset.RMSE_mm(isfinite(subset.RMSE_mm));
    upper=1;
    if ~isempty(validErrors), upper=max(1,1.1*max(validErrors)); end
    grid(ax,'on');ylim(ax,[0 upper]);
    legend(ax,names,'Location','best','FontSize',7,'Interpreter','none');
end
saveFigure(fig,path);
end

function heatmaps(t,o,names,path)
fig=figure('Visible','off','Color','white','Position',[50 50 1250 850]);
guard=onCleanup(@() close(fig)); %#ok<NASGU>
for method=1:4
    ax=subplot(2,2,method,'Parent',fig);
    z=NaN(numel(o.speeds),numel(o.horizons));
    for i=1:numel(o.speeds)
        for j=1:numel(o.horizons)
            use=strcmp(t.Method,names{method}) & t.Speed_mm_s==o.speeds(i) ...
                & t.Horizon_s==o.horizons(j);
            z(i,j)=t.RMSE_mm(use);
        end
    end
    imagesc(ax,1:numel(o.horizons),1:numel(o.speeds),z);
    set(ax,'YDir','normal','XTick',1:numel(o.horizons), ...
        'XTickLabel',arrayfun(@num2str,o.horizons,'UniformOutput',false), ...
        'YTick',1:numel(o.speeds),'YTickLabel',arrayfun(@num2str,o.speeds,'UniformOutput',false));
    xlabel(ax,'Prediction horizon (s)');ylabel(ax,'Nominal speed (mm/s)');
    title(ax,[names{method} ' | own color scale'],'Interpreter','none');
    cb=colorbar(ax);ylabel(cb,'Position RMSE (mm)');
    for i=1:size(z,1)
        for j=1:size(z,2)
            text(ax,j,i,sprintf('%.2f',z(i,j)),'HorizontalAlignment','center', ...
                'Color','black','BackgroundColor','white','FontSize',8);
        end
    end
end
saveFigure(fig,path);
end

function perMethod(t,o,name,method,path)
fig=figure('Visible','off','Color','white','Position',[50 50 1200 520]);
guard=onCleanup(@() close(fig)); %#ok<NASGU>
palette=lines(numel(o.horizons));
for m=1:numel(o.modes)
    ax=subplot(1,numel(o.modes),m,'Parent',fig);hold(ax,'on');
    for k=1:numel(o.horizons)
        use=strcmp(t.Mode,o.modes{m}) & t.Horizon_s==o.horizons(k);
        y=valuesAt(t(use,:),name,'Speed_mm_s',o.speeds,'RMSE_mm');
        plot(ax,o.speeds,y,'-o','Color',palette(k,:),'LineWidth',1.5, ...
            'DisplayName',sprintf('T = %g s',o.horizons(k)));
    end
    title(ax,sprintf('M%d | %s',method-1,o.modes{m}),'Interpreter','none');
    xlabel(ax,'Nominal speed (mm/s)');ylabel(ax,'Position RMSE (mm)');
    grid(ax,'on');legend(ax,'show','Location','best');
end
saveFigure(fig,path);
end

function sensitivityFigure(t,o,names,colors,path)
fig=figure('Visible','off','Color','white','Position',[50 50 1200 760]);
guard=onCleanup(@() close(fig)); %#ok<NASGU>
levels=sort(unique(t.Level));
for m=1:numel(o.modes)
    subset=t(strcmp(t.Mode,o.modes{m}),:);
    for row=1:2
        ax=subplot(2,numel(o.modes),(row-1)*numel(o.modes)+m,'Parent',fig);hold(ax,'on');
        for method=1:4
            if row==1
                y=valuesAt(subset,names{method},'Level',levels,'RMSE_mm');
            else
                attempted=valuesAt(subset,names{method},'Level',levels,'Attempted');
                completed=valuesAt(subset,names{method},'Level',levels,'Completed');
                y=100*completed./attempted;
            end
            plot(ax,levels,y,'-o','Color',colors(method,:),'LineWidth',1.5);
        end
        switch t.Family{1}
            case 'Noise',xname='Observation noise equivalent (mm)';
            case 'Delay',xname='Observation delay (s)';
            case 'Dropout',xname='Missing observation fraction (0 to 1)';
            case 'FrameRate',xname='Observation rate (Hz)';
            case 'AssumedNoise',xname='Noise standard deviation assumed by KF (mm)';
            otherwise,xname='Time before forecasting (s)';
        end
        xlabel(ax,xname,'Interpreter','none');
        title(ax,o.modes{m},'Interpreter','none');grid(ax,'on');
        if row==1,ylabel(ax,'Position RMSE (mm)');else,ylabel(ax,'Forecast completion (%)');ylim(ax,[0 105]);end
        legend(ax,names,'Location','best','FontSize',7,'Interpreter','none');
    end
end
saveFigure(fig,path);
end

function y=valuesAt(t,method,field,xvalues,metric)
y=NaN(size(xvalues));
for k=1:numel(xvalues)
    use=strcmp(t.Method,method) & t.(field)==xvalues(k);
    if sum(use)~=1
        error('OMX:PlotGrouping','Expected one condition per method and level.');
    end
    y(k)=t.(metric)(use);
end
end

function saveFigure(fig,path)
savefig(fig,[path '.fig']);print(fig,[path '.png'],'-dpng','-r140');
end

function value=effectiveNoise(cfg)
value=cfg.noiseMM;
if isfield(cfg,'assumedNoiseMM') && ~isnan(cfg.assumedNoiseMM)
    value=cfg.assumedNoiseMM;
end
end

function writeNotes(folder,o,plan,elapsed,plotErrors)
fid=fopen(fullfile(folder,'COMPARISON_INFO.txt'),'w','n','UTF-8');
if fid<0,warning('OMX:Notes','Could not write comparison notes.');return;end
guard=onCleanup(@() fclose(fid)); %#ok<NASGU>
fprintf(fid,'Cases: %d\nSessions: %d\nMethod evaluations: %d\nElapsed seconds: %.2f\n', ...
    plan.cases,plan.trials,plan.methodEvaluations,elapsed);
fprintf(fid,'Reference speed: %g mm/s; horizon: %g s.\n',o.referenceSpeed,o.referenceHorizon);
fprintf(fid,['Motion modes are NEVER pooled in the root plots. The main grid crosses\n' ...
    'speed and horizon. Extra scans change one factor with other settings fixed.\n' ...
    'ObservationDuration changes the start of forecasting as well as warmup data;\n' ...
    'in varying motion it also changes motion phase. It is not a pure data-volume effect.\n' ...
    'Known geometry and synthetic noise R are still assumptions. Filters use fixed\n' ...
    'parameters, including across frame rates. This is not a tuned optimum comparison.\n' ...
    'Heatmap colors are scaled independently by method. Compare printed numeric RMSE.\n' ...
    'M3_minus_M1_mm < 0 means Kalman had less error in that paired trial.\n' ...
    'No confidence intervals or significance test is performed. No contact physics.\n']);
for k=1:numel(plotErrors),fprintf(fid,'PLOT ERROR: %s\n',plotErrors{k});end
end
