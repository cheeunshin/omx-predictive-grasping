function opts = omx_batch_config(preset)
% OMX_BATCH_CONFIG Fixed experiment grids. No toolboxes required.
% Change arrays here, or supply an overrides struct to omx_run_batch.
if nargin<1, preset='quick'; end
opts=struct;
opts.preset=lower(char(preset));
opts.baseConfig=omx_predict_core('defaults');
opts.speeds=[8 20];
opts.noises=[0.5 2];
opts.delays=[0 0.2];
opts.horizons=0.8;
opts.dropouts=0;
opts.modes={'steady','varying'};
opts.seeds=1:5;
% Chosen before the experiments; cycles across repeats to sample phases.
opts.armTimes=[2 3.4 4.8 6.2];
opts.makePlots=true;
opts.verbose=true;
opts.checkpointEvery=10;
opts.saveObservationLogs=false;
switch opts.preset
    case 'quick'
        % 16 conditions x 5 independent sessions = 80 trials / 320 forecasts.
    case 'full'
        opts.speeds=[5 12 25];
        opts.noises=[0 1.2 3];
        opts.delays=[0 0.15 0.30];
        opts.horizons=[0.4 0.8 1.2];
        opts.seeds=1:20;
        % 162 conditions x 20 sessions = 3240 trials / 12960 forecasts.
    otherwise
        error('OMX:Preset','Preset must be quick or full.');
end
end
