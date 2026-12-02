function omx_selftest
% Run this in MATLAB before the UI. Does not require any toolbox or graphics.
fprintf('OMX prediction core self-test\n');
% M0 deliberately stores NaN for an unestimated speed. Equality checks
% must accept matching NaN placeholders but still reject changed values.
sentinel=struct('omega',[NaN;1],'xy',zeros(4,2));
assert(isequaln(sentinel,sentinel),'Matching NaN placeholders were rejected.');
changed=sentinel; changed.xy(1,1)=1;
assert(~isequaln(sentinel,changed),'Real forecast changes were not detected.');
fprintf('PASS: NaN-aware forecast equality detects real changes\n');
c=omx_predict_core('defaults');
c.noiseMM=0; c.delay=0; c.dropout=0;
s=omx_predict_core('init',c);
s=runUntil(s,2);
s=omx_predict_core('arm',s);
fixedForecast=s.forecast;
assert(all(isfinite(fixedForecast.theta)) && all(isfinite(fixedForecast.xy(:))), ...
    'Predicted angles and positions must be finite.');
while ~s.frozen
    s=omx_predict_core('step',s);
    assert(isequaln(s.forecast,fixedForecast),'Forecast changed after locking.');
end
assert(max(s.result.errorMM(2:4))<1e-5,'Noiseless constant-speed forecast should be exact.');
expected=2*c.radius*abs(sin((c.speed/c.radius)*c.horizon/2));
assert(abs(s.result.errorMM(1)-expected)<1e-5,'M0 geometric error mismatch.');
fprintf('PASS: noiseless accuracy, M0 baseline and prediction lock\n');

c.delay=.23; c.horizon=.817;
s=omx_predict_core('init',c); s=runUntil(s,2);
s=omx_predict_core('arm',s); deadline=s.forecast.targetTime;
while ~s.frozen, s=omx_predict_core('step',s); end
assert(abs(s.t-deadline)<1e-12,'Freeze did not hit the exact target time.');
assert(s.forecast.effectiveHorizon>c.horizon,'Observation age was not included.');
assert(max(s.result.errorMM(2:4))<1e-5,'Delay compensation failed in noiseless case.');
frozen=s; s=omx_predict_core('step',s);
assert(isequaln(s.forecast,frozen.forecast) && s.t==frozen.t,'Frozen state moved.');
fprintf('PASS: delay compensation, non-grid stop time, frozen state\n');

% Two independently seeded streams must create identical observations.
c.noiseMM=1.3; c.dropout=.2;
a=omx_predict_core('init',c); b=omx_predict_core('init',c);
a=runUntil(a,4); b=runUntil(b,4);
assert(isequal(a.obs,b.obs),'Seed reproducibility failed.');
assert(all(a.obs(:,1)<=a.t-c.delay+1e-10),'Future observations leaked.');
assert(norm(a.P-a.P.','fro')<1e-10,'Covariance is not symmetric.');
assert(min(eig(a.P))>-1e-10,'Covariance is not positive semidefinite.');
fprintf('PASS: deterministic noise/dropout, causal observations, covariance\n');

% Change true environmental speed after creating the state. The forecast
% must still depend on observation history alone, never on cfg.speed.
a.cfg.speed=3; b.cfg.speed=40;
a=omx_predict_core('arm',a); b=omx_predict_core('arm',b);
assert(isequal(a.forecast.theta,b.forecast.theta),'True speed leaked into a predictor.');
fprintf('PASS: predictors do not read true environmental speed\n');

c.delay=1; c.noiseMM=0;
s=omx_predict_core('init',c); s=omx_predict_core('step',s);
assert(isempty(s.obs),'Delayed sample arrived early.');
rejected=false;
try
    omx_predict_core('arm',s);
catch err
    rejected=strcmp(err.identifier,'OMX:Warmup');
end
assert(rejected,'Warmup guard failed.');
fprintf('PASS: latency queue and warmup guard\n');

c=omx_predict_core('defaults'); c.speed=50; c.noiseMM=0;
s=omx_predict_core('init',c); s=runUntil(s,14);
assert(all(abs(diff(s.obs(:,2)))<.1),'Unwrapping failed across full revolutions.');
tr=omx_predict_core('truth',c,s.obs(end,1));
assert(abs(s.obs(end,2)-tr.theta)<1e-7,'Unwrapped angle differs from truth.');
s=omx_predict_core('arm',s);
while ~s.frozen, s=omx_predict_core('step',s); end
s=omx_predict_core('continue',s);
assert(~s.frozen && isempty(s.forecast),'Continue failed.');
fprintf('PASS: angle unwrapping and next comparison\n');

vertices=omx_predict_core('square',[12 34],pi/4,22);
assert(norm(mean(vertices,1)-[12 34])<1e-10,'Square center is incorrect.');
assert(abs(norm(vertices(2,:)-vertices(1,:))-22)<1e-10,'Square side length is incorrect.');
fprintf('PASS: square geometry\nAll self-tests passed.\n');
end

function s=runUntil(s,deadline)
while s.t<deadline-1e-12, s=omx_predict_core('step',s); end
end
