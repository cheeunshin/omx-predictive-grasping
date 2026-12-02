function out = omx_predict_core(action, varargin)
% OMX_PREDICT_CORE Toolbox-free numerical engine for the turntable demo.
% Units: mm, seconds, radians. No hardware connection and no contact physics.
% The estimators see only delivered observations, not true speed or angle.
switch lower(action)
    case 'defaults'
        out = defaults();
    case 'init'
        cfg = varargin{1};
        validateConfig(cfg);
        out = struct('cfg', cfg, 't', 0, 'nextCapture', 0, ...
            'stream', RandStream('mt19937ar', 'Seed', cfg.seed), ...
            'queue', zeros(0, 3), 'obs', zeros(0, 3), ...
            'nObs', 0, 'filterReady', false, 'lastFilterTime', NaN, ...
            'xAB', zeros(2, 1), 'xKF', zeros(2, 1), ...
            'P', eye(2), 'forecast', [], 'result', [], 'frozen', false);
    case 'step'
        out = advance(varargin{1});
    case 'arm'
        out = arm(varargin{1});
    case 'continue'
        out = varargin{1};
        out.forecast = [];
        out.result = [];
        out.frozen = false;
    case 'truth'
        out = truthAt(varargin{1}, varargin{2});
    case 'square'
        center = varargin{1};
        yaw = varargin{2};
        side = varargin{3};
        vertices = (side/2) * [-1 -1; 1 -1; 1 1; -1 1];
        rot = [cos(yaw) -sin(yaw); sin(yaw) cos(yaw)];
        out = vertices * rot.' + repmat(center(:).', 4, 1);
    otherwise
        error('OMX:UnknownAction', 'Unknown action: %s', action);
end
end

function cfg = defaults()
cfg = struct('radius', 80, 'diskRadius', 125, 'side', 22, ...
    'speed', 12, 'horizon', 0.8, 'noiseMM', 1.2, 'delay', 0.12, ...
    'dropout', 0, 'seed', 7, 'dt', 1/30, 'captureDt', 1/30, ...
    'theta0', -pi/3, 'objectYawOffset', 0, 'mode', 'steady', ...
    'swingFraction', 0.30, 'swingFrequency', 0.15, ...
    'window', 0.8, 'minObs', 6, 'warmup', 1.5, ...
    'alpha', 0.55, 'beta', 0.045, 'q', 0.002, 'assumedNoiseMM', NaN);
end

function validateConfig(c)
validateattributes(c.radius, {'numeric'}, {'scalar','real','finite','positive'});
validateattributes(c.diskRadius, {'numeric'}, {'scalar','real','finite','positive'});
validateattributes(c.side, {'numeric'}, {'scalar','real','finite','positive'});
validateattributes(c.speed, {'numeric'}, {'scalar','real','finite','positive','<=',50});
validateattributes(c.horizon, {'numeric'}, {'scalar','real','finite','>=',0.05,'<=',5});
validateattributes(c.noiseMM, {'numeric'}, {'scalar','real','finite','>=',0,'<=',10});
validateattributes(c.delay, {'numeric'}, {'scalar','real','finite','>=',0,'<=',2});
validateattributes(c.dropout, {'numeric'}, {'scalar','real','finite','>=',0,'<=',0.8});
validateattributes(c.seed, {'numeric'}, {'scalar','real','finite','integer','>=',0,'<=',2^32-1});
validateattributes(c.dt, {'numeric'}, {'scalar','real','finite','positive'});
validateattributes(c.captureDt, {'numeric'}, {'scalar','real','finite','positive'});
validateattributes(c.window, {'numeric'}, {'scalar','real','finite','positive'});
validateattributes(c.minObs, {'numeric'}, {'scalar','integer','>=',3});
validateattributes(c.warmup, {'numeric'}, {'scalar','real','finite','positive'});
validateattributes(c.alpha, {'numeric'}, {'scalar','real','finite','>',0,'<',1});
validateattributes(c.beta, {'numeric'}, {'scalar','real','finite','positive'});
validateattributes(c.q, {'numeric'}, {'scalar','real','finite','nonnegative'});
if isfield(c,'assumedNoiseMM')
    validateattributes(c.assumedNoiseMM,{'numeric'},{'scalar','real'});
    if ~isnan(c.assumedNoiseMM)
        validateattributes(c.assumedNoiseMM,{'numeric'},{'finite','>=',0,'<=',10});
    end
end
validateattributes(c.swingFraction, {'numeric'}, {'scalar','real','finite','>=',0,'<',1});
validateattributes(c.swingFrequency, {'numeric'}, {'scalar','real','finite','positive'});
if c.radius + c.side/sqrt(2) >= c.diskRadius
    error('OMX:Geometry', 'The square must fit inside the disk.');
end
if ~any(strcmp(c.mode, {'steady','varying'}))
    error('OMX:Mode', 'Mode must be steady or varying.');
end
end

function v = truthAt(c, t)
% Used by the environment and evaluator only. Never by a predictor.
w = c.speed/c.radius;
theta = c.theta0 + w*t;
omega = w + zeros(size(t));
if strcmp(c.mode, 'varying')
    frequency = 2*pi*c.swingFrequency;
    amplitude = c.swingFraction*w;
    theta = theta + (amplitude/frequency)*(1-cos(frequency*t));
    omega = omega + amplitude*sin(frequency*t);
end
v = struct('theta', theta, 'omega', omega, ...
    'xy', c.radius*[cos(theta(:)) sin(theta(:))], ...
    'yaw', theta + c.objectYawOffset);
end

function s = advance(s)
if s.frozen
    return
end
c = s.cfg;
targetTime = s.t + c.dt;
if ~isempty(s.forecast)
    targetTime = min(targetTime, s.forecast.targetTime);
end
% Timestamped sensor samples, then a FIFO representing camera latency.
while s.nextCapture <= targetTime + 1e-12
    captureTime = s.nextCapture;
    tr = truthAt(c, captureTime);
    isMissing = rand(s.stream) < c.dropout;
    noise = (c.noiseMM/c.radius) * randn(s.stream);
    if ~isMissing
        observed = wrapAngle(tr.theta + noise);
        s.queue(end+1, :) = [captureTime, captureTime+c.delay, observed];
    end
    s.nextCapture = s.nextCapture + c.captureDt;
end
s.t = targetTime;
while ~isempty(s.queue) && s.queue(1, 2) <= s.t + 1e-12
    sample = s.queue(1, :);
    s.queue(1, :) = [];
    s = assimilate(s, sample);
end
if ~isempty(s.forecast) && s.t >= s.forecast.targetTime - 1e-12
    s.t = s.forecast.targetTime;  % exactly, even for a non-grid horizon
    s.frozen = true;
    actual = truthAt(c, s.t);
    pred = s.forecast.xy;
    distanceError = sqrt(sum((pred-repmat(actual.xy, 4, 1)).^2, 2));
    angleError = wrapAngle(s.forecast.theta-actual.theta)*180/pi;
    s.result = struct('actual', actual, 'errorMM', distanceError, ...
        'angleErrorDeg', angleError, 'freezeTime', s.t);
end
end

function s = assimilate(s, sample)
t = sample(1);
z = sample(3);
if ~isempty(s.obs)
    % Nearest-angle unwrapping is valid for the bounded speed/gap of this demo.
    z = s.obs(end, 2) + wrapAngle(z-s.obs(end, 2));
end
s.obs(end+1, :) = [t z sample(2)];
s.nObs = s.nObs + 1;
c = s.cfg;
assumedNoise=c.noiseMM;
if isfield(c,'assumedNoiseMM') && ~isnan(c.assumedNoiseMM)
    assumedNoise=c.assumedNoiseMM;
end
R = max((assumedNoise/c.radius)^2, 1e-12);
if ~s.filterReady
    if s.nObs >= c.minObs
        x = regression(s.obs, c.window, c.minObs);
        s.xAB = x;
        s.xKF = x;
        times = s.obs(:,1);
        denominator = sum((times-mean(times)).^2);
        s.P = diag([R, max(R/max(denominator, 1e-12), 1e-10)]);
        s.filterReady = true;
        s.lastFilterTime = t;
    end
else
    dt = t-s.lastFilterTime;
    if dt <= 0
        error('OMX:TimeOrder', 'Observations must have increasing capture times.');
    end
    F = [1 dt; 0 1];
    xPriorAB = F*s.xAB;
    residual = z-xPriorAB(1);
    s.xAB = xPriorAB + [c.alpha; c.beta/dt]*residual;
    Q = c.q*[dt^3/3 dt^2/2; dt^2/2 dt];
    xPriorKF = F*s.xKF;
    pPrior = F*s.P*F.' + Q;
    C = [1 0];
    gain = (pPrior*C.')/(C*pPrior*C.'+R);
    s.xKF = xPriorKF + gain*(z-C*xPriorKF);
    A = eye(2)-gain*C;
    s.P = A*pPrior*A.' + gain*R*gain.';
    s.P = (s.P+s.P.')/2;
    s.lastFilterTime = t;
end
% Retain enough history for OLS/display without unbounded RAM growth.
if size(s.obs,1) > 3000
    s.obs = s.obs(end-1499:end, :);
end
end

function x = regression(obs, window, minObs)
times = obs(:,1);
use = find(times >= times(end)-window);
if numel(use) < minObs
    use = max(1, numel(times)-minObs+1):numel(times);
end
t = times(use);
z = obs(use,2);
centered = t-mean(t);
denominator = sum(centered.^2);
if denominator <= eps
    error('OMX:Warmup', 'Not enough distinct observation times.');
end
omega = sum(centered.*(z-mean(z)))/denominator;
theta = mean(z)+omega*(times(end)-mean(t));
x = [theta; omega];
end

function s = arm(s)
if ~isempty(s.forecast)
    error('OMX:AlreadyArmed', 'Continue or reset before making another forecast.');
end
if ~s.filterReady || isempty(s.obs) || s.t < s.cfg.warmup
    error('OMX:Warmup', 'Run for at least %.1f simulated seconds first.', s.cfg.warmup);
end
if s.t-s.obs(end,1) > s.cfg.delay+max(0.6, 6*s.cfg.captureDt)
    error('OMX:Stale', 'Too long without a valid observation. Wait for fresh data.');
end
lastCapture = s.obs(end,1);
targetTime = s.t+s.cfg.horizon;
% Includes age of the last measurement AND remaining time until comparison.
T = targetTime-lastCapture;
ols = regression(s.obs, s.cfg.window, s.cfg.minObs);
theta = [s.obs(end,2); ols(1)+ols(2)*T; ...
    s.xAB(1)+s.xAB(2)*T; s.xKF(1)+s.xKF(2)*T];
xy = s.cfg.radius*[cos(theta) sin(theta)];
s.forecast = struct('armTime', s.t, 'lastCapture', lastCapture, ...
    'targetTime', targetTime, 'effectiveHorizon', T, ...
    'theta', theta, 'xy', xy, 'yaw', theta+s.cfg.objectYawOffset, ...
    'omega', [NaN; ols(2); s.xAB(2); s.xKF(2)]);
end

function a = wrapAngle(a)
a = mod(a+pi, 2*pi)-pi;
end
