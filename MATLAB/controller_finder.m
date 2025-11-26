
% sweep_spiral_params
% Script/function to sweep sampling times T and spiral parameters (radius, center),
% and find valid solutions using a two-stage SPA/IOP design.
%
% Stage 1: sweep with numPoles_initial poles (spiral + optional real W poles).
% Stage 2: for each valid solution, keep top numPoles_refined poles by |w|,
%          rerun optimization using only those poles, and check validity.

yalmip('clear');

%% =======================================================================
%                          ADJUSTABLE PARAMETERS
% ========================================================================

% --- Plant / controller constants ---------------------------------------
k2 = 2.54 / 41.7;
k3 = -4.25; %USE YOUR OWN K3
css = k2 * k3;

meter_step    = 0.15;   % step size in meters for the output

% Performance specs
settling_time = 7;      % desired settling time [s]
cntrl_effort  = 0.7;      % input saturation bound (|u| <= cntrl_effort)
overshoot     = 0.45;   % allowed overshoot (e.g., 0.35 = 35%%)

% --- SPA pole sweep settings --------------------------------------------
numPoles_initial = 70;       % X: number of poles in initial sweep
numPoles_refined = 10;       % Y: number of top-weighted poles kept in Stage 2

% Grids for radius and center
radius_vals = 0.1:0.05:0.9;
center_vals = 0:0.05:0.9;

% Sampling times to test
T_list = [0.44];              % you can make this a vector, e.g. [0.1 0.2 0.3]

% Constraint on spiral geometry
max_sum = 0.9;               % constraint: radius + center <= max_sum

% --- IGNORE THIS IS DOESNT WORK -----------------------------------------
USE_REAL_WPOLES = false;     % set false if you want no real W poles
REAL_W_MIN      = -0.8;      % start of linspace for real W poles
REAL_W_MAX      =  0.8;      % end of linspace for real W poles
REAL_W_N        = 5;         % number of real W poles

%% =======================================================================
%                          STAGE 1: FULL POLE SETS
% ========================================================================

validCount = 0;
validSolutions = struct('T',{},'radius',{},'center',{}, ...
                        'w',{},'x',{},'xhat',{});

fprintf('Starting Stage 1 sweep (full pole sets)...\n');

for T2 = T_list
    fprintf('\n##### Sampling time T = %.3f #####\n', T2);
    
    for r = radius_vals
        for c = center_vals
            
            % Enforce radius + center <= max_sum
            if r + c > max_sum
                fprintf('Skipping T=%.3f, r=%.3f, c=%.3f (r + c = %.3f > %.3f)\n', ...
                        T2, r, c, r+c, max_sum);
                continue;
            end
            
            fprintf('\n=== Stage 1: Testing T = %.3f, radius = %.3f, center = %.3f ===\n', T2, r, c);
            
            try
                % Run one full optimization for this (T2, r, c) with initial pole count
                [diagnostics, wsol, xsol, xhatsol] = run_spiral_instance( ...
                    numPoles_initial, r, c, T2, ...
                    k2, k3, css, meter_step, ...
                    settling_time, cntrl_effort, overshoot, ...
                    USE_REAL_WPOLES, REAL_W_MIN, REAL_W_MAX, REAL_W_N);
                
                % YALMIP: problem == 0 ⇒ optimal solution
                if diagnostics.problem == 0
                    validCount = validCount + 1;
                    
                    validSolutions(validCount).T      = T2;
                    validSolutions(validCount).radius = r;
                    validSolutions(validCount).center = c;
                    validSolutions(validCount).w      = wsol;
                    validSolutions(validCount).x      = xsol;
                    validSolutions(validCount).xhat   = xhatsol;
                    
                    fprintf('>>> VALID (Stage 1): T=%.3f, radius=%.3f, center=%.3f\n', T2, r, c);
                    fprintf('    YALMIP status: %s\n', diagnostics.info);
                else
                    fprintf('*** INVALID (Stage 1): T=%.3f, radius=%.3f, center=%.3f\n', T2, r, c);
                    fprintf('    YALMIP status: %s\n', diagnostics.info);
                end
                
            catch ME
                fprintf('!!! ERROR (Stage 1) for T=%.3f, r=%.3f, c=%.3f: %s\n', ...
                        T2, r, c, ME.message);
            end
            
        end
    end
end

fprintf('\nStage 1 sweep finished. Found %d valid solutions.\n', validCount);

%% =======================================================================
%               STAGE 2: REFINEMENT WITH TOP-|w| POLES
% ========================================================================

refinedCount = 0;
refinedSolutions = struct('T',{},'radius',{},'center',{}, ...
                          'ps',{},'w',{},'x',{},'xhat',{},'parentIndex',{});

if validCount > 0
    fprintf('\nStarting Stage 2 refinement using top-%d poles (by |w|)...\n', numPoles_refined);
    
    for k = 1:validCount
        T2     = validSolutions(k).T;
        r      = validSolutions(k).radius;
        c      = validSolutions(k).center;
        w_full = validSolutions(k).w;
        
        % Recreate the full W pole set used in Stage 1 for this (r,c,T2)
        if USE_REAL_WPOLES
            realWPoles_full = linspace(REAL_W_MIN, REAL_W_MAX, REAL_W_N);
        else
            realWPoles_full = [];
        end
        complexWPoles_full = generate_poles(numPoles_initial, r, c);
        ps_full = [realWPoles_full, complexWPoles_full];   % same layout as Stage 1
        
        if length(ps_full) ~= length(w_full)
            warning('Length mismatch for solution %d: length(ps_full) = %d, length(w_full) = %d', ...
                    k, length(ps_full), length(w_full));
        end
        
        % Determine how many poles to keep (cannot exceed original count)
        numKeep = min(numPoles_refined, length(w_full));
        
        % Compute weightings |w_i| and select indices of the largest ones
        [~, sortedIdx] = sort(abs(w_full), 'descend');
        topIdx = sortedIdx(1:numKeep);
        
        % Extract the corresponding poles
        ps_top = ps_full(topIdx);
        
        fprintf('\n--- Stage 2: Parent #%d (T=%.3f, r=%.3f, c=%.3f) ---\n', k, T2, r, c);
        fprintf('    Keeping %d / %d poles with largest |w|.\n', numKeep, length(w_full));
        
        % Re-run optimization using only these poles
        try
            [diagn2, w2, x2, xhat2] = run_spiral_instance( ...
                numKeep, r, c, T2, ...
                k2, k3, css, meter_step, ...
                settling_time, cntrl_effort, overshoot, ...
                USE_REAL_WPOLES, REAL_W_MIN, REAL_W_MAX, REAL_W_N, ...
                ps_top);
            
            if diagn2.problem == 0
                refinedCount = refinedCount + 1;
                
                refinedSolutions(refinedCount).T           = T2;
                refinedSolutions(refinedCount).radius      = r;
                refinedSolutions(refinedCount).center      = c;
                refinedSolutions(refinedCount).ps          = ps_top;
                refinedSolutions(refinedCount).w           = w2;
                refinedSolutions(refinedCount).x           = x2;
                refinedSolutions(refinedCount).xhat        = xhat2;
                refinedSolutions(refinedCount).parentIndex = k;
                
                fprintf('>>> REFINED VALID: parent=%d, T=%.3f, radius=%.3f, center=%.3f\n', ...
                        k, T2, r, c);
                fprintf('    YALMIP status: %s\n', diagn2.info);
            else
                fprintf('*** REFINED INVALID: parent=%d, T=%.3f, radius=%.3f, center=%.3f\n', ...
                        k, T2, r, c);
                fprintf('    YALMIP status: %s\n', diagn2.info);
            end
            
        catch ME
            fprintf('!!! ERROR (Stage 2) for parent=%d, T=%.3f, r=%.3f, c=%.3f: %s\n', ...
                    k, T2, r, c, ME.message);
        end
    end
    
    fprintf('\nStage 2 refinement finished. Found %d refined valid solutions.\n', refinedCount);
    
    % Save both stages to file
    save('valid_spiral_solutions_T_sweep.mat','validSolutions','refinedSolutions');
    fprintf('Saved Stage 1 and Stage 2 solutions to valid_spiral_solutions_T_sweep.mat\n');
    
    % Quick summary by T (Stage 1)
    allT = [validSolutions.T];
    uniqueT = unique(allT);
    for i = 1:length(uniqueT)
        Ti  = uniqueT(i);
        idx = find(allT == Ti);
        fprintf('Stage 1: T = %.3f has %d valid solutions\n', Ti, numel(idx));
    end
    
    % Quick summary by T (Stage 2)
    if refinedCount > 0
        Ts_ref = [refinedSolutions.T];
        uniqueT_ref = unique(Ts_ref);
        for i = 1:length(uniqueT_ref)
            Ti  = uniqueT_ref(i);
            idx = find(Ts_ref == Ti);
            fprintf('Stage 2: T = %.3f has %d refined solutions\n', Ti, numel(idx));
        end
    end
else
    fprintf('No valid solutions found in Stage 1. Stage 2 skipped.\n');
end

% end of main function sweep_spiral_params

%% =======================================================================
%                    NESTED HELPER: run_spiral_instance
% ========================================================================

function [diagnostics, wsol, xsol, xhatsol] = run_spiral_instance( ...
    numPoles, radius, center, T2, ...
    k2, k3, css, meter_step, ...
    settling_time, cntrl_effort, overshoot, ...
    USE_REAL_WPOLES, REAL_W_MIN, REAL_W_MAX, REAL_W_N, ...
    ps_override)
% Runs your IOP design with SPA for given spiral parameters and sampling time T2.
% Only W[z] poles (via generate_poles or ps_override) and T2 depend on inputs.

% k2, k3, css, settling_time, cntrl_effort, overshoot, meter_step, and
% W-pole configuration are all passed in from the outer scope.

% set time step
% T2 is passed in

a_coeff = css * 0.5 * T2^2;
b_coeff = css * T2^2;

z  = tf('z', T2);
plant2_discrete = a_coeff/(z-1) + b_coeff/((z-1)^2); %#ok<NASGU>
% meter_step is passed in

% does the plant have a double integrator?
double_integrator_flag = 1;

% should the controller have an integrator?
controller_integrator_flag = 1;

%% Plant Poles and Coefficients in its Partial Fraction Decomposition

stableRealPlantPoles    = [];
stableComplexPlantPoles = [];
unstablePlantPoles      = [1];

if double_integrator_flag
    if unstablePlantPoles(end) ~= 1
        disp('The final unstable plant pole must be z=1!');
        error('Invalid unstablePlantPoles configuration');
    elseif length(find(unstablePlantPoles == 1)) > 1
        disp('There should only be one pole at z=1 included in unstablePlantPoles!');
        error('Invalid unstablePlantPoles configuration');
    end
end

stablePlantPoles = [stableRealPlantPoles stableComplexPlantPoles];
qs = [stablePlantPoles unstablePlantPoles];

% coefficients go in order of the poles
cs = [a_coeff];

if double_integrator_flag
    % coefficients include both c_n for 1/(z-1) and c_(n+1) for 1/(z-1)^2
    % for the pole at z=1
    c_double_integrator = b_coeff;
    cs = [cs c_double_integrator];
end     

n       = length(qs);
nhat    = length(stablePlantPoles);
nreal   = length(stableRealPlantPoles);
ncomplex= length(stableComplexPlantPoles);

% verify that your plant is correct!
z = tf('z' ,T2);
G = 0;
for k = 1:n
    G = G + cs(k)/(z-qs(k));
end
if double_integrator_flag
    G = G + c_double_integrator / ((z-1)^2);
end
% G  % uncomment if you want to see it

%% Poles Chosen in the Simple Pole Approximation of W[z]

j = sqrt(-1); %#ok<NASGU>

if nargin < 18
    % ---------- Stage 1 / normal usage: build poles from params ----------
    if USE_REAL_WPOLES
        realWPoles = linspace(REAL_W_MIN, REAL_W_MAX, REAL_W_N);
    else
        realWPoles = [];
    end

    complexWPoles = generate_poles(numPoles, radius, center);
    ps = [realWPoles complexWPoles];

else
    % ---------- Stage 2 / refined usage: explicit pole set given ----------
    realWPoles    = [];
    complexWPoles = ps_override(:).';  % force row vector
    ps            = complexWPoles;
end

mreal    = length(realWPoles);
mcomplex = length(complexWPoles);
m        = length(ps);

%% Calculation of alpha, beta, gamma, and gamma hat

alpha = zeros(m);

for i = 1:m
    for k = 1:n
        alpha(i,i) = alpha(i,i) + cs(k)/(ps(i)-qs(k));
    end
    if double_integrator_flag
        alpha(i,i) = alpha(i,i) + cs(n+1)/((ps(i)-1)^2);
    end
end

beta = zeros(n,m);
if double_integrator_flag
    beta = zeros(n+1,m);
end

for i = 1:m
    for k = 1:n
        beta(k,i) = cs(k)/(qs(k)-ps(i));
    end
    if double_integrator_flag
        beta(n,i)   = beta(n,i)   - cs(n+1)/((1-ps(i))^2);
        beta(n+1,i) = cs(n+1)/(1-ps(i));
    end
end

gamma = zeros(n-nhat,m);
if double_integrator_flag
    gamma = zeros(n+1-nhat,m);
end

for i = 1:m
    for j2 = (nhat+1):n
        gamma(j2-nhat,i) = cs(j2)/(qs(j2)-ps(i));
    end
    if double_integrator_flag
        gamma(n-nhat,i)   = gamma(n-nhat,i)   - cs(n+1)/((1-ps(i))^2);
        gamma(n+1-nhat,i) = cs(n+1)/(1-ps(i));
    end
end

gammaHat = zeros(n-nhat,nhat);
if double_integrator_flag
    gammaHat = zeros(n+1-nhat,nhat);
end

for k = 1:nhat
    for j2 = (nhat+1):n
        gammaHat(j2-nhat,k) = cs(j2)/(qs(j2)-qs(k));
    end
    if double_integrator_flag
        gammaHat(n-nhat,k)   = gammaHat(n-nhat,k)   - cs(n+1)/((1-qs(k))^2);
        gammaHat(n+1-nhat,k) = cs(n+1)/(1-qs(k));
    end
end

%% Determination of A and b matrices for IOP equations

A = [alpha eye(m) zeros(m,nhat);
     beta [zeros(nhat,m) eye(nhat);
           zeros(size(beta,1)-nhat,m+nhat)];
     zeros(size(gamma)) gamma gammaHat];

b = [zeros(m+size(beta,1),1);
     -cs((nhat+1):end)'];

%% Determination of step response matrices

% time horizon
K = 300;

step_ry = zeros(K,m+nhat);

for k = 1:K
    for i = 1:m
        step_ry(k,i) = -(1-ps(i)^k)/(1-ps(i));
    end
    for j2 = 1:nhat
        step_ry(k,m+j2) = -(1-qs(j2)^k)/(1-qs(j2));
    end
end

step_ru = zeros(K,m);

for k = 1:K
    for i = 1:m
        step_ru(k,i) = (1-ps(i)^k)/(1-ps(i));
    end
end

step_ry = step_ry * meter_step;
step_ru = step_ru * meter_step;

%% Determination of steady state vector

steadyState = zeros(1,m+nhat);
if controller_integrator_flag
    steadyState = zeros(3,m+nhat);
end

for i = 1:m
    if ~controller_integrator_flag    
        steadyState(i) = 1/(1-ps(i));
    else
        steadyState(1,i) = 1/(1-ps(i));
        steadyState(2,i) = 1/(1-ps(i))^2;
        steadyState(3,i) = 1/(1-ps(i))^3;
    end
end

for k = 1:nhat
    if ~controller_integrator_flag
        steadyState(m+k) = 1/(1-qs(k));
    else
        steadyState(1,m+k) = 1/(1-qs(k));
        steadyState(2,m+k) = 1/(1-qs(k))^2;
        steadyState(3,m+k) = 1/(1-qs(k))^3;
    end
end

%% Defining the variables for the optimization

wreal    = sdpvar(mreal,1,'full');
wcomplex = sdpvar(mcomplex/2,1,'full','complex');
w        = wreal;
for ii = 1:(mcomplex/2)
    w = [w;
         wcomplex(ii);
         conj(wcomplex(ii))];
end

xreal    = sdpvar(mreal,1,'full');
xcomplex = sdpvar(mcomplex/2,1,'full','complex');
x        = xreal;
for ii = 1:(mcomplex/2)
    x = [x;
         xcomplex(ii);
         conj(xcomplex(ii))];
end

xhatreal    = sdpvar(nreal,1,'full');
xhatcomplex = sdpvar(ncomplex/2,1,'full','complex');
xhat        = xhatreal;
for ii = 1:(ncomplex/2)
    xhat = [xhat;
            xhatcomplex(ii);
            conj(xhatcomplex(ii))];
end

%% Defining the objective function and constraints for the optimization

Objective = 0;   % (you can change to min(norm(step_ru*w,'inf')) if desired)

% IOP constraint
Constraints = [A*[w;x;xhat] == b];

% input saturation constraint
Constraints = [Constraints,...
               max(step_ru*w) <= cntrl_effort,...
               min(step_ru*w) >= -cntrl_effort];

% steady state constraint
if ~controller_integrator_flag
    Constraints = [Constraints,...
                   steadyState*[x;xhat] * meter_step + meter_step == 0];
else
    Constraints = [Constraints,
                   meter_step*steadyState*[x;xhat]+[meter_step;0;0]==[0;0;0]];
end

% overshoot constraint
Constraints = [Constraints,...
               max(step_ry*[x;xhat]) <= (overshoot+1)*meter_step * ...
                    (-steadyState(1,:)*[x;xhat])];

% settling time constraint
jhat = settling_time/T2;
Constraints = [Constraints,...
               max(step_ry(jhat:end,:)*[x;xhat]) <= 1.02*meter_step * ...
                    (-steadyState(1,:)*[x;xhat]),...
               min(step_ry(jhat:end,:)*[x;xhat]) >= 0.98*meter_step * ...
                    (-steadyState(1,:)*[x;xhat])];

%% Solving the optimization problem

options = sdpsettings('verbose',1,'solver','mosek');

diagnostics = optimize(Constraints,Objective,options);

wsol    = value(w);
xsol    = value(x);
xhatsol = value(xhat);

end
