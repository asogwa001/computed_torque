
if ~exist('dynamicalParameters', 'var') || ...
   ~isa(dynamicalParameters, 'Simulink.Parameter') || ...
   ~isstruct(dynamicalParameters.Value) || ...
   ~isfield(dynamicalParameters.Value, 'Kp_link') || ...
   ~isfield(dynamicalParameters.Value, 'Kd_link')
   
    error(['The variable ''dynamicalParameters'' must exist in the workspace as a ' ...
           'Simulink.Parameter with fields ''Kp_link'' and ''Kd_link'' inside its Value.']);
end

% Initial guess: [Kp1, Kp2, Kd1, Kd2]
initialGains = [50, 50, 10, 10];

% Bounds
lb = [0, 0, 0, 0];
ub = [100, 100, 100, 100];

%this gave same values so we are at a flat point
%gains1 = [100, 100, 10, 10];
%gains2 = [150, 150, 15, 15];
%gains3 = [80,  80,  8,  8];
%cost1 = ctc_cost_function(gains1);
%cost2 = ctc_cost_function(gains2);
%cost3 = ctc_cost_function(gains3);
%fprintf('Cost at gains1: %.2f\n', cost1);
%fprintf('Cost at gains2: %.2f\n', cost2);
%fprintf('Cost at gains3: %.2f\n', cost3);


% Run optimization
% optimalGains = fmincon(@ctc_cost_function, initialGains, [], [], [], [], lb, ub);
% 

%found [905.7919  381.5585  830.8286  961.8981]
% optimalGains = particleswarm(@ctc_cost_function, 4, lb, ub);
% disp('Optimal gains found:');
% disp(optimalGains);


%for numTrials=100, bestGains = [139.2491,  273.4408,   95.7507,   96.4889]
%for numtrials=100, bestGains = [319.2654,   16.8019,    6.8806,   31.9600]
%above gains are for the manipulator, belwo are for manipulator_linear
%for numTrials=100, max=500, bestGains = [419.5709,  491.2463,  313.2323,   90.6376]
%for numTrials=100, max=100, bestGains = [87.1435   94.2321   10.7124   50.3180]
numTrials = 100;
bestCost = Inf;
bestGains = [];

 for i = 1:numTrials
     % Random gains within bounds
     gains = lb + (ub - lb) .* rand(1, 4);

     cost = ctc_cost_function(gains);

    if cost < bestCost
        bestCost = cost;
        bestGains = gains;
    end
end

disp('Best gains found:');
disp(bestGains);



% === Local cost function ===
function cost = ctc_cost_function(gains)
    global dynamicalParameters

    % Access parameter directly (no assignin, global, etc.)
    % Just update relevant fields inside the existing Simulink.Parameter object
    dynamicalParameters.Value.Kp_link = gains(1:2);
    dynamicalParameters.Value.Kd_link = gains(3:4);

    % Run the simulation
    out = sim('manipulator_linear', 'ReturnWorkspaceOutputs', 'on');

    % Extract signals
    q_actual = out.logsout.get('q').Values.Data;           % [10001 x 2]
    q_desired_raw = out.logsout.get('q_d').Values.Data;    % [2 x 1 x 10001]
    q_desired = squeeze(q_desired_raw)';                   % [10001 x 2]

    % Compute cost (sum of squared tracking error)
    error = q_desired - q_actual;
    cost = sum(error(:).^2);
end
