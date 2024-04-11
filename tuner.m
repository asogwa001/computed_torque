% === fmincon Optimization ===

% Initial guess: [Kp1, Kp2, Kd1, Kd2]
initialGains = [50, 50, 10, 10];

% Bounds
lb = [0, 0, 0, 0];
ub = [100, 100, 100, 100];

% Run optimization using fmincon
optimalGains = fmincon(@ctc_cost_function, initialGains, [], [], [], [], lb, ub);

disp('Optimal gains found:');
disp(optimalGains);

% === Local cost function ===
function cost = ctc_cost_function(gains)
    global dynamicalParameters

    % Just update relevant fields inside the existing Simulink.Parameter object
    dynamicalParameters.Value.Kp_link = gains(1:2);
    dynamicalParameters.Value.Kd_link = gains(3:4);

    out = sim('manipulator_linear', 'ReturnWorkspaceOutputs', 'on');

    % Extract signals
    q_actual = out.logsout.get('q').Values.Data;           % [10001 x 2]
    q_desired_raw = out.logsout.get('q_d').Values.Data;    % [2 x 1 x 10001]
    q_desired = squeeze(q_desired_raw)';                   % [10001 x 2]

    % Compute cost (sum of squared tracking error)
    error = q_desired - q_actual;
    cost = sum(error(:).^2);
end
