function run_motor_pi_simulink()
%RUN_MOTOR_PI_SIMULINK Build and simulate a simple DC motor PI speed loop.

model = 'motor_pi_closed_loop';
outDir = fullfile(pwd, 'results');
if ~exist(outDir, 'dir')
    mkdir(outDir);
end

if bdIsLoaded(model)
    close_system(model, 0);
end

% DC motor speed model: omega(s) / V(s)
J = 0.01;   % rotor inertia, kg*m^2
b = 0.1;    % viscous friction, N*m*s
Kt = 0.1;   % torque/back-emf constant
R = 1;      % armature resistance, ohm
L = 0.5;    % armature inductance, H

plantNum = Kt;
plantDen = [J * L, J * R + b * L, b * R + Kt^2];

% PI gains for a readable demo response with modest overshoot.
Kp = 2;
Ki = 8;

new_system(model);
set_param(model, ...
    'StopTime', '2', ...
    'Solver', 'ode45', ...
    'ReturnWorkspaceOutputs', 'on');

add_block('simulink/Sources/Step', [model '/Speed reference'], ...
    'Time', '0.1', ...
    'Before', '0', ...
    'After', '10', ...
    'Position', [40 80 90 110]);
add_block('simulink/Math Operations/Sum', [model '/Speed error'], ...
    'Inputs', '+-', ...
    'Position', [140 75 165 115]);
add_block('simulink/Math Operations/Gain', [model '/Kp'], ...
    'Gain', num2str(Kp), ...
    'Position', [220 45 275 75]);
add_block('simulink/Math Operations/Gain', [model '/Ki'], ...
    'Gain', num2str(Ki), ...
    'Position', [220 125 275 155]);
add_block('simulink/Continuous/Integrator', [model '/Integrator'], ...
    'Position', [310 125 340 155]);
add_block('simulink/Math Operations/Sum', [model '/PI output'], ...
    'Inputs', '++', ...
    'Position', [390 80 415 120]);
add_block('simulink/Discontinuities/Saturation', [model '/Voltage saturation'], ...
    'UpperLimit', '24', ...
    'LowerLimit', '-24', ...
    'Position', [460 80 520 120]);
add_block('simulink/Continuous/Transfer Fcn', [model '/DC motor'], ...
    'Numerator', mat2str(plantNum), ...
    'Denominator', mat2str(plantDen), ...
    'Position', [570 75 675 125]);
add_block('simulink/Sinks/To Workspace', [model '/omega_to_workspace'], ...
    'VariableName', 'omega', ...
    'SaveFormat', 'Timeseries', ...
    'Position', [740 60 835 90]);
add_block('simulink/Sinks/To Workspace', [model '/u_to_workspace'], ...
    'VariableName', 'u', ...
    'SaveFormat', 'Timeseries', ...
    'Position', [570 150 665 180]);
add_block('simulink/Sinks/To Workspace', [model '/ref_to_workspace'], ...
    'VariableName', 'ref', ...
    'SaveFormat', 'Timeseries', ...
    'Position', [140 15 235 45]);
add_block('simulink/Signal Routing/Mux', [model '/Speed scope mux'], ...
    'Inputs', '2', ...
    'Position', [735 115 740 155]);
add_block('simulink/Sinks/Scope', [model '/Speed Scope'], ...
    'Position', [785 115 865 155]);

add_line(model, 'Speed reference/1', 'Speed error/1');
add_line(model, 'Speed reference/1', 'ref_to_workspace/1', 'autorouting', 'on');
add_line(model, 'Speed error/1', 'Kp/1');
add_line(model, 'Speed error/1', 'Ki/1');
add_line(model, 'Kp/1', 'PI output/1');
add_line(model, 'Ki/1', 'Integrator/1');
add_line(model, 'Integrator/1', 'PI output/2');
add_line(model, 'PI output/1', 'Voltage saturation/1');
add_line(model, 'Voltage saturation/1', 'DC motor/1');
add_line(model, 'Voltage saturation/1', 'u_to_workspace/1', 'autorouting', 'on');
add_line(model, 'DC motor/1', 'omega_to_workspace/1');
add_line(model, 'DC motor/1', 'Speed error/2', 'autorouting', 'on');
add_line(model, 'Speed reference/1', 'Speed scope mux/1', 'autorouting', 'on');
add_line(model, 'DC motor/1', 'Speed scope mux/2', 'autorouting', 'on');
add_line(model, 'Speed scope mux/1', 'Speed Scope/1');

save_system(model, fullfile(pwd, [model '.slx']));

simOut = sim(model);
omega = simOut.get('omega');
ref = simOut.get('ref');
u = simOut.get('u');

t = omega.Time;
y = omega.Data;
r = interp1(ref.Time, ref.Data, t, 'previous', 'extrap');
uv = interp1(u.Time, u.Data, t, 'linear', 'extrap');

target = 10;
finalValue = y(end);
overshootPct = max(0, (max(y) - target) / target * 100);
lastUnsettledIdx = find(abs(y - target) > 0.02 * target & t >= 0.1, 1, 'last');
if isempty(lastUnsettledIdx)
    settlingTime = 0.1;
elseif lastUnsettledIdx == numel(t)
    settlingTime = NaN;
else
    settlingTime = t(lastUnsettledIdx + 1);
end

fig = figure('Visible', 'off', 'Color', 'w');
tiledlayout(fig, 2, 1, 'Padding', 'compact');

nexttile;
plot(t, r, 'k--', 'LineWidth', 1.2);
hold on;
plot(t, y, 'b', 'LineWidth', 1.8);
grid on;
ylabel('Speed (rad/s)');
legend('Reference', 'Motor speed', 'Location', 'southeast');
title('Simple Simulink DC Motor PI Speed Control');

nexttile;
plot(t, uv, 'Color', [0.85 0.33 0.10], 'LineWidth', 1.5);
grid on;
xlabel('Time (s)');
ylabel('Voltage command (V)');

exportgraphics(fig, fullfile(outDir, 'motor_pi_response.png'), 'Resolution', 160);
close(fig);

result = table(finalValue, overshootPct, settlingTime, ...
    'VariableNames', {'FinalSpeed_rad_s', 'Overshoot_percent', 'SettlingTime_s'});
writetable(result, fullfile(outDir, 'motor_pi_summary.csv'));
save(fullfile(outDir, 'motor_pi_timeseries.mat'), 't', 'r', 'y', 'uv', ...
    'J', 'b', 'Kt', 'R', 'L', 'Kp', 'Ki');

fprintf('Model saved: %s\n', fullfile(pwd, [model '.slx']));
fprintf('Plot saved:  %s\n', fullfile(outDir, 'motor_pi_response.png'));
fprintf('Final speed: %.4f rad/s\n', finalValue);
fprintf('Overshoot:   %.2f %%\n', overshootPct);
if isnan(settlingTime)
    fprintf('Settling:    not within 2%% by the stop time\n');
else
    fprintf('Settling:    %.4f s\n', settlingTime);
end
end
