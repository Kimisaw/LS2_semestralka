% Discretize the controller
frekvence = 4000;
Ts = 1/frekvence;
C_d = c2d(C, Ts, 'tustin');

% Extract discrete PID parameters
[Kp_d, Ki_d, Kd_d, Tf_d] = piddata(pid(C_d));

% Calculate time constants from discrete parameters
Ti_d = Kp_d / Ki_d;  % Integral time constant (seconds)
Td_d = Kd_d / Kp_d;  % Derivative time constant (seconds)

% Derivative filtering parameter
N_d = 1 / Tf_d;  % Filter coefficient (rad/s or 1/seconds)

fprintf('=== DISCRETE CONTROLLER PARAMETERS ===\n');
fprintf('Sample Time Ts: %.6f seconds\n', Ts);
fprintf('Kp (Controller Gain): %.6f\n', Kp_d);
fprintf('Ti (Integral Time Constant): %.6f seconds\n', Ti_d);
fprintf('Td (Derivative Time Constant): %.6f seconds\n', Td_d);
fprintf('N (Derivative Filter Coefficient): %.6f rad/s\n', N_d);
fprintf('Tf (Derivative Filter Time Constant): %.6f seconds\n', Tf_d);

%% Statespace rekonstruktor extraktor
A_obs = A - L * C;     % 4x4 matrix
B_obs = [B, L];        % 4x3 matrix  
C_obs = eye(4);        % 4x4 matrix (output all states)
D_obs = zeros(4, 3);   % 4x3 matrix