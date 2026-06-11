% Extract using piddata
[Kp, Ki, Kd, Tf] = piddata(C);

% Convert to standard form parameters
Ti = Kp / Ki;  % Integral time constant
N = Tf \ Kd;   % Note: This relationship depends on your controller structure

fprintf('\n--- Converted to Standard Form Parameters ---\n');
fprintf('Kp (Proportional Gain): %.6f\n', Kp);
fprintf('Ti (Integral Time Constant): %.6f\n', Ti);
fprintf('Td (Derivative Time Constant): %.6f\n', Kd);
fprintf('N (Derivative Filter Divisor): %.6f\n', N);

% Your continuous ZPK controller
% C(s) = -0.0076 * (s - z1)*(s - z2) / s

% First, let's see the zeros
zeros_C = zero(C);
fprintf('Continuous zeros: '); fprintf('%.6f ', zeros_C); fprintf('\n');
fprintf('Continuous gain: %.6f\n', C.k);

% Discretize the controller
Ts = 0.001;  % Sample time (adjust as needed for your system)
C_d = c2d(C, Ts, 'tustin');  % Use Tustin (bilinear) transformation

fprintf('\n--- Discrete Controller ---\n');
disp(C_d);

% Now extract PID parameters from discrete controller
try
    % Convert to discrete PID object
    C_pid = pid(C_d);
    
    % Extract gains
    [Kp_d, Ki_d, Kd_d, Tf_d] = piddata(C_pid);
    
    % Convert to time constants (continuous-time equivalents)
    Ti_d = Kp_d / Ki_d;      % Integral time constant
    Td_d = Kd_d;             % Derivative time constant
    N_d = 1 / Tf_d;          % Filter divisor
    
    fprintf('\n--- Discrete PID Parameters ---\n');
    fprintf('Kp (Proportional Gain): %.6f\n', Kp_d);
    fprintf('Ki (Integral Gain): %.6f\n', Ki_d);
    fprintf('Kd (Derivative Gain): %.6f\n', Kd_d);
    fprintf('Tf (Filter Time Constant): %.6f sec\n', Tf_d);
    
    fprintf('\n--- Time Constants (Discrete) ---\n');
    fprintf('Ti (Integral Time Constant): %.6f sec\n', Ti_d);
    fprintf('Td (Derivative Time Constant): %.6f sec\n', Td_d);
    fprintf('N (Filter Divisor): %.6f\n', N_d);
    
    % Additional: Standard form discrete PID
    fprintf('\n--- Discrete PID Standard Form ---\n');
    fprintf('C(z) = %.6f * (1 + 1/(%.6f * (1-z^-1)) + %.6f * (1-z^-1)/(1 + (%.6f/%.6f)*z^-1))\n', ...
            Kp_d, Ti_d/Ts, Td_d/Ts, Td_d/Ts, N_d);
    
catch ME
    fprintf('Error converting to PID: %s\n', ME.message);
    
    % Alternative: Extract directly from discrete ZPK
    fprintf('\n--- Direct Extraction from Discrete ZPK ---\n');
    [z_d, p_d, k_d] = zpkdata(C_d, 'v');
    fprintf('Discrete zeros: '); fprintf('%.6f ', z_d); fprintf('\n');
    fprintf('Discrete poles: '); fprintf('%.6f ', p_d); fprintf('\n');
    fprintf('Discrete gain: %.6f\n', k_d);
    
    % Convert to difference equation coefficients
    [num_d, den_d] = tfdata(C_d, 'v');
    fprintf('\nDifference equation coefficients:\n');
    fprintf('Numerator: '); fprintf('%.6f ', num_d); fprintf('\n');
    fprintf('Denominator: '); fprintf('%.6f ', den_d); fprintf('\n');
end

% Also show the continuous PID parameters for reference
fprintf('\n--- Continuous PID Parameters (Original) ---\n');
[z_c, p_c, k_c] = zpkdata(C, 'v');
fprintf('Continuous zeros: '); fprintf('%.6f ', z_c); fprintf('\n');
fprintf('Continuous poles: '); fprintf('%.6f ', p_c); fprintf('\n');
fprintf('Continuous gain: %.6f\n', k_c);

% Convert continuous to PID parameters directly
if isscalar(p_c) && abs(p_c(1)) < 1e-6  % Pole at 0
    % C(s) = k_c * (s - z1)*(s - z2) / s
    z1 = z_c(1);
    z2 = z_c(2);
    K = k_c;
    
    % Expand numerator: K*(s^2 - (z1+z2)*s + z1*z2)
    b2 = K;
    b1 = -K*(z1 + z2);
    b0 = K*z1*z2;
    
    % For ideal PID (no filter): C(s) = (Kd*s^2 + Kp*s + Ki)/s
    Kd_cont = b2;
    Kp_cont = b1;
    Ki_cont = b0;
    
    Ti_cont = Kp_cont / Ki_cont;
    Td_cont = Kd_cont / Kp_cont;  % Corrected: Td = Kd/Kp
    
    fprintf('\n--- Extracted Continuous PID Parameters ---\n');
    fprintf('Kp = %.6f\n', Kp_cont);
    fprintf('Ki = %.6f\n', Ki_cont);
    fprintf('Kd = %.6f\n', Kd_cont);
    fprintf('Ti = %.6f sec\n', Ti_cont);
    fprintf('Td = %.6f sec\n', Td_cont);
end

% Compare continuous vs discrete
fprintf('\n--- Comparison: Continuous vs Discrete ---\n');
fprintf('%-20s %-15s %-15s\n', 'Parameter', 'Continuous', 'Discrete');
fprintf('%-20s %-15.6f %-15.6f\n', 'Kp', Kp_cont, Kp_d);
fprintf('%-20s %-15.6f %-15.6f\n', 'Ki', Ki_cont, Ki_d);
fprintf('%-20s %-15.6f %-15.6f\n', 'Kd', Kd_cont, Kd_d);
fprintf('%-20s %-15.6f %-15.6f\n', 'Ti (sec)', Ti_cont, Ti_d);
fprintf('%-20s %-15.6f %-15.6f\n', 'Td (sec)', Td_cont, Td_d);

% Implementation-ready parameters for position regulator
fprintf('\n--- Implementation Parameters for Position Regulator ---\n');
fprintf('Sample Time Ts = %.6f seconds\n', Ts);
fprintf('Continuous gains (for tuning reference):\n');
fprintf('  Kp_cont = %.6f\n', Kp_cont);
fprintf('  Ki_cont = %.6f\n', Ki_cont);
fprintf('  Kd_cont = %.6f\n', Kd_cont);
fprintf('\nDiscrete gains (for direct implementation):\n');
fprintf('  Kp_disc = %.6f\n', Kp_d);
fprintf('  Ki_disc = %.6f\n', Ki_d);
fprintf('  Kd_disc = %.6f\n', Kd_d);

Ti = Kp / Ki;  % Integral time constant (seconds)
Td = Kd / Kp;  % Derivative time constant (seconds)

fprintf('--- TIME CONSTANTS (what you want) ---\n');
fprintf('Ti (Integral Time Constant): %.6f seconds\n', Ti);
fprintf('Td (Derivative Time Constant): %.6f seconds\n', Td);