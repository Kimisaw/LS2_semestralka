clear; clc;

data = readmatrix('mereni.csv');
frekvence = 4000;
Ts = 1/frekvence;
t = (0:size(data,1)-1)' * Ts;

u = data(:,4) - 0.1;
y_motor_raw = detrend(data(:,5));
y_load_raw = detrend(data(:,6));

% Filtr
cutoff_rad = 600;
cutoff_hz = cutoff_rad / (2*pi);
[bf, af] = butter(4, cutoff_hz / (frekvence/2), 'low');

y_motor = filtfilt(bf, af, y_motor_raw);
y_load = filtfilt(bf, af, y_load_raw);

% Stejné RMS
rms_motor = rms(y_motor);
rms_load = rms(y_load);
y_load = y_load * (rms_motor / rms_load);

data_iddata = iddata([y_motor, y_load], u, Ts);
systemIdentification

%% ==================== Feedforward s měřeným stavem ====================
ss1.InputDelay = 0;
[A,B,C,D,K] = idssdata(ss1);
frekvence = 4000;
Ts = 1/frekvence;

% První výstup (motorová rychlost) pro feedforward
C1 = C(1, :);
CB = C1 * B;

% Reference
t = 0:Ts:10;
t(end) = [];
r = sin(t);
dr = gradient(r, Ts);

% Simulace systému pro získání skutečného stavu
sys = ss(A, B, C, D, Ts);
x0 = zeros(4,1);
[y, t, x_actual] = lsim(sys, zeros(length(t),1), t, x0);  % nejprve bez buzení

% Nechceme ale nejprve bez buzení - správně:
% Potřebujeme simulovat systém s feedforwardem v reálném čase
% Zde je lepší simulace smyčkou:

x = x0;  % počáteční skutečný stav
u_ff = zeros(1, length(t));
y_out = zeros(length(t), 2);

for k = 1:length(t)
    % Výpočet feedforwardu z aktuálního stavu
    u_ff(k) = (1/CB) * (dr(k) - C1*A*x);
    
    % Aplikace na systém (simulace jednoho kroku)
    dx = A*x + B*u_ff(k);
    x = x + dx * Ts;
    y_out(k,:) = (C*x)';
end

% Graf
figure;
plot(t, r, 'b--', 'LineWidth', 1.5); hold on;
plot(t, y_out(:,1), 'r-', 'LineWidth', 1);
xlabel('Čas (s)');
ylabel('Rychlost motoru');
legend('Reference', 'Feedforward s měřeným stavem');
title('Přímovazební řízení - s dostupným stavem');
grid on;

%% ==================== Zpětnovazební regulátor s integrátorem ====================
ss1.InputDelay = 0;
[A,B,C,D,K] = idssdata(ss1);
Ts = 1/4000;

% Motor speed output (first output)
C_motor = C(1, :);  % 1x4

%% Build extended system (4 states + integrator = 5 states)
A_ext = [A, zeros(4,1); -C_motor, 0];
B_ext = [B; 0];

%% Check controllability
if rank(ctrb(A_ext, B_ext)) == 5
    disp('System is fully controllable (5x5)');
else
    disp('WARNING: System is not fully controllable');
end

%% Choose poles - SLOW

poles_continuous = [-3, -4, -5, -6, -1.5];
poles_discrete = exp(poles_continuous * Ts);

% Try place
try
    K_ext = place(A_ext, B_ext, poles_discrete);
    disp('Pole placement successful');
end
% Extract gains
K_x = K_ext(1:4);    % gains for original states
K_i = K_ext(5);      % integrator gain

disp('Gains:');
fprintf('K_x = [%.4f, %.4f, %.4f, %.4f]\n', K_x);
fprintf('K_i = %.4f\n', K_i);

%% Verify closed-loop stability
A_cl = A_ext - B_ext * K_ext;
cl_poles = eig(A_cl);
disp('Closed-loop poles:');
disp(cl_poles);

if all(real(cl_poles) < 0)
    disp('System is stable');
else
    disp('WARNING: System has unstable poles');
end

%% Simulation
t = 0:Ts:5;
r = ones(size(t));  % step reference for motor speed

% Initial conditions
x = zeros(4, 1);
integral = 0;
u = zeros(1, length(t));
y = zeros(length(t), 2);

for k = 1:length(t)
    % Control law with integrator
    u(k) = -K_x * x - K_i * integral;
    
    % System update
    dx = A * x + B * u(k);
    x = x + dx * Ts;
    y(k, :) = (C * x)';
    
    % Integrator update (error on motor speed)
    error = r(k) - y(k, 1);
    integral = integral + error * Ts;
end

%% Plot results
figure;
subplot(2,1,1);
plot(t, r, 'b--', 'LineWidth', 1.5); hold on;
plot(t, y(:,1), 'r-', 'LineWidth', 1);
ylabel('Motor Speed');
legend('Reference', 'Actual');
title('Motor Speed Regulation - Pole Placement with Integrator');
grid on;

subplot(2,1,2);
plot(t, u, 'g-', 'LineWidth', 1);
ylabel('Torque');
xlabel('Time (s)');
title('Control Signal');
grid on;

fprintf('Steady-state error: %.6f\n', abs(r(end) - y(end,1)));
