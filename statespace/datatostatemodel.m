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

poles = [-5, -6, -7, -8, -2];

% Try place
try
    K_ext = place(A_ext, B_ext, poles);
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

%% ==================== DISKRÉTNÍ ANALÝZA CITLIVOSTI ====================
% Pracuje přímo s diskrétním modelem, bez převodu do spojitého času

[A, B, C, D, K_id] = idssdata(ss1);
Ts = 1/4000;
C_motor = C(1, :);

% Zesílení z vašeho fungujícího návrhu (continuous poles)
K_x = [-45264.6426, -6034.4608, 33375.2136, -12306.5098];
K_i = -28.2403;

%% 1. Sestavení diskrétního rozšířeného systému
A_ext_discrete = [A, zeros(4,1); -Ts * C_motor, 1];
B_ext_discrete = [B; 0];
K_ext = [K_x, K_i];

%% 2. Otevřená smyčka L(z)
L = ss(A_ext_discrete, B_ext_discrete, K_ext, 0, Ts);
L = tf(L);
L = minreal(L, 1e-6);

%% 3. Citlivostní funkce S(z) a Ms
S = feedback(1, L);
[mag_S, w_S] = bode(S);
Ms = max(squeeze(mag_S));
fprintf('=== DISKRÉTNÍ ANALÝZA ===\n');
fprintf('Bezpečnost ve stabilitě Ms = %.4f (%.2f dB)\n', Ms, 20*log10(Ms));

if Ms < 1.5
    fprintf('  >> Výborná robustnost\n');
elseif Ms < 2
    fprintf('  >> Přijatelná robustnost\n');
elseif Ms < 2.5
    fprintf('  >> Hraniční robustnost\n');
else
    fprintf('  >> Špatná robustnost\n');
end

%% 4. Gain a phase margin z diskrétního Nyquistova diagramu
% Pro diskrétní systém margin() nefunguje přímo, použijeme allmargin()
try
    margins = allmargin(L);
    
    fprintf('\n--- Bezpečnost v zesílení (Gm) ---\n');
    if ~isempty(margins.GainMargin)
        fprintf('Gm = %.2f dB\n', 20*log10(margins.GainMargin(1)));
        fprintf('Frekvence: %.2f rad/s\n', margins.GMFrequency(1));
    else
        fprintf('Gm = Inf (systém je fázově stabilní)\n');
    end
    
    fprintf('\n--- Bezpečnost ve fázi (Pm) ---\n');
    if ~isempty(margins.PhaseMargin)
        fprintf('Pm = %.2f deg\n', margins.PhaseMargin(1));
        fprintf('Frekvence: %.2f rad/s\n', margins.PMFrequency(1));
    else
        fprintf('Pm = Inf\n');
    end
    
    fprintf('\n--- Další vlastnosti ---\n');
    fprintf('Delay margin: %.4f s\n', margins.DelayMargin(1));
    
catch ME
    fprintf('allmargin failed: %s\n', ME.message);
end

%% 5. Nyquistův diagram pro vizuální kontrolu
figure('Name', 'Nyquist - diskrétní', 'NumberTitle', 'off');
nyquist(L);
grid on;
title('Nyquistův diagram otevřené smyčky L(z)');
zoom on;

%% 6. Šířka pásma (diskrétní)
T_cl = feedback(L, 1);
bw = bandwidth(T_cl);
fprintf('\n--- Šířka pásma ---\n');
fprintf('bw = %.2f rad/s (%.2f Hz)\n', bw, bw/(2*pi));

%% 7. Vliv zpoždění 2 kroků (přesně v diskrétním čase)
Td = 2 * Ts;
L_delayed = L * tf(1, 1, Ts, 'InputDelay', 2);
L_delayed = minreal(L_delayed, 1e-6);

S_delayed = feedback(1, L_delayed);
[mag_Sd, ~] = bode(S_delayed);
Ms_delayed = max(squeeze(mag_Sd));
fprintf('\n=== VLIV ZPOŽDĚNÍ %d KROKŮ (%.2f ms) ===\n', 2, Td*1000);
fprintf('Ms se zpožděním = %.4f (%.2f dB)\n', Ms_delayed, 20*log10(Ms_delayed));
fprintf('Zhoršení Ms: +%.4f\n', Ms_delayed - Ms);

try
    margins_d = allmargin(L_delayed);
    if ~isempty(margins_d.PhaseMargin)
        fprintf('Pm se zpožděním: %.2f deg\n', margins_d.PhaseMargin(1));
    end
catch
    % Skip
end

%% 8. Porovnání citlivostních funkcí
figure('Name', 'Citlivostní funkce - porovnání', 'NumberTitle', 'off');
bodemag(S, 'b-', S_delayed, 'r--');
grid on;
legend('Bez zpoždění', sprintf('Zpoždění %d kroky', 2));
title('Citlivostní funkce S(z) - diskrétní');

%% 9. Tabulka výsledků
fprintf('\n=== SHRNUTÍ VÝSLEDKŮ (DISKRÉTNÍ ANALÝZA) ===\n');
fprintf('--------------------------------------------------------\n');
fprintf('Veličina                        | Hodnota\n');
fprintf('--------------------------------------------------------\n');
fprintf('Ms [-]                          | %.4f\n', Ms);
fprintf('Ms se zpožděním [-]             | %.4f\n', Ms_delayed);
fprintf('Šířka pásma [rad/s]             | %.2f\n', bw);
fprintf('--------------------------------------------------------\n');