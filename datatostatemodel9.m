clear; clc;

data = readmatrix('mereni.csv');
frekvence = 4000;
Ts = 1/frekvence;
t = (0:size(data,1)-1)' * Ts;

u = data(:,4) - 0.1;
y_motor_raw = data(:,5);
y_load_raw = data(:,6);

% Filtr
cutoff_rad = 600;
cutoff_hz = cutoff_rad / (2*pi);
[bf, af] = butter(4, cutoff_hz / (frekvence/2), 'low');

y_motor_filt = filtfilt(bf, af, y_motor_raw);
y_load_filt = filtfilt(bf, af, y_load_raw);

% Odečtení offsetu
y_motor = y_motor_filt - mean(y_motor_filt(1:100));
y_load = y_load_filt - mean(y_load_filt(1:100));

% Stejné RMS
rms_motor = rms(y_motor);
rms_load = rms(y_load);
y_load = y_load * (rms_motor / rms_load);

data_iddata = iddata([y_motor, y_load], u, Ts);
% systemIdentification  % (Zakomentujeme otevírání GUI)

%% ==================== MODEL ====================
% Automatický odhad diskrétního stavového modelu (zde volíme 4. řád dle vaší zprávy, 
% nebo můžete změnit na 2, pokud skript vyžaduje 2. řád)
ss1 = ssest(data_iddata, 4, 'Ts', Ts, 'InputDelay', 2);

[A, B, C, ~] = ssdata(ss1);
C1 = C(1,:);
C2 = C(2,:);
n = size(A, 1);

fprintf('=== MODEL ===\n');
fprintf('InputDelay: %d vzorků\n', ss1.InputDelay);
fprintf('A =\n'); disp(A);
fprintf('C1 (motor) = [%.4f, %.4f]\n', C1(1), C1(2));
fprintf('C2 (zátěž) = [%.4f, %.4f]\n', C2(1), C2(2));

%% ==================== REGULÁTORY (bez zpoždění) ====================
% Odstraníme zpoždění pro návrh regulátorů
ss_reg = ss1;
ss_reg.InputDelay = 0;
[A_r, B_r, C_r, ~] = ssdata(ss_reg);
C2_r = C_r(2,:);

%% 1. Feedforward (přímovazební)
[A_ff, B_ff, C_ff, ~] = ssdata(ss(A_r, B_r, C2_r, 0));
r_rel = 1;
while abs(C_ff * A_ff^(r_rel-1) * B_ff) < 1e-6 && r_rel <= 5
    r_rel = r_rel + 1;
end
K_ff = 1 / (C_ff * A_ff^(r_rel-1) * B_ff);
fprintf('\nFeedforward: K_ff = %.4f, řád = %d\n', K_ff, r_rel);

%% 2. Zpětná vazba s integrátorem
A_rozs = [A_r, zeros(n,1); -C2_r, 1];
B_rozs = [B_r; 0];

% LQR váhy (dynamicky podle řádu systému)
Q = eye(n + 1);       % Vytvoří jednotkovou matici 5x5 (pro 4 stavy + 1 integrátor)
Q(end, end) = 100;    % Nastaví vysokou váhu (100) pro poslední stav (integrátor)
R = 100;              % vyšší R = pomalejší, ale stabilnější

K_rozs = dlqr(A_rozs, B_rozs, Q, R);
K = K_rozs(1:n);      % Prvních n prvků je matice K
KI = K_rozs(end);     % Poslední prvek je KI
fprintf('Zpětná vazba (LQR): K = [%.4f, %.4f, %.4f, %.4f], KI = %.4f\n', K, KI);

% Ověření stability
A_closed = A_rozs - B_rozs * K_rozs;
max_pole = max(abs(eig(A_closed)));
fprintf('Největší |pól| uzavřené smyčky: %.4f\n', max_pole);

if max_pole < 1
    fprintf('Systém je STABILNÍ\n');
else
    fprintf('Systém je NESTABILNÍ\n');
end

%% ==================== SIMULACE ====================
N = 500;
ref = [zeros(100,1); ones(400,1)];

% Simulace Feedforward
x = zeros(n,1);  % <--- OPRAVA: dynamická velikost podle řádu systému
y_ff = zeros(N,1);
u_ff = zeros(N,1);
ref_ff = [ref; zeros(r_rel,1)];
for k = 1:N
    u_ff(k) = K_ff * (ref_ff(k+r_rel) - C_ff * A_ff^r_rel * x);
    x = A_ff * x + B_ff * u_ff(k);
    y_ff(k) = C_ff * x;
end

% Simulace Zpětné vazby
x = zeros(n,1);  % <--- OPRAVA
xI = 0;
y_fb = zeros(N,1);
u_fb = zeros(N,1);
for k = 1:N
    e = ref(k) - C2_r * x;
    u_fb(k) = -K * x - KI * xI;
    x = A_r * x + B_r * u_fb(k);
    xI = xI + e;
    y_fb(k) = C2_r * x;
end

% Simulace Motoru pro zpětnou vazbu
x = zeros(n,1);  % <--- OPRAVA
xI = 0;
y1_fb = zeros(N,1);
for k = 1:N
    e = ref(k) - C2_r * x;
    u = -K * x - KI * xI;
    x = A_r * x + B_r * u;
    xI = xI + e;
    y1_fb(k) = C1 * x;
end
%% ==================== VYKRESLENÍ ====================
% Obrázek 1: Feedforward
figure('Position', [100, 100, 800, 600]);
subplot(2,1,1);
plot(1:N, y_ff, 'b-', 'LineWidth', 1.5);
hold on;
plot(1:N, ref, 'r--', 'LineWidth', 1.5);
xlabel('k'); ylabel('y_2, r');
legend('y_2 (zátěž)', 'Reference');
title('Přímovazební řízení (feedforward)');
grid on;

subplot(2,1,2);
plot(1:N, u_ff, 'm-', 'LineWidth', 1.5);
xlabel('k'); ylabel('u');
legend('Akční zásah');
title('Řídicí signál - feedforward');
grid on;

% Obrázek 2: Zpětná vazba
figure('Position', [100, 100, 800, 600]);
subplot(2,1,1);
plot(1:N, y_fb, 'b-', 'LineWidth', 1.5);
hold on;
plot(1:N, ref, 'r--', 'LineWidth', 1.5);
xlabel('k'); ylabel('y_2, r');
legend('y_2 (zátěž)', 'Reference');
title('Zpětnovazební regulace s integrátorem (LQR)');
grid on;

subplot(2,1,2);
plot(1:N, u_fb, 'm-', 'LineWidth', 1.5);
xlabel('k'); ylabel('u');
legend('Akční zásah');
title('Řídicí signál - zpětná vazba');
grid on;

% Obrázek 3: Porovnání motor vs zátěž (zpětná vazba)
figure('Position', [100, 100, 800, 500]);
plot(1:N, y1_fb, 'g-', 'LineWidth', 1.5);
hold on;
plot(1:N, y_fb, 'b-', 'LineWidth', 1.5);
plot(1:N, ref, 'r--', 'LineWidth', 1.5);
xlabel('k'); ylabel('rychlosti');
legend('y_1 (motor)', 'y_2 (zátěž)', 'Reference');
title('Zpětnovazební regulace - porovnání rychlostí');
grid on;

%% ==================== ANALÝZA CITLIVOSTI ====================
z = tf('z', Ts);
Ld = K * inv(z*eye(n) - A_r) * B_r + KI/(z-1);

% Diskrétní bezpečnostní míry
margins = allmargin(Ld);
if ~isempty(margins.GainMargin)
    Gm_d = 20*log10(margins.GainMargin(1));
else
    Gm_d = Inf;
end
if ~isempty(margins.PhaseMargin)
    Pm_d = margins.PhaseMargin(1);
else
    Pm_d = NaN;
end

Sd = 1/(1+Ld);
Ms_d = norm(Sd, inf);

fprintf('\n=== DISKRÉTNÍ ANALÝZA BEZ ZPOŽDĚNÍ ===\n');
fprintf('Gain margin: %.2f dB\n', Gm_d);
fprintf('Phase margin: %.2f°\n', Pm_d);
fprintf('Ms = %.2f\n', Ms_d);

% ==================== ANALÝZA S DOPRAVNÍM ZPOŽDĚNÍM 2 KROKY ====================
% Původní model ss1 má InputDelay = 2
[A_d, B_d, C_d, ~] = ssdata(ss1);
C2_d = C_d(2,:);
n_d = size(A_d, 1);  % 4 stavy (2 dynamika + 2 delay)

% Rozšířený diskrétní systém s integrátorem
A_rozs_d = [A_d, zeros(n_d, 1); -C2_d, 1];
B_rozs_d = [B_d; 0];
n_rozs_d = size(A_rozs_d, 1);  % 5

% LQR pro model se zpožděním (správná velikost Q)
Q_d = eye(n_rozs_d);
Q_d(n_rozs_d, n_rozs_d) = 100;  % vysoká váha na integrátor
R_d = 100;

K_rozs_d = dlqr(A_rozs_d, B_rozs_d, Q_d, R_d);
K_d = K_rozs_d(1:n_d);
KI_d = K_rozs_d(n_d+1);

% Ověření stability uzavřené smyčky se zpožděním
A_closed_d = A_rozs_d - B_rozs_d * K_rozs_d;
max_pole_d = max(abs(eig(A_closed_d)));

% Diskrétní přenos otevřené smyčky se zpožděním
Ld_delayed = K_d * inv(z*eye(n_d) - A_d) * B_d + KI_d/(z-1);

% Bezpečnostní míry pro model se zpožděním
margins_d = allmargin(Ld_delayed);
if ~isempty(margins_d.GainMargin)
    Gm_d_delayed = 20*log10(margins_d.GainMargin(1));
else
    Gm_d_delayed = Inf;
end
if ~isempty(margins_d.PhaseMargin)
    Pm_d_delayed = margins_d.PhaseMargin(1);
else
    Pm_d_delayed = NaN;
end

Sd_delayed = 1/(1+Ld_delayed);
Ms_d_delayed = norm(Sd_delayed, inf);

fprintf('\n=== DISKRÉTNÍ ANALÝZA SE ZPOŽDĚNÍM 2 KROKY ===\n');
fprintf('Největší |pól| uzavřené smyčky: %.4f\n', max_pole_d);
if max_pole_d < 1
    fprintf('✅ Systém se zpožděním je STABILNÍ\n');
else
    fprintf('❌ Systém se zpožděním je NESTABILNÍ\n');
end
fprintf('Gain margin: %.2f dB\n', Gm_d_delayed);
fprintf('Phase margin: %.2f°\n', Pm_d_delayed);
fprintf('Ms = %.2f\n', Ms_d_delayed);

% ==================== POROVNÁNÍ A ZÁVĚR ====================
fprintf('\n=== POROVNÁNÍ ===\n');
fprintf('Bez zpoždění:    Gm = %6.2f dB, Pm = %6.2f°, Ms = %.2f\n', Gm_d, Pm_d, Ms_d);
fprintf('Se zpožděním 2:  Gm = %6.2f dB, Pm = %6.2f°, Ms = %.2f\n', Gm_d_delayed, Pm_d_delayed, Ms_d_delayed);

% Bodeho diagram pro porovnání
figure;
bode(Ld, Ld_delayed);
grid on;
legend('Bez zpoždění', 'Se zpožděním 2 kroky');
title('Vliv dopravního zpoždění 2 vzorky na přenos otevřené smyčky');

% ==================== DISKUZE OMEZENÍ ŠÍŘKY PÁSMA ====================
fprintf('\n=== DISKUZE OMEZENÍ ŠÍŘKY PÁSMA ===\n');
tau = 2 * Ts;  % 0.5 ms
fprintf('Dopravní zpoždění: τ = %.3f ms\n', tau*1000);
fprintf('Maximální teoretická šířka pásma: ω_BW < 0.5/τ = %.0f rad/s\n', 0.5/tau);
fprintf('Dosažená fázová bezpečnost se zpožděním: %.1f°\n', Pm_d_delayed);
if Pm_d_delayed > 30
    fprintf('✅ Fázová bezpečnost vyhovuje (>30°)\n');
elseif Pm_d_delayed > 0
    fprintf('⚠️ Fázová bezpečnost je nízká, systém je na hranici stability\n');
else
    fprintf('❌ Fázová bezpečnost je záporná, systém je nestabilní\n');
end
%% ==================== 9.1 REKONSTRUKTOR STAVU (Luenbergerův pozorovatel) ====================
% Předpokládáme dostupnost měření rychlosti motoru i zátěže. 
% Použijeme matice z identifikovaného diskrétního modelu ss1.
[A_f, B_f, C_f, D_f] = ssdata(ss1);

% Návrh pólů pozorovatele. Pro diskrétní systém volíme póly uvnitř jednotkové 
% kružnice. Byly zvoleny tak, aby byla dynamika pozorovatele svižnější než 
% přirozená dynamika systému.
p_obs = [0.93, 0.94, 0.95, 0.96]; 

% Výpočet matice zesílení Luenbergerova pozorovatele L pomocí algoritmu 'place'
% Využíváme dualitu: navrhujeme póly pro A_f' a C_f', pak výsledek transponujeme.
L = place(A_f', C_f', p_obs)';

fprintf('\n=== 9.1 NÁVRH REKONSTRUKTORU STAVU ===\n');
fprintf('Zvolené póly pozorovatele: [%.2f, %.2f, %.2f, %.2f]\n', p_obs);
disp('Matice L (zesílení pozorovatele):');
disp(L);

%% --- Simulace rekonstruktoru stavu (Demonstrace sledování) ---
N_sim_obs = 100;                 % Délka simulace
u_sim_obs = ones(N_sim_obs, 1);  % Vstupní signál - jednotkový skok

% Nastavení počátečních podmínek pro ověření konvergence
% Reálný systém "rozhodíme", zatímco odhad startuje čistě z nuly.
x_real = [150; -200; 100; -50];  
x_est  = [0; 0; 0; 0];            

% Předalokace polí pro záznam historie
X_real_hist = zeros(size(A_f, 1), N_sim_obs);
X_est_hist  = zeros(size(A_f, 1), N_sim_obs);
E_x_hist    = zeros(size(A_f, 1), N_sim_obs);

for k = 1:N_sim_obs
    % Záznam historie
    X_real_hist(:, k) = x_real;
    X_est_hist(:, k)  = x_est;
    E_x_hist(:, k)    = x_real - x_est;
    
    % Vektor reálných výstupů (y_1 a y_2)
    y_meas = C_f * x_real;
    
    % Aktualizace kroku skutečného systému
    x_real = A_f * x_real + B_f * u_sim_obs(k);
    
    % Výstup pozorovatele
    y_est = C_f * x_est;
    
    % Aktualizace kroku pozorovatele (Luenbergerova rovnice)
    x_est = A_f * x_est + B_f * u_sim_obs(k) + L * (y_meas - y_est);
end

%% --- Vykreslení výsledků pro referát ---
figure('Name', 'Sledování stavů', 'Position', [100, 100, 1000, 600]);
for i = 1:size(A_f, 1)
    subplot(2, 2, i);
    plot(1:N_sim_obs, X_real_hist(i, :), 'k', 'LineWidth', 1.5); hold on;
    plot(1:N_sim_obs, X_est_hist(i, :), 'r--', 'LineWidth', 1.5);
    title(sprintf('Stav %d', i));
    xlabel('Krok k');
    ylabel('Velikost stavu');
    if i == 1
        legend('Stav skutečný', 'Stav - rekonstruktor', 'Location', 'best');
    end
    grid on;
end

figure('Name', 'Chyba rekonstrukce', 'Position', [150, 150, 700, 400]);
plot(1:N_sim_obs, E_x_hist, 'LineWidth', 1.5);
title('Časový průběh chyby rekonstrukce e_x(k) = x(k) - \hat{x}(k)');
xlabel('Krok k');
ylabel('Chyba rekonstrukce');
legend('e_1', 'e_2', 'e_3', 'e_4', 'Location', 'best');
grid on;

%% ==================== 9.2 PROPOJENÍ REKONSTRUKTORU A LQR ====================
