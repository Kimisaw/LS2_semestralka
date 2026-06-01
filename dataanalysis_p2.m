clear;
clc;

%% 1. Načtení a příprava dat
data = readmatrix('poli_eri_indet_data.csv');

% Definice vzorkovací frekvence a časového vektoru
frekvence = 4000;
Ts = 1/frekvence;
t = 0:Ts:(size(data,1)-1)*Ts;

% Vstup (moment motoru) a Výstup (rychlost zátěže + rychlost motoru)
u_raw = data(:,4) - mean(data(:,4));   % Odstranění stejnosměrné (ss) složky vstupu
y_raw = detrend(data(:,6));            % Odstranění trendu z rychlosti zátěže (sloupec 6)
y_motor_raw = detrend(data(:,5));      % PŘIDÁNO: Rychlost motoru (sloupec 5)

% Ochrana proti dvojitému grafu: Pouze 1 sloupec
u = u_raw(:,1);
y = y_raw(:,1);
y_motor = y_motor_raw(:,1);            % PŘIDÁNO: Jen 1 sloupec pro motor

% Vytvoření datových objektů pro identifikaci
data_iddata = iddata(y, u, Ts);        % Data pro zátěž
motor_iddata = iddata(y_motor, u, Ts); % PŘIDÁNO: Data pro motor

%% 2. Návrh filtru
% Omezení frekvenčního pásma do 600 rad/s (odstranění vysokofrekvenčního šumu)
cutoff_rad = 600;  
cutoff_hz = cutoff_rad / (2*pi);
[bf, af] = butter(4, cutoff_hz / (frekvence/2), 'low');
Weight = tf(bf, af, Ts);

%% 3. Nastavení identifikace pro DOSAŽENÍ VYŠŠÍHO FITU (Zátěž)
tfestOpt = tfestOptions('WeightingFilter', Weight);
tfestOpt.InitialCondition = 'estimate'; % Aktivace odhadu počátečních podmínek

pocet_polu = 3; 
pocet_nul = 2;

% Identifikace modelu zátěže (InputDelay nastaven na 0 podle zadání)
P2d = tfest(data_iddata, pocet_polu, pocet_nul, 'Ts', Ts, 'InputDelay', 0, tfestOpt);

% Vykreslení porovnání modelu s daty
figure;
compare(data_iddata, P2d);
title('Porovnání naměřených dat zátěže a diskrétního modelu P2d');

%% 4. Převod na spojitý model (P2c)
P2d_ss = ss(P2d);                 % Převod na stavový popis (State-Space)
P2c_ss = d2c(P2d_ss, 'zoh');      % Převod do spojitého času pomocí ZOH
P2c = zpk(P2c_ss);                % Převod na nuly, póly a zesílení (Zero-Pole-Gain)

%% 5. Vytvoření očištěného spojitého modelu (P2cap) a VÝPIS HODNOT
[z_val, p_val, k_val] = zpkdata(P2c);
z_val = z_val{1};
p_val = p_val{1};

% Nalezení a odstranění parazitní nuly vzniklé d2c převodem
[~, idx_min_real] = min(real(z_val));
z_removed = z_val(idx_min_real);
z_new = z_val(z_val ~= z_removed); 

% Sestavení finálního modelu a kompenzace zesílení
P2cap = zpk(z_new, p_val, k_val);
P2cap.K = P2cap.K * (-z_removed); 

% --- VÝPIS NUL A PÓLŮ DO COMMAND WINDOW ---
fprintf('\n==================================================\n');
fprintf('   PÓLY A NULY UPRAVENÉHO MODELU ZÁTĚŽE (P2cap)   \n');
fprintf('==================================================\n');
disp('PÓLY (kořeny jmenovatele):');
for p_idx = 1:length(p_val)
    fprintf('  p%d = %g %s %gi\n', p_idx, real(p_val(p_idx)), ...
        char(43*(imag(p_val(p_idx))>=0) + 45*(imag(p_val(p_idx))<0)), ...
        abs(imag(p_val(p_idx))));
end

fprintf('\nNULY (kořeny čitatele): \n');
if isempty(z_new)
    disp('  Žádné nuly.');
else
    for z_idx = 1:length(z_new)
        fprintf('  z%d = %g %s %gi\n', z_idx, real(z_new(z_idx)), ...
            char(43*(imag(z_new(z_idx))>=0) + 45*(imag(z_new(z_idx))<0)), ...
            abs(imag(z_new(z_idx))));
    end
end
fprintf('==================================================\n\n');

%% 6. Vykreslení Bodeho charakteristiky s vyznačenými póly a nulami (Zátěž)
figure;
% Získání dat pro Bodeho graf
[mag, phase, wout] = bode(P2cap);
mag_db = 20*log10(squeeze(mag));  
phase_deg = squeeze(phase);

% --- Amplitudová charakteristika (horní graf) ---
subplot(2,1,1);
semilogx(wout, mag_db, 'b-', 'LineWidth', 1.5, 'DisplayName', 'Přenos P2cap');
hold on;
grid on;
title('Bodeho charakteristika upraveného modelu zátěže (jen komplexní póly a nuly)');
ylabel('Amplituda (dB)');

% Extrakce pólů a nul finálního modelu P2cap
[z_pcap, p_pcap, ~] = zpkdata(P2cap, 'v');

% FILTRACE: Ponecháme pouze KOMPLEXNÍ póly a nuly pro vykreslení
complex_p = p_pcap(imag(p_pcap) > 1e-5);
complex_z = z_pcap(imag(z_pcap) > 1e-5);

% Přirozená frekvence pouze pro komplexní kořeny
wn_p = abs(complex_p); 
wn_z = abs(complex_z); 

if ~isempty(wn_p)
    [mag_p, ~, ~] = bode(P2cap, wn_p);
    mag_p_db = 20*log10(squeeze(mag_p));
    plot(wn_p, mag_p_db, 'rx', 'MarkerSize', 10, 'LineWidth', 2, 'DisplayName', 'Rezonance (\times)');
end

if ~isempty(wn_z)
    [mag_z, ~, ~] = bode(P2cap, wn_z);
    mag_z_db = 20*log10(squeeze(mag_z));
    plot(wn_z, mag_z_db, 'ro', 'MarkerSize', 10, 'LineWidth', 2, 'DisplayName', 'Antirezonance (\circ)');
end
legend('show', 'Location', 'southwest');

% --- Fázová charakteristika (spodní graf) ---
subplot(2,1,2);
semilogx(wout, phase_deg, 'b-', 'LineWidth', 1.5);
grid on;
ylabel('Fáze (stupně)');
xlabel('Frekvence (rad/s)');

%% 7. PŘIDÁNO: Identifikace modelu motoru (P1cap) a společné porovnání
% Identifikace modelu motoru (4 póly, 3 nuly)
P1d = tfest(motor_iddata, 4, 3, 'Ts', Ts, 'InputDelay', 0, tfestOpt);
P1c_ss = d2c(ss(P1d), 'zoh');

% Extrakce pomocí parametru 'v', abychom se vyhnuli chybám se závorkami
[z1, p1, k1] = zpkdata(zpk(P1c_ss), 'v');

% Odstranění parazitní nuly pro motor
[~, idx_min1] = min(real(z1));
z1_removed = z1(idx_min1);
P1cap = zpk(z1(z1 ~= z1_removed), p1, k1);
P1cap.K = P1cap.K * (-z1_removed);

% Vykreslení společného Bodeho grafu
figure;
bode(P1cap, 'b', P2cap, 'r');
grid on;
title('Porovnání dynamiky: Motor (P1cap) vs. Zátěž (P2cap)');
legend('P1cap (Strana motoru)', 'P2cap (Strana zátěže)', 'Location', 'southwest');

% Zvýraznění (ztluštění) čar pro lepší viditelnost v protokolu
ax = gca; 
lines = findobj(gcf, 'Type', 'Line');
set(lines, 'LineWidth', 1.5);