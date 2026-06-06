clear;
clc;

data = readmatrix('mereni.csv');

% Extrakce sloupců
frekvence = 4000;
t = 0:1/frekvence:size(data,1)/frekvence-1/frekvence;
u = data(:,4)-0.1;   % torque
y_motor = detrend(data(:,5));   % rychlost motoru
y_load = detrend(data(:,6));

Ts = t(2) - t(1);

% Create iddata object
data_iddata = iddata([y_motor, y_load], u, Ts);

cutoff_rad = 600;  % rad/s         % vzorkovací frekvence

% Převod na Hz pro návrh filtru
cutoff_hz = cutoff_rad / (2*pi);  % ≈ 95.5 Hz

% Vytvoř dolní propust (propustí 0-600 rad/s, potlačí vyšší)
[bf, af] = butter(4, cutoff_hz / (frekvence/2), 'low');

% Převeď na diskrétní LTI model (se stejným Ts jako data)
Weight = tf(bf, af, Ts);

tfestOpt = tfestOptions('WeightingFilter',Weight);
systems = tfest(data_iddata,4,[3; 1],'Ts',Ts,'InputDelay',2,tfestOpt);

P1d = systems(1,1);
P2d = systems(2,1);

compare(data_iddata, P1d, P2d);

den_common = P1d.Denominator;

% Apply to load
num_l = P2d.Numerator;
P2dfix = idtf(num_l, den_common, 'Ts', P1d.Ts);

% Simplify (cancel near-identical poles/zeros)
P2d = minreal(tf(P2dfix));

disp("Motor:")
dsys = zpk(P1d);
disp('Diskretni nuly:')
for dz = dsys.Z{1,1}
    disp(dz)
end

P1d_ss = ss(P1d);
P1c_ss = d2c(P1d_ss, 'zoh');
P1c = zpk(P1c_ss);
sys = zpk(P1c);

disp("Nuly:");
for z = sys.Z{1, 1}
    disp(z)
end


disp("Póly:");
for p = sys.P{1, 1}
    disp(p)
end

disp("Zátěž:")
dsys = zpk(P2d);
disp('Diskretni nuly:')
for dz = dsys.Z{1,1}
    disp(dz)
end

P2d_ss = ss(P2d);
P2c_ss = d2c(P2d_ss, 'zoh');
P2c = zpk(P2c_ss);
sys = zpk(P2c);

disp("Nuly:");
for z = sys.Z{1, 1}
    disp(z)
end


disp("Póly:");
for p = sys.P{1, 1}
    disp(p)
end

%% Compare test

compare(P1d,data_iddata)


%% P1cap tvorba
[z, p, k] = zpkdata(P1c);
z = z{1};
p = p{1};

% Odstraň konkrétní nulu (např. z1 = -8424)
z_new = z(z ~= -8424);
P1cap = zpk(z_new, p, k);
P1cap.K = P1cap.K * (-8424);
% Convert delay to rational transfer function
% 2 samples at Ts = 0.00025 s = 0.0005 s delay
P1delayed = P1cap;

delay_sec = 2 * Ts;  % 0.0005 seconds

% 1st order Pade approximation
P1cap = P1c * pade(delay_sec, 1);
P1cap.InputDelay = 0;

%% P2cap tvorba
P2delayed = P2c;
delay_sec = 2 * Ts;  % 0.0005 seconds
P2cap = P2c * pade(delay_sec, 1);
P2cap.InputDelay = 0;

%% Bodeho P1cap
bode(P1cap)

%% P1cap extrakce param:

[z, p, K] = zpkdata(P1cap);
z = z{1};
p = p{1};

% 1. Anti-rezonanční frekvence (komplexní nuly)
complex_zeros = z(imag(z) ~= 0);
omega_z = abs(imag(complex_zeros(1)));

% 2. Rezonanční frekvence (komplexní póly)
complex_poles = p(imag(p) ~= 0);
omega_p = abs(imag(complex_poles(1)));

% 3. Poměr setrvačností
ratio_Jl_Jm = (omega_p/omega_z)^2 - 1;

% 4. Vysokofrekvenční zesílení (ω = 1000 rad/s)
omega_high = 1000;
[mag_high, ~] = bode(P1cap, omega_high);
mag_high = squeeze(mag_high);

% 5. Výpočet součtu setrvačností z vysokofrekvenčního zesílení
% Při vysokých frekvencích: |P(jω)| ≈ 1/((Jm+Jl)*ω)
J_sum = 1 / (mag_high * omega_high);

% 6. Výpočet jednotlivých momentů setrvačnosti
Jm = J_sum / (1 + ratio_Jl_Jm);
Jl = ratio_Jl_Jm * Jm;

% 7. Výpočet torzní tuhosti hřídele
k = Jl * omega_z^2;

% Kontrola: výpočet ω_p z odvozených parametrů
omega_p_check = sqrt(k * (Jm + Jl) / (Jm * Jl));

% Výpis výsledků
fprintf('\n=== Fyzikální parametry dvouhmotového systému ===\n');
fprintf('Anti-rezonanční frekvence: ω_z = %.1f rad/s (%.1f Hz)\n', omega_z, omega_z/(2*pi));
fprintf('Rezonanční frekvence:       ω_p = %.1f rad/s (%.1f Hz)\n', omega_p, omega_p/(2*pi));
fprintf('Poměr setrvačností:         Jl/Jm = %.2f\n', ratio_Jl_Jm);
fprintf('Vysokofrekvenční zesílení:  |P(%d)| = %.2f dB = %.4e\n', omega_high, 20*log10(mag_high), mag_high);
fprintf('Součet setrvačností:        Jm+Jl = %.2e kg·m²\n', J_sum);
fprintf('Moment setrvačnosti motoru: Jm = %.2e kg·m²\n', Jm);
fprintf('Moment setrvačnosti zátěže: Jl = %.2e kg·m²\n', Jl);
fprintf('Torzní tuhost hřídele:       k = %.2e N·m/rad\n', k);