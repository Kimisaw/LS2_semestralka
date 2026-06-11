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

systemIdentification

%% Korekce při ω = 2 rad/s
w_ref = 2;

% Amplitudy při referenční frekvenci
mag2_id = abs(evalfr(ss2(2), 1i*w_ref));
mag1_id = abs(evalfr(ss2(1), 1i*w_ref));
mag2_th = abs(evalfr(P2, 1i*w_ref));
mag1_th = abs(evalfr(P1, 1i*w_ref));

% Korekční faktor pro druhý výstup
alpha = (mag2_th / mag1_th) / (mag2_id / mag1_id);

% Aplikace korekce
ss1 = ss2;
ss1.C(2,:) = alpha * ss1.C(2,:);
ss1.D(2,:) = alpha * ss1.D(2,:);

%% Porovnání poměrů
pomer_id = abs(evalfr(ss2(2), 1i*w_ref)) / abs(evalfr(ss2(1), 1i*w_ref));
pomer_th = abs(evalfr(P2, 1i*w_ref)) / abs(evalfr(P1, 1i*w_ref));
pomer_opr = abs(evalfr(ss1(2), 1i*w_ref)) / abs(evalfr(ss1(1), 1i*w_ref));

fprintf('ω = %.1f rad/s\n', w_ref);
fprintf('Poměr P2/P1 (teorie):  %.4f\n', pomer_th);
fprintf('Poměr (původní ss2):    %.4f\n', pomer_id);
fprintf('Poměr (korigovaný ss1): %.4f\n', pomer_opr);